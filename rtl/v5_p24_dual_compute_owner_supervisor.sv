`timescale 1ns/1ps

// Control adapter between v5_p24_dual_core_inference_supervisor, the two
// logical SNN cores and v5_p24_shared_replay_compute_fabric.
//
// A Conv command is acknowledged upstream only when client 0 owns the
// physical fabric and the Conv core accepts its start.  Conv completion is
// withheld until the core has completed, its endpoint is quiescent and the
// fabric accepts client 0's release.  Client 1 acquisition begins on the
// following cycle, in parallel with the local Stage2-to-Stage3 handoff.  A
// later Transformer command is similarly acknowledged only after client 1
// ownership, and Transformer completion is withheld until release drains.
//
// All requests use ready/valid semantics and remain asserted through stalls.
// No false completion pulse is emitted on a fault.  Any core/fabric/protocol
// fault is sticky until global clear.
module v5_p24_dual_compute_owner_supervisor #(
    parameter integer STATIC_SHARED_ARRAY = 0
) (
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    // Existing inference-supervisor side.
    input  logic conv_supervisor_start_valid,
    output logic conv_supervisor_start_ready,
    output logic conv_supervisor_done,
    output logic conv_supervisor_fault,
    input  logic transformer_supervisor_start_valid,
    output logic transformer_supervisor_start_ready,
    output logic transformer_supervisor_done,
    output logic transformer_supervisor_fault,

    // Logical Conv core side.
    output logic conv_core_start_valid,
    input  logic conv_core_start_ready,
    // A Conv command may adopt a core that was started while Transformer
    // owned P24.  That speculative run can execute only its private Stem;
    // its first external-compute request remains backpressured until C0 is
    // granted here.
    input  logic conv_core_prestarted,
    input  logic conv_core_done,
    input  logic conv_core_quiescent,
    input  tri0 conv_core_checkpoint,
    input  logic conv_core_fault,

    // Logical Transformer core side.
    output logic transformer_core_start_valid,
    input  logic transformer_core_start_ready,
    input  logic transformer_core_done,
    input  logic transformer_core_quiescent,
    // High only while the live Transformer command is executing a private
    // Attention phase and its weighted endpoint is fully drained.
    input  tri0 transformer_compute_loan_window,
    input  logic transformer_core_fault,

    output logic conv_core_pause,
    // True only while C0 physically owns the fabric under a Transformer
    // Attention lease.  A later normal FRONT adoption must not look like a
    // loan merely because the speculative Conv certificate is still live.
    output logic conv_compute_loan_active,

    // Exact ownership handshake of v5_p24_shared_replay_compute_fabric.
    output logic c0_acquire_valid,
    input  logic c0_acquire_ready,
    input  logic c0_grant,
    output logic c0_release_valid,
    input  logic c0_release_ready,
    output logic c1_acquire_valid,
    input  logic c1_acquire_ready,
    input  logic c1_grant,
    output logic c1_release_valid,
    input  logic c1_release_ready,
    input  logic shared_fabric_fault,

    output logic busy,
    output logic fault,
    output logic [3:0] state,
    output logic conv_phase_active,
    output logic transformer_phase_active,
    output logic c1_preacquired_for_handoff,

    // Clear-to-clear evidence counters.
    // completed_commands counts every command that reaches a released C1
    // completion.  completed_full_inferences/completed_inferences count only
    // commands that entered through the legacy Conv->Transformer path.
    output logic [63:0] completed_commands,
    output logic [63:0] completed_full_inferences,
    output logic [63:0] completed_inferences,
    output logic [63:0] c0_acquisitions,
    output logic [63:0] c0_releases,
    output logic [63:0] c1_acquisitions,
    output logic [63:0] c1_releases,
    output logic [63:0] conv_core_starts,
    output logic [63:0] conv_core_done_events,
    output logic [63:0] conv_supervisor_done_events,
    output logic [63:0] transformer_core_starts,
    output logic [63:0] transformer_core_done_events,
    output logic [63:0] transformer_supervisor_done_events,
    output logic [63:0] c0_acquire_wait_cycles,
    output logic [63:0] c0_grant_wait_cycles,
    output logic [63:0] c0_release_wait_cycles,
    output logic [63:0] c0_quiescent_wait_cycles,
    output logic [63:0] c1_acquire_wait_cycles,
    output logic [63:0] c1_grant_wait_cycles,
    output logic [63:0] c1_release_wait_cycles,
    output logic [63:0] c1_quiescent_wait_cycles,
    output logic [63:0] c1_handoff_overlap_cycles,
    output logic [63:0] fault_events,
    input  tri0 conv_prestart_fire_in,
    output logic static_c0_ready_for_start
);
    logic loan_local_stop_certificate;
    generate
    if (STATIC_SHARED_ARRAY == 0) begin : g_dyn
    assign static_c0_ready_for_start = 1'b1;
    typedef enum logic [3:0] {
        S_IDLE          = 4'd0,
        S_C0_ACQUIRE    = 4'd1,
        S_C0_WAIT_GRANT = 4'd2,
        S_C0_START      = 4'd3,
        S_C0_RUN        = 4'd4,
        S_C0_RELEASE    = 4'd5,
        S_C1_ACQUIRE    = 4'd6,
        S_C1_WAIT_GRANT = 4'd7,
        S_C1_WAIT_START = 4'd8,
        S_C1_RUN        = 4'd9,
        S_C1_RELEASE    = 4'd10,
        S_LOAN_C1_RELEASE = 4'd11,
        S_LOAN_C0_ACQUIRE = 4'd12,
        S_LOAN_C0_RUN     = 4'd13,
        S_LOAN_C0_RETURN  = 4'd14,
        S_FAULT         = 4'd15
    } state_t;

    function automatic [15:0] oh16(input state_t st);
        oh16 = (16'h0001 << st);
    endfunction

    (* shreg_extract = "no", equivalent_register_removal = "no" *)
    logic [15:0] state_oh_q;
    logic [15:0] state_oh_next;
    (* shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic is_loan_c0_window_q;
    logic fault_q;
    logic raw_component_fault;
    logic protocol_fault_event;
    logic fault_event;
    logic local_fault_active;
    logic c0_acquire_fire;
    logic c0_release_fire;
    logic c1_acquire_fire;
    logic c1_release_fire;
    logic conv_start_fire;
    logic conv_phase_start_fire;
    logic transformer_start_fire;
    logic transformer_done_pending_q;
    wire transformer_done_effective = transformer_core_done || transformer_done_pending_q;
    logic full_inference_q;
    // Release requests are launched by dedicated flops on the same edge that
    // advances the owner FSM out of RUN.  Keeping the public request free of
    // the combinational fault/grant decode prevents a release->READY->core
    // control path while still blocking new fabric work in the first release
    // cycle.
    logic c0_release_pending_q;
    logic c1_release_pending_q;
    logic loan_c1_reacquire_issued_q;
    logic prestarted_conv_done_q;
    logic conv_core_done_effective;
    // A loan return is authorized only by a Conv-local stop certificate.
    // external_compute_checkpoint is already defined by the Conv core as a
    // registered pause boundary independent of shared-fabric tail drain.
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic loan_release_authorized_q;

    // Retain completion across a private-compute loan. It is consumed only
    // after the ordinary shared-owner release, never by an early user result.
    always_ff @(posedge clk) begin
        if (!rst_n || clear || transformer_start_fire || transformer_supervisor_done)
            transformer_done_pending_q <= 1'b0;
        else if (transformer_phase_active && transformer_core_done)
            transformer_done_pending_q <= 1'b1;
    end

    assign raw_component_fault = conv_core_fault ||
                                 transformer_core_fault ||
                                 shared_fabric_fault;

    // Grant ownership must agree with the phase after acquisition.  Waiting
    // states deliberately permit no grant while the fabric is stalled.
    always_comb begin
        protocol_fault_event = (c0_grant && c1_grant) ||
            (conv_supervisor_start_valid &&
             transformer_supervisor_start_valid) ||
            (state_oh_q == 16'd0);
        if (state_oh_q[S_IDLE] && (c0_grant || c1_grant))
            protocol_fault_event = 1'b1;
        if ((state_oh_q[S_C0_ACQUIRE] || state_oh_q[S_C0_WAIT_GRANT] ||
             state_oh_q[S_LOAN_C0_ACQUIRE]) && c1_grant)
            protocol_fault_event = 1'b1;
        if ((state_oh_q[S_C0_START] || state_oh_q[S_C0_RUN] ||
             state_oh_q[S_C0_RELEASE] || state_oh_q[S_LOAN_C0_RUN]) &&
            (!c0_grant || c1_grant))
            protocol_fault_event = 1'b1;
        if ((state_oh_q[S_C1_ACQUIRE] || state_oh_q[S_C1_WAIT_GRANT]) &&
            c0_grant)
            protocol_fault_event = 1'b1;
        if ((state_oh_q[S_C1_WAIT_START] || state_oh_q[S_C1_RUN] ||
             state_oh_q[S_C1_RELEASE] || state_oh_q[S_LOAN_C1_RELEASE]) &&
            (!c1_grant || c0_grant))
            protocol_fault_event = 1'b1;
    end

    assign fault_event = raw_component_fault || protocol_fault_event;
    // A grant/state contradiction is detected and blocks every owner-local
    // handshake in the same cycle, but it is exported to the inference
    // supervisor only through fault_q on the following edge.  The grant comes
    // from the shared fabric, so exporting the raw protocol reduction formed
    // a long c0/c1-grant -> owner-fault -> pipeline-control feedback cone.
    // Endpoint/shared-fabric faults are already registered at the fullchain
    // boundary and retain their immediate external visibility here.
    assign local_fault_active = fault_q || (!clear && fault_event);
    assign fault = fault_q || (!clear && raw_component_fault);
    assign conv_supervisor_fault = fault;
    assign transformer_supervisor_fault = fault;
    always_comb begin : owner_state_encode
        state = 4'd0;
        for (int idx = 0; idx < 16; idx = idx + 1) begin
            if (state_oh_q[idx])
                state |= 4'(idx);
        end
    end
    assign busy = !state_oh_q[S_IDLE] && !state_oh_q[S_FAULT] &&
                  !local_fault_active;

    assign conv_phase_active = |{
        state_oh_q[S_C0_ACQUIRE], state_oh_q[S_C0_WAIT_GRANT],
        state_oh_q[S_C0_START], state_oh_q[S_C0_RUN],
        state_oh_q[S_C0_RELEASE]};
    assign transformer_phase_active = |{
        state_oh_q[S_C1_ACQUIRE], state_oh_q[S_C1_WAIT_GRANT],
        state_oh_q[S_C1_WAIT_START], state_oh_q[S_C1_RUN],
        state_oh_q[S_C1_RELEASE], state_oh_q[S_LOAN_C1_RELEASE],
        state_oh_q[S_LOAN_C0_ACQUIRE], state_oh_q[S_LOAN_C0_RUN],
        state_oh_q[S_LOAN_C0_RETURN]};
    assign c1_preacquired_for_handoff =
        state_oh_q[S_C1_WAIT_START] && c1_grant &&
        !transformer_supervisor_start_valid && !fault_q &&
        (clear || !(raw_component_fault || c0_grant));

    // Factor the active grant/state protocol check directly per state so c0/c1
    // grant and acquire requests do not traverse the 16-state
    // protocol_fault_event reduction.
    wire both_starts_valid_c = conv_supervisor_start_valid &&
                               transformer_supervisor_start_valid;
    wire idle_fault_free_c = !fault_q &&
        (clear || !(raw_component_fault || c0_grant || c1_grant ||
                    both_starts_valid_c));
    wire c0_owned_fault_free_c = !fault_q &&
        (clear || !(raw_component_fault || c1_grant || both_starts_valid_c));
    wire c1_owned_fault_free_c = !fault_q &&
        (clear || !(raw_component_fault || c0_grant || both_starts_valid_c));

    // The first acquire request can be emitted directly from idle, avoiding
    // a control-only bubble before the fabric handshake.
    assign c0_acquire_valid =
        (state_oh_q[S_IDLE] && conv_supervisor_start_valid &&
         idle_fault_free_c) ||
        ((state_oh_q[S_C0_ACQUIRE] || state_oh_q[S_LOAN_C0_ACQUIRE]) &&
         c0_owned_fault_free_c);
    // A transformer-only coarse command can acquire C1 directly from idle;
    // the FRONT path still arrives here only after C0 release/handoff overlap.
    assign c1_acquire_valid =
        (state_oh_q[S_IDLE] && transformer_supervisor_start_valid &&
         !conv_supervisor_start_valid && idle_fault_free_c) ||
        ((state_oh_q[S_C1_ACQUIRE] ||
          (state_oh_q[S_LOAN_C0_RETURN] &&
           !loan_c1_reacquire_issued_q && !c0_grant)) &&
         c1_owned_fault_free_c);
    // The fabric suppresses release READY with its immediate fault_active
    // reduction, so no release can fire on the first visible fault cycle.
    // Use only this local sticky fault register on the pending/VALID state to
    // keep the wide shared-fabric fault cone off both release-pending D pins.
    assign c0_release_valid = c0_release_pending_q && c0_grant && !fault_q;
    assign c1_release_valid = c1_release_pending_q && c1_grant && !fault_q;

    assign c0_acquire_fire = c0_acquire_valid && c0_acquire_ready;
    assign c1_acquire_fire = c1_acquire_valid && c1_acquire_ready;
    assign c0_release_fire = c0_release_valid && c0_release_ready;
    assign c1_release_fire = c1_release_valid && c1_release_ready;
    assign conv_core_done_effective = conv_core_done ||
        (state_oh_q[S_C0_RUN] && prestarted_conv_done_q);
    assign loan_local_stop_certificate = conv_core_checkpoint ||
        conv_core_done || prestarted_conv_done_q;

    assign conv_core_start_valid = state_oh_q[S_C0_START] && c0_grant &&
        conv_supervisor_start_valid && !conv_core_prestarted &&
        c0_owned_fault_free_c;
    assign conv_supervisor_start_ready = state_oh_q[S_C0_START] && c0_grant &&
        (conv_core_prestarted || conv_core_start_ready) &&
        c0_owned_fault_free_c;
    assign conv_start_fire = conv_core_start_valid && conv_core_start_ready;
    assign conv_phase_start_fire = conv_supervisor_start_valid &&
                                   conv_supervisor_start_ready;

    assign transformer_core_start_valid = state_oh_q[S_C1_WAIT_START] &&
        c1_grant && transformer_supervisor_start_valid &&
        c1_owned_fault_free_c;
    assign transformer_supervisor_start_ready = state_oh_q[S_C1_WAIT_START] &&
        c1_grant && transformer_core_start_ready &&
        c1_owned_fault_free_c;
    assign transformer_start_fire = transformer_core_start_valid &&
                                    transformer_core_start_ready;

    // Upstream completion is the release transaction itself, never raw core
    // done.  This makes completion causally imply endpoint and fabric drain.
    assign conv_supervisor_done = state_oh_q[S_C0_RELEASE] &&
                                  c0_release_fire && c0_owned_fault_free_c;
    assign transformer_supervisor_done = state_oh_q[S_C1_RELEASE] &&
        c1_release_fire && c1_owned_fault_free_c;
    // The pause boundary is state-only: ACQUIRE never permits speculative
    // Conv work before C0 ownership, and RETURN freezes the first checkpoint
    // observed after the Transformer window closes.  RUN remains unpaused for
    // its entire registered-state lifetime; a closing live window is sampled
    // only by the owner FSM and takes effect as pause when RETURN is entered.
    // This removes the live Attention-window decode from the Conv datapath
    // control cone without allowing work before grant or during owner return.
    // Pause is a direct state decode. Fault-free timing is unchanged.
    // During a newly detected fault the existing owner-local fences still
    // block all public handshakes; the state enters S_FAULT on that edge.
    // S_FAULT keeps the original pause=0 drain behavior. Only the raw fault
    // suppression cone is removed from downstream BRAM write enables.
    // Register this state predicate on the exact owner transition edge.
    // Removing the state decoder from the public pause path changes no cycle.
    (* shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic conv_pause_q;
    assign conv_core_pause = conv_pause_q;
`ifdef V5_SIM_ASSERTS
    always @(posedge clk) if(rst_n && !clear)
        if(conv_pause_q !== (state_oh_q[S_LOAN_C0_ACQUIRE] ||
                             state_oh_q[S_LOAN_C0_RETURN]))
            $fatal(1,"OWNER_REGISTERED_PAUSE_STATE_MISMATCH");
`endif
    assign conv_compute_loan_active = is_loan_c0_window_q && c0_grant &&
        c0_owned_fault_free_c;

    logic conv_pause_next;
    logic loan_c0_window_next;

    always_comb begin : owner_next_state_comb
        logic no_new_fault;
        logic loan_enter_from_c1_run;
        logic pause_base_c;
        logic pause_if_window_closed_c;
        no_new_fault = !(fault_event && !fault_q) && (state_oh_q != 16'd0);
        loan_enter_from_c1_run = transformer_compute_loan_window &&
                                 conv_core_prestarted &&
                                 !prestarted_conv_done_q;
        pause_base_c = no_new_fault &&
            ((state_oh_q[S_LOAN_C1_RELEASE] && c1_release_fire) ||
             (state_oh_q[S_LOAN_C0_ACQUIRE] && !c0_grant) ||
             (state_oh_q[S_LOAN_C0_RETURN] && !c1_grant));
        pause_if_window_closed_c = no_new_fault &&
            ((state_oh_q[S_LOAN_C0_ACQUIRE] && c0_grant) ||
             state_oh_q[S_LOAN_C0_RUN]);
        conv_pause_next = transformer_compute_loan_window ?
            pause_base_c : (pause_base_c || pause_if_window_closed_c);
        loan_c0_window_next = no_new_fault &&
            ((state_oh_q[S_LOAN_C1_RELEASE] && c1_release_fire) ||
             state_oh_q[S_LOAN_C0_ACQUIRE] ||
             state_oh_q[S_LOAN_C0_RUN] ||
             (state_oh_q[S_LOAN_C0_RETURN] && !c1_grant));
        state_oh_next[S_IDLE] = no_new_fault &&
            ((state_oh_q[S_IDLE] && !conv_supervisor_start_valid &&
              !transformer_supervisor_start_valid) ||
             (state_oh_q[S_C1_RELEASE] && c1_release_fire));
        state_oh_next[S_C0_ACQUIRE] = no_new_fault &&
            ((state_oh_q[S_IDLE] && conv_supervisor_start_valid &&
              !c0_acquire_fire) ||
             (state_oh_q[S_C0_ACQUIRE] && !c0_acquire_fire));
        state_oh_next[S_C0_WAIT_GRANT] = no_new_fault &&
            ((state_oh_q[S_IDLE] && conv_supervisor_start_valid &&
              c0_acquire_fire) ||
             (state_oh_q[S_C0_ACQUIRE] && c0_acquire_fire) ||
             (state_oh_q[S_C0_WAIT_GRANT] && !c0_grant));
        state_oh_next[S_C0_START] = no_new_fault &&
            ((state_oh_q[S_C0_WAIT_GRANT] && c0_grant) ||
             (state_oh_q[S_C0_START] && !conv_phase_start_fire));
        state_oh_next[S_C0_RUN] = no_new_fault &&
            ((state_oh_q[S_C0_START] && conv_phase_start_fire) ||
             (state_oh_q[S_C0_RUN] && !conv_core_done_effective));
        state_oh_next[S_C0_RELEASE] = no_new_fault &&
            ((state_oh_q[S_C0_RUN] && conv_core_done_effective) ||
             (state_oh_q[S_C0_RELEASE] && !c0_release_fire));
        state_oh_next[S_C1_ACQUIRE] = no_new_fault &&
            ((state_oh_q[S_C0_RELEASE] && c0_release_fire) ||
             (state_oh_q[S_IDLE] && !conv_supervisor_start_valid &&
              transformer_supervisor_start_valid && !c1_acquire_fire) ||
             (state_oh_q[S_C1_ACQUIRE] && !c1_acquire_fire));
        state_oh_next[S_C1_WAIT_GRANT] = no_new_fault &&
            ((state_oh_q[S_IDLE] && !conv_supervisor_start_valid &&
              transformer_supervisor_start_valid && c1_acquire_fire) ||
             (state_oh_q[S_C1_ACQUIRE] && c1_acquire_fire) ||
             (state_oh_q[S_C1_WAIT_GRANT] && !c1_grant));
        state_oh_next[S_C1_WAIT_START] = no_new_fault &&
            ((state_oh_q[S_C1_WAIT_GRANT] && c1_grant) ||
             (state_oh_q[S_C1_WAIT_START] && !transformer_start_fire));
        state_oh_next[S_C1_RUN] = no_new_fault &&
            ((state_oh_q[S_C1_WAIT_START] && transformer_start_fire) ||
             (state_oh_q[S_LOAN_C0_RETURN] && c1_grant) ||
             (state_oh_q[S_C1_RUN] && !transformer_done_effective &&
              !loan_enter_from_c1_run));
        state_oh_next[S_C1_RELEASE] = no_new_fault &&
            ((state_oh_q[S_C1_RUN] && transformer_done_effective) ||
             (state_oh_q[S_C1_RELEASE] && !c1_release_fire));
        state_oh_next[S_LOAN_C1_RELEASE] = no_new_fault &&
            ((state_oh_q[S_C1_RUN] && !transformer_done_effective &&
              loan_enter_from_c1_run) ||
             (state_oh_q[S_LOAN_C1_RELEASE] && !c1_release_fire));
        state_oh_next[S_LOAN_C0_ACQUIRE] = no_new_fault &&
            ((state_oh_q[S_LOAN_C1_RELEASE] && c1_release_fire) ||
             (state_oh_q[S_LOAN_C0_ACQUIRE] && !c0_grant));
        state_oh_next[S_LOAN_C0_RUN] = no_new_fault &&
            ((state_oh_q[S_LOAN_C0_ACQUIRE] && c0_grant &&
              transformer_compute_loan_window) ||
             (state_oh_q[S_LOAN_C0_RUN] &&
              transformer_compute_loan_window));
        state_oh_next[S_LOAN_C0_RETURN] = no_new_fault &&
            ((state_oh_q[S_LOAN_C0_ACQUIRE] && c0_grant &&
              !transformer_compute_loan_window) ||
             (state_oh_q[S_LOAN_C0_RUN] &&
              !transformer_compute_loan_window) ||
             (state_oh_q[S_LOAN_C0_RETURN] && !c1_grant));
        state_oh_next[S_FAULT] = state_oh_q[S_FAULT] ||
            (fault_event && !fault_q) || (state_oh_q == 16'd0);
    end

    always_ff @(posedge clk) begin : owner_state_update
        if (!rst_n || clear) begin
            state_oh_q <= oh16(S_IDLE);
            conv_pause_q <= 1'b0;
            is_loan_c0_window_q <= 1'b0;
            fault_q <= 1'b0;
            full_inference_q <= 1'b0;
            c0_release_pending_q <= 1'b0;
            c1_release_pending_q <= 1'b0;
            loan_c1_reacquire_issued_q <= 1'b0;
            prestarted_conv_done_q <= 1'b0;
            loan_release_authorized_q <= 1'b0;
            completed_commands <= 64'd0;
            completed_full_inferences <= 64'd0;
            completed_inferences <= 64'd0;
            c0_acquisitions <= 64'd0;
            c0_releases <= 64'd0;
            c1_acquisitions <= 64'd0;
            c1_releases <= 64'd0;
            conv_core_starts <= 64'd0;
            conv_core_done_events <= 64'd0;
            conv_supervisor_done_events <= 64'd0;
            transformer_core_starts <= 64'd0;
            transformer_core_done_events <= 64'd0;
            transformer_supervisor_done_events <= 64'd0;
            c0_acquire_wait_cycles <= 64'd0;
            c0_grant_wait_cycles <= 64'd0;
            c0_release_wait_cycles <= 64'd0;
            c0_quiescent_wait_cycles <= 64'd0;
            c1_acquire_wait_cycles <= 64'd0;
            c1_grant_wait_cycles <= 64'd0;
            c1_release_wait_cycles <= 64'd0;
            c1_quiescent_wait_cycles <= 64'd0;
            c1_handoff_overlap_cycles <= 64'd0;
            fault_events <= 64'd0;
        end else begin
            // Conv may retire before its coarse FRONT command is dispatched.
            // Preserve that speculative completion until the later FRONT
            // adoption performs the ordinary C0 release.
            if (conv_core_prestarted && conv_core_done)
                prestarted_conv_done_q <= 1'b1;
            else if (state_oh_q[S_C0_RELEASE] && c0_release_fire)
                prestarted_conv_done_q <= 1'b0;

            // RETURN first asserts pause, then this flop samples a strictly
            // local stop certificate.  Shared-fabric quiescence is proved by
            // the fabric's independent release epoch and must not feed this
            // owner-state certificate.
            if (fault_q || !state_oh_q[S_LOAN_C0_RETURN] || !c0_grant)
                loan_release_authorized_q <= 1'b0;
            else if (!transformer_compute_loan_window &&
                     loan_local_stop_certificate)
                loan_release_authorized_q <= 1'b1;

            if (fault_q) begin
                c0_release_pending_q <= 1'b0;
                c1_release_pending_q <= 1'b0;
            end else begin
                if (state_oh_q[S_C0_RUN] && conv_core_done_effective)
                    c0_release_pending_q <= 1'b1;
                else if (!c0_grant && c0_release_pending_q)
                    // Grant drops immediately after the fabric accepts the
                    // release, so public VALID is already low.  Retiring the
                    // private pending bit from registered grant on this edge
                    // removes the shared READY -> pending-D feedback cone.
                    c0_release_pending_q <= 1'b0;

                if ((state_oh_q[S_C1_RUN] && transformer_done_effective) ||
                    (state_oh_q[S_C1_RUN] &&
                     transformer_compute_loan_window &&
                     conv_core_prestarted &&
                     !prestarted_conv_done_q))
                    c1_release_pending_q <= 1'b1;
                else if (c1_release_fire)
                    c1_release_pending_q <= 1'b0;

                // Arm the public request one cycle after the registered local
                // authorization.  It remains VALID-until-READY while the
                // shared fabric independently drains its internal tail.
                if (state_oh_q[S_LOAN_C0_RETURN] &&
                    c0_grant && !transformer_compute_loan_window &&
                    loan_release_authorized_q)
                    c0_release_pending_q <= 1'b1;
                else if (state_oh_q[S_LOAN_C0_RETURN] && !c0_grant)
                    c0_release_pending_q <= 1'b0;
            end

            if (!state_oh_q[S_LOAN_C0_RETURN])
                loan_c1_reacquire_issued_q <= 1'b0;
            else if (c1_acquire_fire)
                loan_c1_reacquire_issued_q <= 1'b1;

            if (c0_acquire_valid && !c0_acquire_ready)
                c0_acquire_wait_cycles <= c0_acquire_wait_cycles + 64'd1;
            if (state_oh_q[S_C0_WAIT_GRANT] && !c0_grant)
                c0_grant_wait_cycles <= c0_grant_wait_cycles + 64'd1;
            if (c0_release_valid && !c0_release_ready)
                c0_release_wait_cycles <= c0_release_wait_cycles + 64'd1;
            if (c0_release_valid && !conv_core_quiescent)
                c0_quiescent_wait_cycles <=
                    c0_quiescent_wait_cycles + 64'd1;

            if (c1_acquire_valid && !c1_acquire_ready)
                c1_acquire_wait_cycles <= c1_acquire_wait_cycles + 64'd1;
            if (state_oh_q[S_C1_WAIT_GRANT] && !c1_grant)
                c1_grant_wait_cycles <= c1_grant_wait_cycles + 64'd1;
            if (c1_release_valid && !c1_release_ready)
                c1_release_wait_cycles <= c1_release_wait_cycles + 64'd1;
            if (c1_release_valid && !transformer_core_quiescent)
                c1_quiescent_wait_cycles <=
                    c1_quiescent_wait_cycles + 64'd1;
            if (transformer_phase_active &&
                !transformer_supervisor_start_valid &&
                !state_oh_q[S_C1_RUN] && !state_oh_q[S_C1_RELEASE])
                c1_handoff_overlap_cycles <=
                    c1_handoff_overlap_cycles + 64'd1;

            if (c0_acquire_fire)
                c0_acquisitions <= c0_acquisitions + 64'd1;
            if (c0_release_fire)
                c0_releases <= c0_releases + 64'd1;
            if (c1_acquire_fire)
                c1_acquisitions <= c1_acquisitions + 64'd1;
            if (c1_release_fire)
                c1_releases <= c1_releases + 64'd1;
            if (conv_start_fire)
                conv_core_starts <= conv_core_starts + 64'd1;
            if (state_oh_q[S_C0_RUN] && conv_core_done_effective)
                conv_core_done_events <= conv_core_done_events + 64'd1;
            if (conv_supervisor_done)
                conv_supervisor_done_events <=
                    conv_supervisor_done_events + 64'd1;
            if (transformer_start_fire)
                transformer_core_starts <= transformer_core_starts + 64'd1;
            if (state_oh_q[S_C1_RUN] && transformer_done_effective)
                transformer_core_done_events <=
                    transformer_core_done_events + 64'd1;
            if (transformer_supervisor_done) begin
                transformer_supervisor_done_events <=
                    transformer_supervisor_done_events + 64'd1;
                completed_commands <= completed_commands + 64'd1;
                if (full_inference_q) begin
                    completed_full_inferences <=
                        completed_full_inferences + 64'd1;
                    completed_inferences <= completed_inferences + 64'd1;
                end
            end

            if (state_oh_q[S_IDLE]) begin
                if (conv_supervisor_start_valid)
                    full_inference_q <= 1'b1;
                else if (transformer_supervisor_start_valid)
                    full_inference_q <= 1'b0;
            end

            if (state_oh_q == 16'd0) begin
                fault_q <= 1'b1;
                fault_events <= fault_events + 64'd1;
            end else if (fault_event && !fault_q) begin
                fault_q <= 1'b1;
                fault_events <= fault_events + 64'd1;
            end

            state_oh_q <= state_oh_next;
            conv_pause_q <= conv_pause_next;
            is_loan_c0_window_q <= loan_c0_window_next;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    state_t ref_state_q;
    logic conv_done_prev_q;
    logic transformer_done_prev_q;
    always_ff @(posedge clk) begin
        state_t ref_next;
        ref_next = ref_state_q;
        if (!rst_n || clear) begin
            ref_state_q <= S_IDLE;
            conv_done_prev_q <= 1'b0;
            transformer_done_prev_q <= 1'b0;
        end else begin
            if ((state_oh_q !== oh16(ref_state_q)) ||
                (state !== ref_state_q) || !$onehot(state_oh_q))
                $fatal(1, "V5_DUAL_OWNER_ONEHOT_DRIFT");
            if (is_loan_c0_window_q !==
                ((ref_state_q == S_LOAN_C0_ACQUIRE) ||
                 (ref_state_q == S_LOAN_C0_RUN) ||
                 (ref_state_q == S_LOAN_C0_RETURN)))
                $fatal(1, "V5_DUAL_OWNER_LOAN_WINDOW_DRIFT");
            if ((conv_core_start_valid !==
                 (!local_fault_active && c0_grant &&
                  (ref_state_q == S_C0_START) && conv_supervisor_start_valid &&
                  !conv_core_prestarted)) ||
                (conv_supervisor_start_ready !==
                 (!local_fault_active && c0_grant &&
                  (ref_state_q == S_C0_START) &&
                  (conv_core_prestarted || conv_core_start_ready))) ||
                (transformer_core_start_valid !==
                 (!local_fault_active && c1_grant &&
                  (ref_state_q == S_C1_WAIT_START) &&
                  transformer_supervisor_start_valid)) ||
                (transformer_supervisor_start_ready !==
                 (!local_fault_active && c1_grant &&
                  (ref_state_q == S_C1_WAIT_START) &&
                  transformer_core_start_ready)) ||
                (conv_compute_loan_active !==
                 (!local_fault_active && c0_grant &&
                  ((ref_state_q == S_LOAN_C0_ACQUIRE) ||
                   (ref_state_q == S_LOAN_C0_RUN) ||
                   (ref_state_q == S_LOAN_C0_RETURN)))) ||
                (conv_supervisor_done !==
                 (!local_fault_active && c0_release_fire &&
                  (ref_state_q == S_C0_RELEASE))) ||
                (transformer_supervisor_done !==
                 (!local_fault_active && c1_release_fire &&
                  (ref_state_q == S_C1_RELEASE))) ||
                (c1_preacquired_for_handoff !==
                 ((ref_state_q == S_C1_WAIT_START) && c1_grant &&
                  !transformer_supervisor_start_valid && !local_fault_active)) ||
                (c0_acquire_valid !==
                 (!local_fault_active &&
                  (((ref_state_q == S_IDLE) && conv_supervisor_start_valid) ||
                   (ref_state_q == S_C0_ACQUIRE) ||
                   (ref_state_q == S_LOAN_C0_ACQUIRE)))) ||
                (c1_acquire_valid !==
                 (!local_fault_active &&
                  (((ref_state_q == S_IDLE) && transformer_supervisor_start_valid &&
                    !conv_supervisor_start_valid) ||
                   (ref_state_q == S_C1_ACQUIRE) ||
                   ((ref_state_q == S_LOAN_C0_RETURN) &&
                    !loan_c1_reacquire_issued_q && !c0_grant)))))
                $fatal(1, "V5_DUAL_OWNER_FACTORED_HANDSHAKE_DRIFT");

            unique case (ref_state_q)
                S_IDLE: begin
                    if (conv_supervisor_start_valid)
                        ref_next = c0_acquire_fire ? S_C0_WAIT_GRANT : S_C0_ACQUIRE;
                    else if (transformer_supervisor_start_valid)
                        ref_next = c1_acquire_fire ? S_C1_WAIT_GRANT : S_C1_ACQUIRE;
                end
                S_C0_ACQUIRE: if (c0_acquire_fire) ref_next = S_C0_WAIT_GRANT;
                S_C0_WAIT_GRANT: if (c0_grant) ref_next = S_C0_START;
                S_C0_START: if (conv_phase_start_fire) ref_next = S_C0_RUN;
                S_C0_RUN: if (conv_core_done_effective) ref_next = S_C0_RELEASE;
                S_C0_RELEASE: if (c0_release_fire) ref_next = S_C1_ACQUIRE;
                S_C1_ACQUIRE: if (c1_acquire_fire) ref_next = S_C1_WAIT_GRANT;
                S_C1_WAIT_GRANT: if (c1_grant) ref_next = S_C1_WAIT_START;
                S_C1_WAIT_START: if (transformer_start_fire) ref_next = S_C1_RUN;
                S_C1_RUN: begin
                    if (transformer_done_effective)
                        ref_next = S_C1_RELEASE;
                    else if (transformer_compute_loan_window &&
                             conv_core_prestarted &&
                             !prestarted_conv_done_q)
                        ref_next = S_LOAN_C1_RELEASE;
                end
                S_C1_RELEASE: if (c1_release_fire) ref_next = S_IDLE;
                S_LOAN_C1_RELEASE: if (c1_release_fire) ref_next = S_LOAN_C0_ACQUIRE;
                S_LOAN_C0_ACQUIRE: if (c0_grant) ref_next = transformer_compute_loan_window ? S_LOAN_C0_RUN : S_LOAN_C0_RETURN;
                S_LOAN_C0_RUN: if (!transformer_compute_loan_window) ref_next = S_LOAN_C0_RETURN;
                S_LOAN_C0_RETURN: if (c1_grant) ref_next = S_C1_RUN;
                S_FAULT: ref_next = S_FAULT;
                default: ref_next = S_FAULT;
            endcase
            if (fault_event && !fault_q)
                ref_next = S_FAULT;
            ref_state_q <= ref_next;

            if (!$onehot0({c1_grant, c0_grant}))
                $fatal(1, "V5_DUAL_OWNER_GRANT_NOT_ONEHOT0");
            if (conv_core_start_valid && transformer_core_start_valid)
                $fatal(1, "V5_DUAL_OWNER_OVERLAPPING_CORE_START");
            if (c0_release_valid && c1_release_valid)
                $fatal(1, "V5_DUAL_OWNER_OVERLAPPING_RELEASE");
            if (fault_q && (c0_release_valid || c1_release_valid))
                $fatal(1, "V5_DUAL_OWNER_STICKY_FAULT_RELEASE_VALID");
            if (conv_supervisor_done && !c0_release_fire)
                $fatal(1, "V5_DUAL_OWNER_CONV_DONE_BEFORE_RELEASE");
            if (transformer_supervisor_done && !c1_release_fire)
                $fatal(1, "V5_DUAL_OWNER_TRANSFORMER_DONE_BEFORE_RELEASE");
            if (conv_done_prev_q && conv_supervisor_done)
                $fatal(1, "V5_DUAL_OWNER_CONV_DONE_WIDER_THAN_ONE_CYCLE");
            if (transformer_done_prev_q && transformer_supervisor_done)
                $fatal(1,
                    "V5_DUAL_OWNER_TRANSFORMER_DONE_WIDER_THAN_ONE_CYCLE");
            if (!c0_grant && (conv_core_start_valid || c0_release_valid))
                $fatal(1, "V5_DUAL_OWNER_INACTIVE_C0_PULSE");
            if (!c1_grant &&
                (transformer_core_start_valid || c1_release_valid))
                $fatal(1, "V5_DUAL_OWNER_INACTIVE_C1_PULSE");
            if (!local_fault_active &&
                (state_oh_q[S_LOAN_C0_ACQUIRE] ||
                 state_oh_q[S_LOAN_C0_RETURN]) && !conv_core_pause)
                $fatal(1, "V5_DUAL_OWNER_LOAN_BOUNDARY_NOT_PAUSED");
            if (!local_fault_active &&
                state_oh_q[S_LOAN_C0_RUN] && conv_core_pause)
                $fatal(1, "V5_DUAL_OWNER_LOAN_RUN_UNEXPECTED_PAUSE");
            if (state_oh_q[S_LOAN_C0_RETURN] && c0_release_valid &&
                !loan_release_authorized_q)
                $fatal(1, "V5_DUAL_OWNER_LOAN_RELEASE_BEFORE_CHECKPOINT");

            conv_done_prev_q <= conv_supervisor_done;
            transformer_done_prev_q <= transformer_supervisor_done;
        end
    end
    // synthesis translate_on
`endif
    end else begin : g_static
        // Static mode: 24-PE Shared Array exclusively owned by Conv (C0).
        // C1 is permanently disconnected; TF executes standalone on its 1,140 DSPs.
        localparam logic [1:0] ST_ACQ = 2'd0, ST_READY = 2'd1, ST_RUN = 2'd2, ST_REL = 2'd3;
        logic [1:0] st_q;
        logic st_adopted_q, st_done_released_q, st_emit_done_q;
        wire st_fault = conv_core_fault || shared_fabric_fault;
        assign state = {2'd0, st_q};
        assign loan_local_stop_certificate = 1'b0;
        assign static_c0_ready_for_start = (st_q == ST_READY) && c0_grant && !st_done_released_q && !st_fault;
        assign c0_acquire_valid = (st_q == ST_ACQ) && !c0_grant && !st_fault && rst_n && !clear;
        assign c0_release_valid = (st_q == ST_REL) && c0_grant && !st_fault;
        assign c1_acquire_valid = 1'b0;
        assign c1_release_valid = 1'b0;
        assign conv_core_pause = 1'b0;
        assign conv_compute_loan_active = 1'b0;
        assign conv_core_start_valid = (st_q == ST_READY) && c0_grant && !st_done_released_q &&
            conv_supervisor_start_valid && !conv_core_prestarted && !st_fault;
        assign conv_supervisor_start_ready = !st_fault &&
            (conv_core_prestarted ? 1'b1 : ((st_q == ST_READY) && c0_grant && !st_done_released_q && conv_core_start_ready));
        assign conv_supervisor_done = st_emit_done_q;
        assign conv_supervisor_fault = st_fault;
        assign transformer_core_start_valid = transformer_supervisor_start_valid;
        assign transformer_supervisor_start_ready = transformer_core_start_ready;
        assign transformer_supervisor_done = transformer_core_done;
        assign transformer_supervisor_fault = transformer_core_fault;
        assign busy = (st_q != ST_READY) || st_done_released_q;
        assign fault = st_fault || transformer_core_fault;
        assign conv_phase_active = (st_q == ST_RUN) || (st_q == ST_REL);
        assign transformer_phase_active = 1'b0;
        assign c1_preacquired_for_handoff = 1'b0;
        assign completed_commands = 64'd0;
        assign completed_full_inferences = 64'd0;
        assign completed_inferences = 64'd0;
        assign c0_acquisitions = 64'd0;
        assign c0_releases = 64'd0;
        assign c1_acquisitions = 64'd0;
        assign c1_releases = 64'd0;
        assign conv_core_starts = 64'd0;
        assign conv_core_done_events = 64'd0;
        assign conv_supervisor_done_events = 64'd0;
        assign transformer_core_starts = 64'd0;
        assign transformer_core_done_events = 64'd0;
        assign transformer_supervisor_done_events = 64'd0;
        assign c0_acquire_wait_cycles = 64'd0;
        assign c0_grant_wait_cycles = 64'd0;
        assign c0_release_wait_cycles = 64'd0;
        assign c0_quiescent_wait_cycles = 64'd0;
        assign c1_acquire_wait_cycles = 64'd0;
        assign c1_grant_wait_cycles = 64'd0;
        assign c1_release_wait_cycles = 64'd0;
        assign c1_quiescent_wait_cycles = 64'd0;
        assign c1_handoff_overlap_cycles = 64'd0;
        assign fault_events = 64'd0;
        wire conv_sup_fire_w = conv_supervisor_start_valid && conv_supervisor_start_ready;
        wire conv_launch_w = (conv_core_start_valid && conv_core_start_ready) || conv_prestart_fire_in;
        always_ff @(posedge clk) begin
            st_emit_done_q <= 1'b0;
            if (!rst_n || clear) begin
                st_q <= ST_ACQ;
                st_adopted_q <= 1'b0;
                st_done_released_q <= 1'b0;
            end else begin
                if (conv_sup_fire_w) begin
                    if (st_done_released_q) begin
                        st_done_released_q <= 1'b0;
                        st_emit_done_q <= 1'b1;
                    end else begin
                        st_adopted_q <= 1'b1;
                    end
                end
                case (st_q)
                    ST_ACQ: begin
                        if (c0_grant) st_q <= ST_READY;
                    end
                    ST_READY: begin
                        if (conv_launch_w) st_q <= ST_RUN;
                    end
                    ST_RUN: begin
                        if (conv_core_done) st_q <= ST_REL;
                    end
                    ST_REL: begin
                        if (c0_release_valid && c0_release_ready) begin
                            st_q <= ST_ACQ;
                            if (st_adopted_q || conv_sup_fire_w) begin
                                st_adopted_q <= 1'b0;
                                st_emit_done_q <= 1'b1;
                            end else begin
                                st_done_released_q <= 1'b1;
                            end
                        end
                    end
                endcase
            end
        end
    end
    endgenerate
endmodule
