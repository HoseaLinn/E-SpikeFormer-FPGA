`timescale 1ns/1ps

// Production default-off exact op05 P8 tail array.
//
// Exact signed-10, eight-output op05 tail array.  This is the production-intent
// arithmetic delta: the existing P24 array continues to compute outputs 0..23,
// while this module consumes the same accepted dense activation/G2 event and
// computes outputs 24..31.  Four output pairs x eight four-lane groups x four
// DSP48E1 stages target 128 DSP48E1.
//
// The arithmetic identity is implemented by
// v5_exact_common_event_dual_weight_dsp_pack_group4_bank.  A reserved-credit
// result FIFO makes the fixed-latency cluster safe under atomic-join
// backpressure, including the one-result-per-cycle all-zero-G2 corner.
module v5_op05_exact_p8_tail_array #(
    parameter integer PE_COUNT = 8,
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer BW_ACC = 48,
    parameter integer POS_W = 14,
    parameter integer OUTPUT_W = 10,
    parameter integer TILE_TAG_W = 16,
    parameter integer RESULT_FIFO_DEPTH = 12,
    parameter integer FIFO_PTR_W =
        (RESULT_FIFO_DEPTH <= 1) ? 1 : $clog2(RESULT_FIFO_DEPTH),
    parameter integer FIFO_COUNT_W = $clog2(RESULT_FIFO_DEPTH + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic fault_abort_clear,

    // Reserve one final-result credit at the atomic weight-request launch,
    // before the fixed two-cycle resident-weight response.  Consequently the
    // event sink is unconditionally ready throughout a healthy run.
    input  logic reserve_result_valid,
    output logic reserve_result_ready,

    input  logic event_valid,
    output logic event_ready,
    input  logic event_first,
    input  logic event_last,
    input  logic [POS_W-1:0] event_position,
    input  logic [LANES*3-1:0] event_spike,
    input  logic [LANES-1:0] event_lane_valid,
    input  logic [PE_COUNT-1:0] tail_pe_mask,
    input  logic [PE_COUNT*LANES*BW_W-1:0] tail_weight,
    input  logic [PE_COUNT*BW_ACC-1:0] tail_bias,
    input  logic run_epoch,

    output logic result_valid,
    input  logic result_ready,
    output logic [POS_W-1:0] result_position,
    output logic [OUTPUT_W-1:0] result_output_base,
    output logic [TILE_TAG_W-1:0] result_tile_tag,
    output logic [PE_COUNT-1:0] result_pe_mask,
    output logic [PE_COUNT*BW_ACC-1:0] result_acc,
    output logic result_epoch,

    output logic quiescent,
    output logic fault,
    output logic [63:0] accepted_events,
    output logic [63:0] launched_results,
    output logic [63:0] emitted_results,
    output logic [63:0] result_backpressure_cycles
);
    localparam integer PAIR_COUNT = PE_COUNT / 2;
    localparam integer GROUP_LANES = 4;
    localparam integer GROUP_COUNT = LANES / GROUP_LANES;
    localparam integer PARTIAL_W = 14;
    localparam integer PARTIAL_COUNT = PAIR_COUNT * GROUP_COUNT;
    localparam integer SUM_W = 18;
    localparam integer METADATA_STAGES = 6;

    logic [PE_COUNT*LANES*BW_W/2-1:0] bank_weight0;
    logic [PE_COUNT*LANES*BW_W/2-1:0] bank_weight1;
    logic [LANES*3-1:0] bank_spike;
    logic bank_out_valid;
    logic [PARTIAL_COUNT*PARTIAL_W-1:0] bank_partial0;
    logic [PARTIAL_COUNT*PARTIAL_W-1:0] bank_partial1;

    logic [METADATA_STAGES-1:0] metadata_valid_q;
    logic [PE_COUNT-1:0] metadata_mask_q
        [0:METADATA_STAGES-1];
    logic [PE_COUNT-1:0] metadata_first_q
        [0:METADATA_STAGES-1];
    logic [PE_COUNT-1:0] metadata_last_q
        [0:METADATA_STAGES-1];
    logic [PE_COUNT*POS_W-1:0] metadata_pos_q
        [0:METADATA_STAGES-1];
    logic [PE_COUNT*BW_ACC-1:0] metadata_bias_q
        [0:METADATA_STAGES-1];
    logic metadata_epoch_q [0:METADATA_STAGES-1];

    logic signed [SUM_W-1:0] reduced_sum_d [0:PE_COUNT-1];
    logic signed [SUM_W-1:0] reduced_half0_d [0:PE_COUNT-1];
    logic signed [SUM_W-1:0] reduced_half1_d [0:PE_COUNT-1];
    logic reduce_l0_valid_q;
    logic [PE_COUNT-1:0] reduce_l0_mask_q;
    logic [PE_COUNT-1:0] reduce_l0_first_q;
    logic [PE_COUNT-1:0] reduce_l0_last_q;
    logic [PE_COUNT*POS_W-1:0] reduce_l0_pos_q;
    logic reduce_l0_epoch_q;
    logic signed [BW_ACC-1:0] reduce_l0_bias_q [0:PE_COUNT-1];
    logic signed [SUM_W-1:0] reduce_half0_q [0:PE_COUNT-1];
    logic signed [SUM_W-1:0] reduce_half1_q [0:PE_COUNT-1];
    logic reduce_valid_q;
    logic [PE_COUNT-1:0] reduce_mask_q;
    logic [PE_COUNT-1:0] reduce_first_q;
    logic [PE_COUNT-1:0] reduce_last_q;
    logic [PE_COUNT*POS_W-1:0] reduce_pos_q;
    logic reduce_epoch_q;
    logic signed [BW_ACC-1:0] reduce_bias_q [0:PE_COUNT-1];
    logic signed [BW_ACC-1:0] reduce_sum_q [0:PE_COUNT-1];
    logic signed [BW_ACC-1:0] accumulator_q [0:PE_COUNT-1];
    logic signed [BW_ACC-1:0] retire_sum_d [0:PE_COUNT-1];
    logic [PE_COUNT-1:0] cluster_out_valid_q;
    logic [POS_W-1:0] cluster_out_pos_q [0:PE_COUNT-1];
    logic signed [BW_ACC-1:0] cluster_out_acc_q [0:PE_COUNT-1];
    logic cluster_out_epoch_q;

    logic [POS_W-1:0] result_position_memory [0:RESULT_FIFO_DEPTH-1];
    logic [PE_COUNT*BW_ACC-1:0]
        result_acc_memory [0:RESULT_FIFO_DEPTH-1];
    logic result_epoch_memory [0:RESULT_FIFO_DEPTH-1];
    logic [FIFO_PTR_W-1:0] result_wr_ptr_q;
    logic [FIFO_PTR_W-1:0] result_rd_ptr_q;
    logic [FIFO_COUNT_W-1:0] result_fifo_count_q;
    logic [FIFO_COUNT_W-1:0] reserved_results_q;
    logic [FIFO_COUNT_W:0] result_occupancy;
    logic position_active_q;
    logic [POS_W-1:0] active_position_q;
    logic [POS_W-1:0] next_position_q;
    logic active_epoch_q;

    logic event_fire;
    logic result_fire;
    logic reserve_result_fire;
    logic cluster_result_present;
    logic cluster_result_valid;
    logic cluster_result_contract_ok;
    logic cluster_result_enqueue;
    logic result_credit_available;
    logic fault_q;

    function automatic [FIFO_PTR_W-1:0] fifo_next_ptr(
        input logic [FIFO_PTR_W-1:0] ptr
    );
        begin
            if (ptr == FIFO_PTR_W'(RESULT_FIFO_DEPTH - 1))
                fifo_next_ptr = '0;
            else
                fifo_next_ptr = ptr + 1'b1;
        end
    endfunction

    always_comb begin : exact_tail_datapath
        integer pair_i;
        integer lane_i;
        integer pe_i;
        integer group_i;

        bank_weight0 = '0;
        bank_weight1 = '0;
        bank_spike = '0;
        for (lane_i = 0; lane_i < LANES; lane_i = lane_i + 1)
            bank_spike[lane_i*3 +: 3] =
                event_lane_valid[lane_i] ?
                    event_spike[lane_i*3 +: 3] : 3'd0;

        for (pair_i = 0; pair_i < PAIR_COUNT;
             pair_i = pair_i + 1) begin
            for (lane_i = 0; lane_i < LANES;
                 lane_i = lane_i + 1) begin
                bank_weight0[
                    (pair_i*LANES+lane_i)*BW_W +: BW_W] =
                    tail_weight[
                        ((pair_i*2)*LANES+lane_i)*BW_W +: BW_W];
                bank_weight1[
                    (pair_i*LANES+lane_i)*BW_W +: BW_W] =
                    tail_weight[
                        ((pair_i*2+1)*LANES+lane_i)*BW_W +: BW_W];
            end
        end

        for (pe_i = 0; pe_i < PE_COUNT; pe_i = pe_i + 1) begin
            reduced_half0_d[pe_i] = '0;
            reduced_half1_d[pe_i] = '0;
            for (group_i = 0; group_i < GROUP_COUNT;
                 group_i = group_i + 1) begin
                if (group_i < (GROUP_COUNT / 2)) begin
                    if ((pe_i % 2) == 0)
                        reduced_half0_d[pe_i] =
                            reduced_half0_d[pe_i] +
                            $signed(bank_partial0[
                                ((pe_i/2)*GROUP_COUNT+group_i)*
                                    PARTIAL_W +: PARTIAL_W]);
                    else
                        reduced_half0_d[pe_i] =
                            reduced_half0_d[pe_i] +
                            $signed(bank_partial1[
                                ((pe_i/2)*GROUP_COUNT+group_i)*
                                    PARTIAL_W +: PARTIAL_W]);
                end else begin
                    if ((pe_i % 2) == 0)
                        reduced_half1_d[pe_i] =
                            reduced_half1_d[pe_i] +
                            $signed(bank_partial0[
                                ((pe_i/2)*GROUP_COUNT+group_i)*
                                    PARTIAL_W +: PARTIAL_W]);
                    else
                        reduced_half1_d[pe_i] =
                            reduced_half1_d[pe_i] +
                            $signed(bank_partial1[
                                ((pe_i/2)*GROUP_COUNT+group_i)*
                                    PARTIAL_W +: PARTIAL_W]);
                end
            end
            reduced_sum_d[pe_i] =
                reduce_half0_q[pe_i] + reduce_half1_q[pe_i];
            retire_sum_d[pe_i] = reduce_first_q[pe_i] ?
                (reduce_bias_q[pe_i] + reduce_sum_q[pe_i]) :
                (accumulator_q[pe_i] + reduce_sum_q[pe_i]);
        end
    end

    assign result_valid = (result_fifo_count_q != 0) && !fault_q;
    assign result_position = result_position_memory[result_rd_ptr_q];
    assign result_output_base = OUTPUT_W'(24);
    assign result_tile_tag = TILE_TAG_W'(16'h0501);
    assign result_pe_mask = {PE_COUNT{1'b1}};
    assign result_acc = result_acc_memory[result_rd_ptr_q];
    assign result_epoch = result_epoch_memory[result_rd_ptr_q];
    assign result_fire = result_valid && result_ready;

    assign result_occupancy =
        {1'b0, result_fifo_count_q} +
        {1'b0, reserved_results_q};
    assign result_credit_available =
        (result_occupancy <
         (FIFO_COUNT_W+1)'(RESULT_FIFO_DEPTH)) || result_fire;
    assign reserve_result_ready = rst_n && !clear && !fault_q &&
                                  result_credit_available;
    assign reserve_result_fire =
        reserve_result_valid && reserve_result_ready;
    assign event_ready = rst_n && !clear && !fault_q;
    assign event_fire = event_valid && event_ready;
    assign cluster_result_present = |cluster_out_valid_q;
    assign cluster_result_valid = &cluster_out_valid_q;
    assign cluster_result_contract_ok =
        !cluster_result_present || cluster_result_valid;
    assign cluster_result_enqueue =
        cluster_result_valid && cluster_result_contract_ok &&
        (reserved_results_q != 0);
    assign quiescent =
        (result_fifo_count_q == 0) && (reserved_results_q == 0) &&
        !(|metadata_valid_q) && !reduce_l0_valid_q && !reduce_valid_q &&
        !(|cluster_out_valid_q) && !position_active_q && !fault_q;
    assign fault = fault_q;

    v5_exact_common_event_dual_weight_dsp_pack_group4_bank #(
        .OUTPUT_COUNT(PE_COUNT),
        .PAIR_COUNT(PAIR_COUNT),
        .LANES(LANES),
        .GROUP_LANES(GROUP_LANES),
        .WEIGHT_W(BW_W),
        .SPIKE_W(3),
        .PARTIAL_W(PARTIAL_W)
    ) u_exact_bank (
        .clk(clk),
        .rst_n(rst_n),
        .clear(clear || fault_abort_clear),
        .in_valid(event_fire),
        .in_weight0(bank_weight0),
        .in_weight1(bank_weight1),
        .in_spike(bank_spike),
        .out_valid(bank_out_valid),
        .out_partial0(bank_partial0),
        .out_partial1(bank_partial1)
    );

    always_ff @(posedge clk) begin : tail_array_sequence
        integer pe_i;
        integer metadata_i;

        if (!rst_n || clear || fault_abort_clear) begin
            metadata_valid_q <= '0;
            reduce_l0_valid_q <= 1'b0;
            reduce_valid_q <= 1'b0;
            cluster_out_valid_q <= '0;
            result_wr_ptr_q <= '0;
            result_rd_ptr_q <= '0;
            result_fifo_count_q <= '0;
            reserved_results_q <= '0;
            position_active_q <= 1'b0;
            active_position_q <= '0;
            next_position_q <= '0;
            active_epoch_q <= 1'b0;
            fault_q <= 1'b0;
            accepted_events <= '0;
            launched_results <= '0;
            emitted_results <= '0;
            result_backpressure_cycles <= '0;
            for (pe_i = 0; pe_i < PE_COUNT; pe_i = pe_i + 1) begin
                accumulator_q[pe_i] <= '0;
                cluster_out_pos_q[pe_i] <= '0;
                cluster_out_acc_q[pe_i] <= '0;
            end
            cluster_out_epoch_q <= 1'b0;
        end else begin
            metadata_valid_q[0] <= event_fire;
            if (event_fire) begin
                metadata_mask_q[0] <= tail_pe_mask;
                metadata_first_q[0] <= {PE_COUNT{event_first}};
                metadata_last_q[0] <= {PE_COUNT{event_last}};
                metadata_pos_q[0] <= {PE_COUNT{event_position}};
                metadata_bias_q[0] <= tail_bias;
                metadata_epoch_q[0] <= run_epoch;
                accepted_events <= accepted_events + 64'd1;
            end
            for (metadata_i = 1; metadata_i < METADATA_STAGES;
                 metadata_i = metadata_i + 1) begin
                metadata_valid_q[metadata_i] <=
                    metadata_valid_q[metadata_i-1];
                if (metadata_valid_q[metadata_i-1]) begin
                    metadata_mask_q[metadata_i] <=
                        metadata_mask_q[metadata_i-1];
                    metadata_first_q[metadata_i] <=
                        metadata_first_q[metadata_i-1];
                    metadata_last_q[metadata_i] <=
                        metadata_last_q[metadata_i-1];
                    metadata_pos_q[metadata_i] <=
                        metadata_pos_q[metadata_i-1];
                    metadata_bias_q[metadata_i] <=
                        metadata_bias_q[metadata_i-1];
                    metadata_epoch_q[metadata_i] <=
                        metadata_epoch_q[metadata_i-1];
                end
            end

            reduce_l0_valid_q <= bank_out_valid;
            if (bank_out_valid) begin
                reduce_l0_mask_q <=
                    metadata_mask_q[METADATA_STAGES-1];
                reduce_l0_first_q <=
                    metadata_first_q[METADATA_STAGES-1];
                reduce_l0_last_q <=
                    metadata_last_q[METADATA_STAGES-1];
                reduce_l0_pos_q <=
                    metadata_pos_q[METADATA_STAGES-1];
                reduce_l0_epoch_q <=
                    metadata_epoch_q[METADATA_STAGES-1];
                for (pe_i = 0; pe_i < PE_COUNT; pe_i = pe_i + 1) begin
                    reduce_l0_bias_q[pe_i] <= $signed(
                        metadata_bias_q[METADATA_STAGES-1][
                            pe_i*BW_ACC +: BW_ACC]);
                    reduce_half0_q[pe_i] <= reduced_half0_d[pe_i];
                    reduce_half1_q[pe_i] <= reduced_half1_d[pe_i];
                end
            end

            reduce_valid_q <= reduce_l0_valid_q;
            if (reduce_l0_valid_q) begin
                reduce_mask_q <= reduce_l0_mask_q;
                reduce_first_q <= reduce_l0_first_q;
                reduce_last_q <= reduce_l0_last_q;
                reduce_pos_q <= reduce_l0_pos_q;
                reduce_epoch_q <= reduce_l0_epoch_q;
                for (pe_i = 0; pe_i < PE_COUNT; pe_i = pe_i + 1) begin
                    reduce_bias_q[pe_i] <= reduce_l0_bias_q[pe_i];
                    reduce_sum_q[pe_i] <= {
                        {(BW_ACC-SUM_W){reduced_sum_d[pe_i][SUM_W-1]}},
                        reduced_sum_d[pe_i]
                    };
                end
            end

            cluster_out_valid_q <= '0;
            if (reduce_valid_q) begin
                cluster_out_epoch_q <= reduce_epoch_q;
                for (pe_i = 0; pe_i < PE_COUNT; pe_i = pe_i + 1) begin
                    if (reduce_mask_q[pe_i]) begin
                        accumulator_q[pe_i] <= retire_sum_d[pe_i];
                        if (reduce_last_q[pe_i]) begin
                            cluster_out_valid_q[pe_i] <= 1'b1;
                            cluster_out_pos_q[pe_i] <=
                                reduce_pos_q[pe_i*POS_W +: POS_W];
                            cluster_out_acc_q[pe_i] <= retire_sum_d[pe_i];
                        end
                    end
                end
            end

            if (cluster_result_present) begin
                if (!cluster_result_contract_ok ||
                    !cluster_result_enqueue) begin
                    fault_q <= 1'b1;
                end else begin
                    result_position_memory[result_wr_ptr_q] <=
                        cluster_out_pos_q[0];
                    for (pe_i = 0; pe_i < PE_COUNT; pe_i = pe_i + 1)
                        result_acc_memory[result_wr_ptr_q][
                            pe_i*BW_ACC +: BW_ACC] <=
                            cluster_out_acc_q[pe_i];
                    result_epoch_memory[result_wr_ptr_q] <=
                        cluster_out_epoch_q;
                    result_wr_ptr_q <= fifo_next_ptr(result_wr_ptr_q);
                end
            end

            if (result_fire) begin
                result_rd_ptr_q <= fifo_next_ptr(result_rd_ptr_q);
                emitted_results <= emitted_results + 64'd1;
            end

            unique case ({cluster_result_enqueue, result_fire})
                2'b10:
                    result_fifo_count_q <= result_fifo_count_q + 1'b1;
                2'b01:
                    result_fifo_count_q <= result_fifo_count_q - 1'b1;
                default:
                    result_fifo_count_q <= result_fifo_count_q;
            endcase

            unique case ({reserve_result_fire, cluster_result_enqueue})
                2'b10:
                    reserved_results_q <= reserved_results_q + 1'b1;
                2'b01:
                    reserved_results_q <= reserved_results_q - 1'b1;
                default:
                    reserved_results_q <= reserved_results_q;
            endcase

            if (reserve_result_fire)
                launched_results <= launched_results + 64'd1;
            if (result_valid && !result_ready)
                result_backpressure_cycles <=
                    result_backpressure_cycles + 64'd1;

            if (event_fire &&
                ((event_position >= POS_W'(3136)) ||
                 (tail_pe_mask != {PE_COUNT{1'b1}})))
                fault_q <= 1'b1;
            if (event_fire && event_last &&
                (reserved_results_q == 0))
                fault_q <= 1'b1;
            if (event_fire) begin
                if (event_first) begin
                    if (position_active_q ||
                        (event_position != next_position_q))
                        fault_q <= 1'b1;
                    active_position_q <= event_position;
                    active_epoch_q <= run_epoch;
                    position_active_q <= !event_last;
                end else begin
                    if (!position_active_q ||
                        (event_position != active_position_q) ||
                        (run_epoch != active_epoch_q))
                        fault_q <= 1'b1;
                end
                if (event_last) begin
                    if (!position_active_q && !event_first)
                        fault_q <= 1'b1;
                    position_active_q <= 1'b0;
                    if (event_position + 1'b1 < POS_W'(3136))
                        next_position_q <= event_position + 1'b1;
                    else
                        // A complete certified op05 run returns the checker
                        // to position zero.  The shared operator may execute
                        // another image without globally clearing this bank.
                        next_position_q <= '0;
                end
            end
            if (result_occupancy >
                (FIFO_COUNT_W+1)'(RESULT_FIFO_DEPTH))
                fault_q <= 1'b1;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic held_result_q;
    logic [POS_W-1:0] held_position_q;
    logic [PE_COUNT*BW_ACC-1:0] held_acc_q;
    logic held_epoch_q;

    initial begin
        if ((PE_COUNT != 8) || (LANES != 32) || (BW_W != 10) ||
            (BW_ACC != 48) || (GROUP_LANES != 4) ||
            (GROUP_COUNT != 8) || (PARTIAL_W != 14) ||
            (RESULT_FIFO_DEPTH != 12))
            $fatal(1, "OP05_EXACT_P8_TAIL_STATIC_CONTRACT");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear || fault_abort_clear) begin
            held_result_q <= 1'b0;
        end else begin
            if (bank_out_valid !== metadata_valid_q[METADATA_STAGES-1])
                $fatal(1, "OP05_EXACT_P8_TAIL_METADATA_MISALIGN");
            if (cluster_result_present && !cluster_result_contract_ok)
                $fatal(1, "OP05_EXACT_P8_TAIL_LANE_VALID_DIVERGED");
            if (held_result_q &&
                ((!result_valid) ||
                 (result_position !== held_position_q) ||
                 (result_acc !== held_acc_q) ||
                 (result_epoch !== held_epoch_q)))
                $fatal(1, "OP05_EXACT_P8_TAIL_RESULT_CHANGED_WHILE_STALLED");

            held_result_q <= result_valid && !result_ready;
            if (result_valid && !result_ready) begin
                held_position_q <= result_position;
                held_acc_q <= result_acc;
                held_epoch_q <= result_epoch;
            end
        end
    end
    // synthesis translate_on
`endif
endmodule
