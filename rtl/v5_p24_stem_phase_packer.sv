`timescale 1ns/1ps

// Ordered bridge from the non-backpressurable RGB Stem result ABI to the two
// memories leased by the phase-morph Stage1 path.  No payload RAM is added:
// one position (160 Q6 bits plus its packed spike) and one even-position
// main144 value are the only retained data.
module v5_p24_stem_phase_packer #(
    parameter integer ENABLE_PHASE_MORPH_STEM = 0,
    parameter integer POSITION_COUNT = 12544,
    parameter integer POS_W = 14,
    parameter integer PROVIDER_ADDR_W = 11,
    parameter integer IDENTITY_ADDR_W = 13
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic begin_valid,
    output logic begin_ready,
    input  logic [3:0] begin_epoch,
    output logic capture_active,
    output logic complete,
    output logic fault,

    input  logic stem_spike_valid,
    input  logic [POS_W-1:0] stem_spike_position,
    input  logic [95:0] stem_spike_data,
    input  logic stem_q6_valid,
    input  logic [POS_W-1:0] stem_q6_position,
    input  logic [3:0] stem_q6_channel,
    input  logic signed [31:0] stem_q6_value,

    output logic provider_wr_valid,
    input  logic provider_wr_ready,
    output logic [3:0] provider_wr_bank,
    output logic [PROVIDER_ADDR_W-1:0] provider_wr_addr,
    output logic [71:0] provider_wr_data,
    input  logic provider_wr_commit,
    input  logic provider_wr_idle,

    output logic identity_wr_valid,
    input  logic identity_wr_ready,
    output logic [IDENTITY_ADDR_W-1:0] identity_wr_addr,
    output logic [287:0] identity_wr_data,
    input  logic identity_wr_commit,
    input  logic identity_wr_idle,

    output logic row_commit_valid,
    output logic [3:0] row_commit_epoch,
    output logic [7:0] committed_row_count,
    output logic [63:0] accepted_positions,
    output logic [63:0] accepted_scalars,
    output logic [63:0] emitted_provider_records,
    output logic [63:0] emitted_identity_pairs
);
    logic active_q;
    logic complete_q;
    logic fault_q;
    logic [3:0] epoch_q;
    logic [POS_W-1:0] expected_position_q;
    logic [6:0] expected_row_q;
    logic [6:0] expected_column_q;

    logic position_pending_q;
    logic [POS_W-1:0] pending_position_q;
    logic [3:0] pending_bank_q;
    logic [PROVIDER_ADDR_W-1:0] pending_addr_q;
    logic [47:0] pending_spike_q;
    logic [3:0] scalar_lane_q;
    logic [159:0] q10_q;
    logic [159:0] q10_with_current;
    logic scalar_fits_signed10;
    logic [143:0] even_main144_q;
    logic even_main_valid_q;

    logic provider_valid_q;
    logic [3:0] provider_bank_q;
    logic [PROVIDER_ADDR_W-1:0] provider_addr_q;
    logic [71:0] provider_data_q;
    logic [POS_W-1:0] provider_position_q;
    logic identity_valid_q;
    logic [IDENTITY_ADDR_W-1:0] identity_addr_q;
    logic [287:0] identity_data_q;
    logic [POS_W-1:0] identity_position_q;
    logic provider_commit_pending_q;
    logic [POS_W-1:0] provider_commit_position_q;
    logic identity_commit_pending_q;
    logic [POS_W-1:0] identity_commit_position_q;
    logic [6:0] provider_commit_column_q;
    logic [5:0] identity_commit_pair_column_q;
    logic [POS_W-1:0] provider_expected_commit_position_q;
    logic [POS_W-1:0] identity_expected_commit_position_q;
    logic [7:0] provider_committed_rows_q;
    logic [7:0] identity_committed_rows_q;
    logic [7:0] committed_rows_q;
    logic provider_row_commit,identity_row_commit,common_row_commit;
    logic begin_fire;
    logic provider_fire;
    logic identity_fire;
    logic capture_drained;

    assign scalar_fits_signed10 =
        (stem_q6_value[31:9] == {23{stem_q6_value[9]}});
    always_comb begin
        q10_with_current = q10_q;
        q10_with_current[stem_q6_channel*10 +: 10] =
            stem_q6_value[9:0];
    end

    assign begin_ready = rst_n && !clear &&
        (ENABLE_PHASE_MORPH_STEM != 0) && !active_q &&
        !position_pending_q && !provider_valid_q && !identity_valid_q &&
        provider_wr_idle && identity_wr_idle;
    assign begin_fire = begin_valid && begin_ready;
    assign provider_fire = provider_valid_q && provider_wr_ready;
    assign identity_fire = identity_valid_q && identity_wr_ready;
    assign capture_drained = active_q &&
        (accepted_positions == POSITION_COUNT) &&
        (accepted_scalars == POSITION_COUNT*16) &&
        (emitted_provider_records == POSITION_COUNT) &&
        (emitted_identity_pairs == POSITION_COUNT/2) &&
        (provider_committed_rows_q == 8'd112) &&
        (identity_committed_rows_q == 8'd112) &&
        !position_pending_q && !even_main_valid_q &&
        !provider_valid_q && !identity_valid_q &&
        !provider_commit_pending_q && !identity_commit_pending_q &&
        provider_wr_idle && identity_wr_idle;

    assign capture_active = active_q && !complete_q && !fault_q;
    assign complete = complete_q && !fault_q;
    assign fault = fault_q;
    assign provider_wr_valid = provider_valid_q && !fault_q;
    assign provider_wr_bank = provider_bank_q;
    assign provider_wr_addr = provider_addr_q;
    assign provider_wr_data = provider_data_q;
    assign identity_wr_valid = identity_valid_q && !fault_q;
    assign identity_wr_addr = identity_addr_q;
    assign identity_wr_data = identity_data_q;
    assign row_commit_valid = (active_q || complete_q) && !fault_q;
    assign row_commit_epoch = epoch_q;
    // The later consumer's row commit advances the common row count on the
    // SAME edge as the old min(provider,identity). Registered publication
    // removes that eight-bit comparator/mux from the remote phase-ready cone.
    // No new row delay, extra stream buffer, or ownership exception is added.
    assign provider_row_commit = provider_wr_commit &&
        provider_commit_pending_q && (provider_commit_column_q == 7'd111);
    assign identity_row_commit = identity_wr_commit &&
        identity_commit_pending_q && (identity_commit_pair_column_q == 6'd55);
    assign common_row_commit = (provider_row_commit && identity_row_commit) ||
        (provider_row_commit &&
         (provider_committed_rows_q < identity_committed_rows_q)) ||
        (identity_row_commit &&
         (identity_committed_rows_q < provider_committed_rows_q));
    assign committed_row_count = committed_rows_q;
    always_ff @(posedge clk) begin
        if (!rst_n || clear || begin_fire)
            committed_rows_q <= '0;
        else if (common_row_commit)
            committed_rows_q <= committed_rows_q + 8'd1;
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            active_q <= 1'b0;
            complete_q <= 1'b0;
            fault_q <= 1'b0;
            epoch_q <= '0;
            expected_position_q <= '0;
            expected_row_q <= '0;
            expected_column_q <= '0;
            position_pending_q <= 1'b0;
            pending_position_q <= '0;
            pending_bank_q <= '0;
            pending_addr_q <= '0;
            pending_spike_q <= '0;
            scalar_lane_q <= '0;
            // 26101931: the four wide payload registers below are observed only
            // through even_main_valid_q/provider_valid_q/identity_valid_q and
            // the commit-pending flags, all of which still clear in this same
            // cycle; a stale payload can never reach the bank or identity
            // memories. Dropping their reset removes 664 synchronous-clear
            // loads from the net that hierarchy rebuild sank into this module
            // (2711 loads in the routed 250MHz design).
            even_main_valid_q <= 1'b0;
            provider_valid_q <= 1'b0;
            provider_bank_q <= '0;
            provider_addr_q <= '0;
            provider_position_q <= '0;
            identity_valid_q <= 1'b0;
            identity_addr_q <= '0;
            identity_position_q <= '0;
            provider_commit_pending_q <= 1'b0;
            provider_commit_position_q <= '0;
            identity_commit_pending_q <= 1'b0;
            identity_commit_position_q <= '0;
            provider_commit_column_q <= '0;
            identity_commit_pair_column_q <= '0;
            provider_expected_commit_position_q <= '0;
            identity_expected_commit_position_q <= POS_W'(1);
            provider_committed_rows_q <= '0;
            identity_committed_rows_q <= '0;
            accepted_positions <= '0;
            accepted_scalars <= '0;
            emitted_provider_records <= '0;
            emitted_identity_pairs <= '0;
        end else begin
            if (provider_wr_commit) begin
                if (!provider_commit_pending_q) begin
                    fault_q <= 1'b1;
                end else begin
                    provider_commit_pending_q <= 1'b0;
                    provider_expected_commit_position_q <=
                        provider_expected_commit_position_q + 1'b1;
                    if (provider_commit_column_q == 7'd111) begin
                        provider_commit_column_q <= '0;
                        provider_committed_rows_q <=
                            provider_committed_rows_q + 1'b1;
                    end else begin
                        provider_commit_column_q <=
                            provider_commit_column_q + 1'b1;
                    end
                end
            end
            if (identity_wr_commit) begin
                if (!identity_commit_pending_q) begin
                    fault_q <= 1'b1;
                end else begin
                    identity_commit_pending_q <= 1'b0;
                    identity_expected_commit_position_q <=
                        identity_expected_commit_position_q + POS_W'(2);
                    if (identity_commit_pair_column_q == 6'd55) begin
                        identity_commit_pair_column_q <= '0;
                        identity_committed_rows_q <=
                            identity_committed_rows_q + 1'b1;
                    end else begin
                        identity_commit_pair_column_q <=
                            identity_commit_pair_column_q + 1'b1;
                    end
                end
            end

            if (provider_fire) begin
                if (provider_commit_pending_q && !provider_wr_commit)
                    fault_q <= 1'b1;
                provider_valid_q <= 1'b0;
                provider_commit_pending_q <= 1'b1;
                provider_commit_position_q <= provider_position_q;
                emitted_provider_records <= emitted_provider_records + 1'b1;
            end
            if (identity_fire) begin
                if (identity_commit_pending_q && !identity_wr_commit)
                    fault_q <= 1'b1;
                identity_valid_q <= 1'b0;
                identity_commit_pending_q <= 1'b1;
                identity_commit_position_q <= identity_position_q;
                emitted_identity_pairs <= emitted_identity_pairs + 1'b1;
            end

            if (begin_fire) begin
                active_q <= 1'b1;
                complete_q <= 1'b0;
                fault_q <= 1'b0;
                epoch_q <= begin_epoch;
                expected_position_q <= '0;
                expected_row_q <= '0;
                expected_column_q <= '0;
                position_pending_q <= 1'b0;
                scalar_lane_q <= '0;
                q10_q <= '0;
                even_main_valid_q <= 1'b0;
                provider_commit_pending_q <= 1'b0;
                identity_commit_pending_q <= 1'b0;
                provider_commit_column_q <= '0;
                identity_commit_pair_column_q <= '0;
                provider_expected_commit_position_q <= '0;
                identity_expected_commit_position_q <= POS_W'(1);
                provider_committed_rows_q <= '0;
                identity_committed_rows_q <= '0;
                accepted_positions <= '0;
                accepted_scalars <= '0;
                emitted_provider_records <= '0;
                emitted_identity_pairs <= '0;
            end else if (capture_active) begin
                if (stem_spike_valid) begin
                    if (position_pending_q ||
                        (stem_spike_position != expected_position_q) ||
                        (stem_spike_data[95:48] != 0) ||
                        (accepted_positions >= POSITION_COUNT)) begin
                        fault_q <= 1'b1;
                    end else begin
                        position_pending_q <= 1'b1;
                        pending_position_q <= stem_spike_position;
                        pending_bank_q <= 4'(
                            expected_column_q +
                            ((expected_row_q << 3) - expected_row_q));
                        pending_addr_q <= PROVIDER_ADDR_W'(
                            ((expected_row_q << 3) - expected_row_q) +
                            (expected_column_q >> 4));
                        pending_spike_q <= stem_spike_data[47:0];
                        scalar_lane_q <= '0;
                        q10_q <= '0;
                        accepted_positions <= accepted_positions + 1'b1;
                        expected_position_q <= expected_position_q + 1'b1;
                        if (expected_column_q == 7'd111) begin
                            expected_column_q <= '0;
                            expected_row_q <= expected_row_q + 1'b1;
                        end else begin
                            expected_column_q <= expected_column_q + 1'b1;
                        end
                    end
                end

                if (stem_q6_valid) begin
                    if (!position_pending_q ||
                        (stem_q6_position != pending_position_q) ||
                        (stem_q6_channel != scalar_lane_q) ||
                        !scalar_fits_signed10) begin
                        fault_q <= 1'b1;
                    end else begin
                        q10_q <= q10_with_current;
                        accepted_scalars <= accepted_scalars + 1'b1;
                        if (scalar_lane_q == 4'd15) begin
                            if (provider_valid_q ||
                                (pending_position_q[0] &&
                                 (identity_valid_q ||
                                  !even_main_valid_q))) begin
                                fault_q <= 1'b1;
                            end else begin
                                provider_valid_q <= 1'b1;
                                provider_bank_q <= pending_bank_q;
                                provider_addr_q <= pending_addr_q;
                                provider_position_q <=
                                    pending_position_q;
                                provider_data_q <= {
                                    epoch_q, 1'b1, 1'b1, 1'b1,
                                    pending_position_q[0],
                                    q10_with_current[159:144],
                                    pending_spike_q
                                };
                                if (pending_position_q[0]) begin
                                    identity_valid_q <= 1'b1;
                                    identity_addr_q <=
                                        IDENTITY_ADDR_W'(
                                            pending_position_q >> 1);
                                    identity_position_q <=
                                        pending_position_q;
                                    identity_data_q <= {
                                        q10_with_current[143:0],
                                        even_main144_q
                                    };
                                    even_main_valid_q <= 1'b0;
                                end else begin
                                    even_main144_q <=
                                        q10_with_current[143:0];
                                    even_main_valid_q <= 1'b1;
                                end
                                position_pending_q <= 1'b0;
                                scalar_lane_q <= '0;
                            end
                        end else begin
                            scalar_lane_q <= scalar_lane_q + 1'b1;
                        end
                    end
                end
            end

            if (capture_drained) begin
                complete_q <= 1'b1;
                active_q <= 1'b0;
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (ENABLE_PHASE_MORPH_STEM != 1))
            $fatal(1, "P24_STEM_PHASE_PACKER_PARAMETER");
        if ((POSITION_COUNT != 12544) || (POS_W != 14) ||
            (PROVIDER_ADDR_W < 10) || (IDENTITY_ADDR_W < 13))
            $fatal(1, "P24_STEM_PHASE_PACKER_STATIC_CONTRACT");
    end
    always_ff @(posedge clk) begin
        if (rst_n && !clear && capture_active && stem_q6_valid &&
            !scalar_fits_signed10)
            $fatal(1, "P24_STEM_PHASE_PACKER_SIGNED10_RANGE");
        if (rst_n && !clear && provider_valid_q &&
            (provider_data_q[67:65] != 3'b111))
            $fatal(1, "P24_STEM_PHASE_PACKER_CERTIFICATE");
        if (rst_n && !clear && provider_wr_commit &&
            !provider_commit_pending_q)
            $fatal(1, "P24_STEM_PHASE_PROVIDER_COMMIT_WITHOUT_HANDSHAKE");
        if (rst_n && !clear && provider_wr_commit &&
            provider_commit_pending_q &&
            (provider_commit_position_q !=
             provider_expected_commit_position_q))
            $fatal(1, "P24_STEM_PHASE_PROVIDER_COMMIT_ORDER");
        if (rst_n && !clear && identity_wr_commit &&
            !identity_commit_pending_q)
            $fatal(1, "P24_STEM_PHASE_IDENTITY_COMMIT_WITHOUT_HANDSHAKE");
        if (rst_n && !clear && identity_wr_commit &&
            identity_commit_pending_q &&
            (identity_commit_position_q !=
             identity_expected_commit_position_q))
            $fatal(1, "P24_STEM_PHASE_IDENTITY_COMMIT_ORDER");
        if (rst_n && !clear &&
            ((provider_committed_rows_q > 8'd112) ||
             (identity_committed_rows_q > 8'd112)))
            $fatal(1, "P24_STEM_PHASE_ROW_COMMIT_OVERFLOW");
        if (rst_n && !clear &&
            ((provider_committed_rows_q >
              identity_committed_rows_q + 1'b1) ||
             (identity_committed_rows_q >
              provider_committed_rows_q + 1'b1)))
            $fatal(1, "P24_STEM_PHASE_ROW_COMMIT_DIVERGENCE");
    end
    assert property (@(posedge clk) disable iff(!rst_n || clear)
        committed_rows_q ==
        ((provider_committed_rows_q < identity_committed_rows_q) ?
         provider_committed_rows_q : identity_committed_rows_q))
        else $fatal(1,"P24 common row certificate differs from exact min");
    // synthesis translate_on
`endif
endmodule
