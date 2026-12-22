`timescale 1ns/1ps

// Independent Transformer linear endpoint. The existing 444-DSP arithmetic
// moves here; it is not duplicated in the shared Conv/TF operator.
// 2026-09-26: decode next-tile transport into a narrow-write BRAM staging
// bank while the current tile computes. After every result drains, activation
// copies one 320-bit record/cycle into a single 32-deep RAM32M work bank.
// The DDR/decode phases overlap compute without replicating the wide work bank.
module v8_tf_private_linear_endpoint #(
    parameter integer SPATIAL_LANES = 1,
    parameter integer POS_W = 8,
    parameter integer POSITION_COUNT_W = 8,
    parameter integer GROUP_W = 7,
    parameter integer OUTPUT_W = 10,
    parameter integer TILE_TAG_W = 16,
    parameter integer ACC_W = 48,
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0,
    parameter integer ENABLE_R8_TF_ZERO_ISOLATION = 0,
    parameter integer STATIC_SHARED_ARRAY = 0
)(
    input wire att_share_valid,
    input wire [863:0] att_share_a,
    input wire [95:0] att_share_b,
    output wire [895:0] att_share_p,
    input logic clk, rst_n, clear,
    input logic stage_begin_valid,
    output logic stage_begin_ready,
    input logic [GROUP_W-1:0] stage_begin_group_count,
    input logic [4:0] stage_begin_output_count,
    input logic [TILE_TAG_W-1:0] stage_begin_tile_tag,
    input tri0 stage_begin_depthwise,
    input tri0 [OUTPUT_W-1:0] stage_begin_output_base,
    input logic stage_weight_valid,
    output logic stage_weight_ready,
    input logic [63:0] stage_weight_data,
    input logic stage_weight_last,
    input logic stage_bias_valid,
    output logic stage_bias_ready,
    input logic [63:0] stage_bias_data,
    input logic stage_bias_last,
    output logic stage_done, stage_active, staged_ready,
    input logic activate_valid,
    input tri0 use_unowned_activate_block,
    input tri0 activate_block_start,
    output logic activate_ready,
    output logic copy_active,
    output logic copy_done,
    input logic start_valid,
    output logic start_ready,
    input logic [POSITION_COUNT_W-1:0] cfg_position_count,
    input logic [GROUP_W-1:0] cfg_group_count,
    input logic [OUTPUT_W-1:0] cfg_output_base,
    input logic [TILE_TAG_W-1:0] cfg_tile_tag,
    input tri0 cfg_depthwise,
    input logic cfg_use_group_mask,
    input logic group_mask_valid,
    output logic group_mask_ready,
    input logic [POS_W-1:0] group_mask_position,
    input logic [23:0] group_mask_bits,
    output logic busy, done, fault,
    output logic activation_req_valid,
    input logic activation_req_ready,
    output logic [POS_W-1:0] activation_req_position,
    output logic [GROUP_W-1:0] activation_req_group,
    input logic activation_rsp_valid,
    output logic activation_rsp_ready,
    input logic [POS_W-1:0] activation_rsp_position,
    input logic [GROUP_W-1:0] activation_rsp_group,
    input logic [383:0] activation_rsp_parallel_spike,
    input logic [95:0] activation_rsp_spike,
    input logic [31:0] activation_rsp_lane_valid,
    output logic result_valid,
    input logic result_ready,
    output wire [POS_W-1:0] result_position,
    output wire [OUTPUT_W-1:0] result_output_base,
    output wire [TILE_TAG_W-1:0] result_tile_tag,
    output wire [23:0] result_pe_mask,
    output wire [24*ACC_W-1:0] result_acc,
    input wire power_root_clk
);
    generate if((SPATIAL_LANES>=1 && SPATIAL_LANES<=3) || SPATIAL_LANES==4)begin:g_quad
        v8_zcu102_parallel_linear_endpoint #(
            .ENABLE_R7_COARSE_CLOCK_GATING(ENABLE_R7_COARSE_CLOCK_GATING),
            .ENABLE_R8_TF_ZERO_ISOLATION(ENABLE_R8_TF_ZERO_ISOLATION),
            .STATIC_SHARED_ARRAY(STATIC_SHARED_ARRAY),
            .SPATIAL_LANES(SPATIAL_LANES),.POS_W(POS_W),.POSITION_COUNT_W(POSITION_COUNT_W),.GROUP_W(GROUP_W),
            .OUTPUT_W(OUTPUT_W),.TILE_TAG_W(TILE_TAG_W),.ACC_W(ACC_W)
        ) parallel_endpoint(.*);
    end else begin:g_serial
    logic active_valid_q;
    logic [4:0] stage_groups_q, active_groups_q, stage_outputs_q;
    logic [TILE_TAG_W-1:0] stage_tag_q, active_tag_q;
    logic [23:0] active_mask_q;
    logic [767:0] stage_bias_q, active_bias_q;
    logic [4:0] write_group_q, write_pe_q, bias_pair_q;
    logic weights_done_q, biases_done_q;
    logic local_fault_q;
    wire begin_fire = stage_begin_valid && stage_begin_ready;
    wire activate_fire = activate_valid && activate_ready;
    wire start_fire = start_valid && start_ready;
    wire [319:0] decoded_record;
    wire decoded_valid, decoded_last, decoder_ready, decoder_fault;
    wire decoded_fire = decoded_valid && stage_active && !weights_done_q;
    wire weight_fire = stage_weight_valid && stage_weight_ready;
    wire bias_fire = stage_bias_valid && stage_bias_ready;
    // 24 output channels * 24 input groups, one decoded 320-bit record.
    // Staging and copy are disjoint; active arithmetic owns another memory.
    // 512 records fit five RAMB36 primitives. The 64-record tail uses
    // single-port LUTRAM instead of rounding every BRAM width slice to 1K.
    (* ram_style="block" *) logic [319:0] staged_main [0:511];
    logic [9:0] stage_records_q, fetch_count_q;
    logic copy_valid_q;
    logic [319:0] copy_main_q, copy_tail_q;
    logic copy_tail_select_q;
    wire [319:0] copy_data_q = copy_tail_select_q ? copy_tail_q : copy_main_q;
    wire [319:0] tail_read;
    wire [5:0] tail_address = copy_active ? fetch_count_q[5:0] : stage_records_q[5:0];
    wire tail_write = decoded_fire && stage_records_q[9];
    wire fetch_record = copy_active && (fetch_count_q < stage_records_q);
    wire copy_write = copy_active && copy_valid_q;
    wire copy_last = (write_group_q==active_groups_q-1'b1) &&
                     (write_pe_q==stage_outputs_q-1'b1);
    always_ff @(posedge clk) begin
        if (decoded_fire && !stage_records_q[9]) staged_main[stage_records_q[8:0]] <= decoded_record;
        if (fetch_record) begin
            copy_main_q <= staged_main[fetch_count_q[8:0]];
            copy_tail_q <= tail_read;
            copy_tail_select_q <= fetch_count_q[9];
        end
    end
    for (genvar bit_index=0;bit_index<320;bit_index++) begin : g_staging_tail
        RAM64X1S #(.INIT(64'b0)) u_ram (
            .WCLK(clk),.WE(tail_write),.D(decoded_record[bit_index]),
            .A0(tail_address[0]),.A1(tail_address[1]),.A2(tail_address[2]),
            .A3(tail_address[3]),.A4(tail_address[4]),.A5(tail_address[5]),
            .O(tail_read[bit_index]));
    end
    wire [7679:0] read_weights;
    logic [POSITION_COUNT_W-1:0] positions_q;
    logic [OUTPUT_W-1:0] output_base_q;
    logic [POS_W-1:0] request_position_q;
    logic [4:0] request_group_q;
    logic requests_done_q;
    logic use_mask_q, mask_valid_q, mask_first_q;
    logic [23:0] remaining_mask_q, active_group_mask_q;
    logic [23:0] next_mask_q;
    logic next_mask_valid_q, masks_received_q;
    logic [POS_W-1:0] mask_receive_position_q;
    wire [23:0] masked_support = group_mask_bits & active_group_mask_q;
    // Provider retirement is tied to the physical final group. Preserve that
    // sentinel even when it is zero; all earlier exact-zero groups may vanish.
    wire [23:0] final_group_onehot = active_group_mask_q & ~(active_group_mask_q>>1);
    wire [23:0] after_group = remaining_mask_q & (remaining_mask_q - 24'd1);
    logic [4:0] selected_group;
    // Ordered request metadata carries sparse first/last across the provider.
    // Payload is unreset LUTRAM; occupancy owns validity through clear/start.
    localparam integer META_W = POS_W + 7;
    (* ram_style="distributed" *) logic [META_W-1:0] issue_meta [0:15];
    logic [3:0] issue_write_q, issue_read_q;
    logic [4:0] issue_count_q;
    wire [META_W-1:0] response_meta = issue_meta[issue_read_q];
    wire request_last = use_mask_q ? (remaining_mask_q==final_group_onehot) :
        (request_group_q==active_groups_q-1'b1);
    wire request_first = use_mask_q ? mask_first_q : (request_group_q==0);
    wire mask_fire = group_mask_valid && group_mask_ready;
    always_comb begin
        selected_group = 0;
        for (integer g=23;g>=0;g=g-1)
            if (remaining_mask_q[g]) selected_group = 5'(g);
    end
    logic [4:0] result_reservations_q;
    logic math_valid_q, math_first_q, math_last_q;
    logic [POS_W-1:0] math_position_q;
    logic [95:0] math_spikes_q;
    wire math_valid, math_fault;
    wire response_fire = activation_rsp_valid && activation_rsp_ready;
    wire request_fire = activation_req_valid && activation_req_ready;
    wire response_last = response_meta[0];
    wire result_fire = result_valid && result_ready;

    assign fault = local_fault_q || decoder_fault || math_fault;
    assign stage_begin_ready = rst_n && !clear && !fault &&
        !stage_active && !staged_ready && !copy_active && !copy_done;
    assign stage_weight_ready = rst_n && !clear && !fault &&
        stage_active && !weights_done_q && decoder_ready;
    assign stage_bias_ready = rst_n && !clear && !fault &&
        stage_active && !biases_done_q;
    // Preserve staged_ready through the frontend's registered refill_done
    // certificate. The shared endpoint obtains this delay from its token cut;
    // the private endpoint must provide it explicitly before bank switching.
    assign activate_ready = rst_n && !clear && !fault && staged_ready && !stage_done &&
        !copy_active && !busy && !math_valid && (result_reservations_q == 0);
    wire effective_activate_block_start = use_unowned_activate_block ?
        activate_block_start : activate_valid;
    assign start_ready = rst_n && !clear && !fault && active_valid_q &&
        !copy_active && !busy && !math_valid && !effective_activate_block_start && !copy_done;
    assign activation_req_valid = rst_n && !clear && !fault && busy &&
        !requests_done_q && (issue_count_q<16) && (!use_mask_q || mask_valid_q);
    assign activation_req_position = request_position_q;
    assign activation_req_group = GROUP_W'(use_mask_q ? selected_group : request_group_q);
    // Registered next-position credit cuts the request/priority-encoder path
    // out of the shell's synchronous support-BRAM next-address calculation.
    // Direct fill/bypass below sustains one-mask/cycle for sentinel-only rows.
    assign group_mask_ready = rst_n && !clear && !fault && busy && use_mask_q &&
        !next_mask_valid_q && !masks_received_q;
    // A last group reserves a result slot BEFORE entering the fixed-latency
    // arithmetic. Credits cover the pipeline and the output FIFO together.
    assign activation_rsp_ready = rst_n && !clear && !fault && busy &&
        (issue_count_q!=0) && (!response_last || (result_reservations_q < 5'd12));
    assign result_valid = math_valid && busy && !fault;
    assign result_output_base = output_base_q;
    assign result_tile_tag = active_tag_q;
    always_ff @(posedge clk) if (request_fire)
        issue_meta[issue_write_q] <= {activation_req_position,
            activation_req_group[4:0],request_first,request_last};

    v8_tf_compact_bitplane_decoder u_decoder (
        .clk(clk), .rst_n(rst_n), .clear(clear), .start(begin_fire),
        .record_count(12'(stage_begin_group_count)*12'(stage_begin_output_count)),
        .s_valid(stage_weight_valid && stage_active && !weights_done_q),
        .s_ready(decoder_ready), .s_data(stage_weight_data), .s_last(stage_weight_last),
        .m_valid(decoded_valid), .m_ready(stage_active && !weights_done_q),
        .m_record(decoded_record), .m_last(decoded_last),
        .busy(), .done(), .fault(decoder_fault), .input_beats(), .output_records()
    );

    for (genvar pe=0; pe<24; pe++) begin : g_weight_bank
        wire [319:0] memory_out;
        logic [319:0] read_q;
        wire [4:0] address = copy_active ? write_group_q : activation_rsp_group[4:0];
        wire write_enable = copy_write && (write_pe_q==pe);
        for (genvar segment=0; segment<40; segment++) begin : g_ram
            // All four two-bit ports share an address: all 64 bits/LUT are
            // useful. Writing and arithmetic reading occur in disjoint epochs.
            RAM32M #(.INIT_A(64'b0),.INIT_B(64'b0),.INIT_C(64'b0),.INIT_D(64'b0)) u_ram (
                .WCLK(clk),.WE(write_enable),
                .ADDRA(address),.ADDRB(address),.ADDRC(address),.ADDRD(address),
                .DIA(copy_data_q[segment*8+:2]), .DIB(copy_data_q[segment*8+2+:2]),
                .DIC(copy_data_q[segment*8+4+:2]), .DID(copy_data_q[segment*8+6+:2]),
                .DOA(memory_out[segment*8+:2]), .DOB(memory_out[segment*8+2+:2]),
                .DOC(memory_out[segment*8+4+:2]), .DOD(memory_out[segment*8+6+:2]));
        end
        always_ff @(posedge clk) read_q <= memory_out;
        assign read_weights[pe*320+:320] = read_q;
    end

    v8_tf_dual_position_compute #(
        .POS_W(POS_W), .ACC_W(ACC_W), .POSITION_OFFSET(0), .USE_FABRIC_REDUCTION(1)
    ) u_linear_math (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .in_valid(math_valid_q), .in_first(math_first_q), .in_last(math_last_q),
        .in_position(math_position_q), .in_weight(read_weights),
        .in_bias(active_bias_q), .in_spike(math_spikes_q),
        .in_mask(active_mask_q), .out_valid(math_valid),
        .out_ready(result_ready && busy && !fault),
        .out_position(result_position), .out_mask(result_pe_mask),
        .out_acc(result_acc), .fault(math_fault),
        .operand_clk(clk)
    );

    always_ff @(posedge clk) begin
        stage_done <= 1'b0;
        copy_done <= 1'b0;
        done <= 1'b0;
        if (!rst_n || clear) begin
            stage_active<=0; staged_ready<=0; copy_active<=0;
            stage_records_q<=0; fetch_count_q<=0; copy_valid_q<=0;
            active_valid_q<=0; active_mask_q<=0;
            stage_groups_q<=0; active_groups_q<=0; stage_outputs_q<=0;
            stage_tag_q<=0; active_tag_q<=0;
            write_group_q<=0; write_pe_q<=0; bias_pair_q<=0;
            weights_done_q<=0; biases_done_q<=0; local_fault_q<=0;
            busy<=0; requests_done_q<=0; result_reservations_q<=0;
            request_position_q<=0; request_group_q<=0;
            use_mask_q<=0; mask_valid_q<=0; mask_first_q<=1; remaining_mask_q<=0;
            next_mask_q<=0; next_mask_valid_q<=0; masks_received_q<=0; mask_receive_position_q<=0;
            active_group_mask_q<=0; issue_write_q<=0; issue_read_q<=0; issue_count_q<=0;
            positions_q<=0; output_base_q<=0; math_valid_q<=0;
        end else begin
            math_valid_q <= response_fire;
            if (begin_fire) begin
                stage_active<=1; stage_records_q<=0;
                stage_groups_q<=stage_begin_group_count[4:0];
                stage_outputs_q<=stage_begin_output_count; stage_tag_q<=stage_begin_tile_tag;
                write_group_q<=0; write_pe_q<=0; bias_pair_q<=0;
                weights_done_q<=0; biases_done_q<=0;
                if (stage_begin_group_count==0 || stage_begin_group_count>24 ||
                    !(stage_begin_output_count==8 || stage_begin_output_count==16 || stage_begin_output_count==24))
                    local_fault_q<=1;
            end
            copy_valid_q <= fetch_record;
            if (fetch_record) fetch_count_q <= fetch_count_q + 1'b1;
            if (decoded_fire) begin
                stage_records_q <= stage_records_q + 1'b1;
                if (decoded_last != (stage_records_q==
                    10'(stage_groups_q)*10'(stage_outputs_q)-1'b1)) local_fault_q<=1;
                if (decoded_last) weights_done_q<=1;
            end
            if (copy_write) begin
                if (write_group_q==active_groups_q-1'b1) begin
                    write_group_q<=0; write_pe_q<=write_pe_q+1'b1;
                end else write_group_q<=write_group_q+1'b1;
                if (copy_last) begin
                    copy_active<=0; copy_done<=1; active_valid_q<=1;
                end
            end
            if (bias_fire) begin
                bias_pair_q<=bias_pair_q+1'b1;
                if (stage_bias_last != (bias_pair_q==(stage_outputs_q>>1)-1'b1)) local_fault_q<=1;
                if (stage_bias_last) biases_done_q<=1;
            end
            if (stage_active && weights_done_q && biases_done_q) begin
                stage_active<=0; staged_ready<=1; stage_done<=1;
            end
            if (activate_fire) begin
                copy_active<=1; fetch_count_q<=0; copy_valid_q<=0;
                write_group_q<=0; write_pe_q<=0;
                active_groups_q<=stage_groups_q; active_tag_q<=stage_tag_q;
                for (integer g=0; g<24; g++) active_group_mask_q[g]<=(g<stage_groups_q);
                active_bias_q<=stage_bias_q;
                for (integer pe=0; pe<24; pe++) active_mask_q[pe]<=(pe<stage_outputs_q);
                staged_ready<=0;
            end
            if (start_fire) begin
                busy<=1; positions_q<=cfg_position_count; output_base_q<=cfg_output_base;
                request_position_q<=0; request_group_q<=0; requests_done_q<=0;
                result_reservations_q<=0; use_mask_q<=cfg_use_group_mask;
                mask_valid_q<=0; mask_first_q<=1; remaining_mask_q<=0;
                next_mask_valid_q<=0; masks_received_q<=0; mask_receive_position_q<=0;
                issue_write_q<=0; issue_read_q<=0; issue_count_q<=0;
                if (cfg_position_count==0 || cfg_group_count!=GROUP_W'(active_groups_q) ||
                    cfg_tile_tag!=active_tag_q) local_fault_q<=1;
            end
            if (request_fire) begin
                issue_write_q<=issue_write_q+1'b1;
                if (use_mask_q) begin
                    remaining_mask_q<=after_group; mask_first_q<=0;
                    if (request_last) begin
                        mask_valid_q<=next_mask_valid_q;
                        mask_first_q<=1;
                        remaining_mask_q<=next_mask_q;
                        next_mask_valid_q<=0;
                    end
                end
                if (request_last) begin
                    request_group_q<=0;
                    if (request_position_q==positions_q-1'b1) requests_done_q<=1;
                    else request_position_q<=request_position_q+1'b1;
                end else request_group_q<=request_group_q+1'b1;
            end
            if (mask_fire) begin
                // Empty positions read the final zero group for a bias-only
                // result and ordinary provider position/lifetime retirement.
                if (!mask_valid_q || (request_fire && request_last)) begin
                    remaining_mask_q<=masked_support | final_group_onehot;
                    mask_valid_q<=1; mask_first_q<=1;
                end else begin
                    next_mask_q<=masked_support | final_group_onehot;
                    next_mask_valid_q<=1;
                end
                if (group_mask_position!=mask_receive_position_q) local_fault_q<=1;
                if (mask_receive_position_q==positions_q-1'b1) masks_received_q<=1;
                else mask_receive_position_q<=mask_receive_position_q+1'b1;
            end
            case ({request_fire,response_fire})
                2'b10: issue_count_q<=issue_count_q+1'b1;
                2'b01: issue_count_q<=issue_count_q-1'b1;
                default: ;
            endcase
            if (response_fire) begin
                issue_read_q<=issue_read_q+1'b1;
                math_position_q<=activation_rsp_position;
                math_first_q<=response_meta[1]; math_last_q<=response_last;
                for (integer lane=0; lane<32; lane++)
                    math_spikes_q[lane*3+:3] <= activation_rsp_lane_valid[lane] ? activation_rsp_spike[lane*3+:3] : 3'd0;
                if (activation_rsp_position!=response_meta[META_W-1:7] ||
                    activation_rsp_group!=GROUP_W'(response_meta[6:2])) local_fault_q<=1;
            end
            case ({response_fire && response_last, result_fire})
                2'b10: result_reservations_q<=result_reservations_q+1'b1;
                2'b01: result_reservations_q<=result_reservations_q-1'b1;
                default: ;
            endcase
            if (result_fire && result_position==positions_q-1'b1) begin busy<=0; done<=1; end
        end
        if (bias_fire)
            for (integer pair=0; pair<12; pair++)
                if (bias_pair_q==pair) stage_bias_q[pair*64+:64]<=stage_bias_data;
    end

`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) if (rst_n && !clear) begin
        if (copy_write && (busy || result_reservations_q!=0))
            $fatal(1,"TF_PRIVATE_LIVE_BANK_OVERWRITE");
        if (decoded_fire && copy_active) $fatal(1,"TF_PRIVATE_STAGE_OVERWRITE");
        if (decoded_fire && stage_records_q>=576) $fatal(1,"TF_PRIVATE_STAGE_OVERFLOW");
        if (copy_active && fetch_count_q>stage_records_q) $fatal(1,"TF_PRIVATE_STAGE_UNDERFLOW");
        if (activate_fire && (busy || result_reservations_q!=0))
            $fatal(1,"TF_PRIVATE_ACTIVATE_BEFORE_DRAIN");
        if (result_fire && result_reservations_q==0)
            $fatal(1,"TF_PRIVATE_RESULT_WITHOUT_CREDIT");
        if (result_reservations_q>12) $fatal(1,"TF_PRIVATE_CREDIT_OVERFLOW");
        if (issue_count_q>16) $fatal(1,"TF_PRIVATE_ISSUE_OVERFLOW");
        if (mask_fire && next_mask_valid_q) $fatal(1,"TF_PRIVATE_MASK_PREFETCH_OVERWRITE");
    end
    assert property (@(posedge clk) disable iff (!rst_n || clear)
        activation_req_valid && !activation_req_ready |=> activation_req_valid &&
        $stable({activation_req_position,activation_req_group}));
    assert property (@(posedge clk) disable iff (!rst_n || clear)
        result_valid && !result_ready |=> result_valid &&
        $stable({result_position,result_acc,result_pe_mask,result_output_base,result_tile_tag}));
`endif
    end endgenerate
endmodule
