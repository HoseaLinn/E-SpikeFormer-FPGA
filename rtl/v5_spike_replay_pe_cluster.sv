`timescale 1ns/1ps

// Shared-spike, output-channel-parallel replay cluster.
// Experimental exact 2D eight-layer extension, updated 2026-09-17.
//
// Dense/linear mode presents one shared MultiSpike lane group to PE_COUNT
// independent output channels.  Depthwise mode instead presents
// DW_TAPS_PER_PE private 3-bit spike codes per PE; they correspond to private
// weight/lane-valid lanes 0 through DW_TAPS_PER_PE-1. The frozen baseline uses
// two taps, adjacent fusion uses four, and geometry-adaptive K7 may use eight;
// none of these modes changes the dense record contract.
// in_pe_mask is a per-PE valid mask; weight, lane-valid, bias,
// first/last and position metadata remain private to every PE.  The cluster
// accepts one issue every clock and has no output backpressure.
//
// The dense shared spike bus is registered once per BROADCAST_GROUP_SIZE PEs.
// KEEP prevents synthesis from merging the identical registers back into one
// high-fanout source.  The depthwise mode and private spike codes are
// registered beside the other private issue fields in the same cycle.  Both
// modes therefore retain the original exact pipeline latency.
//
// The arithmetic is bit-accurate to v5_spike_replay_pe modulo 2**BW_ACC, but
// the reduction tree is only wide enough for the exact worst-case lane sum:
//   signed BW_W weight * unsigned magnitude 0..4 -> BW_W+2 bits
//   LANES-way sum                                 -> +clog2(LANES) bits
// Extending to BW_ACC only at the accumulator saves the LUT/FF cost of
// PE_COUNT copies of a BW_ACC-wide tree.
(* use_dsp = "no" *)
module v5_spike_replay_pe_cluster #(
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer BW_ACC = 48,
    parameter integer INTERNAL_ACC_W = BW_ACC,
    parameter integer POS_W = 16,
    parameter integer BROADCAST_GROUP_SIZE = 4,
    parameter integer DW_TAPS_PER_PE = 2,
    parameter integer ENABLE_DUAL_POSITION = 0,
    parameter integer DUAL_PE_COUNT = PE_COUNT,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    parameter integer ENABLE_F23_EXACT_EXTENSION = 0,
    // The production operator guarantees one shared lane mask per broadcast
    // group in dense/F23 mode; DW masks remain private. Generic users retain
    // arbitrary per-PE masks unless explicitly opting into this contract.
    parameter integer ENABLE_SHARED_LANE_MASK = 0,
    parameter integer DSP_PRODUCT_PE_COUNT = 0,
    parameter integer PHYSICAL_PE_BASE = 0,
    parameter integer ENABLE_R9_DSP_PAIR = 0,
    parameter integer ENABLE_R8_ZERO_HOLD = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic in_valid,
    input  logic [PE_COUNT-1:0] in_issue_ce = {PE_COUNT{1'b1}},
    output logic in_ready,
    input  logic [PE_COUNT-1:0] in_pe_mask,
    input  logic [PE_COUNT-1:0] in_first,
    input  logic [PE_COUNT-1:0] in_last,
    input  logic [PE_COUNT*POS_W-1:0] in_pos,
    input  logic [PE_COUNT*BW_ACC-1:0] in_bias,
    input  logic [PE_COUNT*LANES-1:0] in_lane_valid,
    input  logic [PE_COUNT*LANES*BW_W-1:0] in_weight,
    input  logic [LANES*3-1:0] in_spike,
    input  logic in_depthwise,
    input  tri0  in_dual_position,
    input  tri0  in_tile_pair,
    input  tri0 [LANES*6-1:0] in_prior_factor,
    input  logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0] in_dw_spike,
    input  logic in_winograd_f23,
    input  logic [LANES*6-1:0] in_winograd_spike,
    // R8: registered 'factor is zero' flags, aligned with in_spike/in_winograd_spike.
    input  logic [LANES-1:0] in_lane_zero_spike = '0,
    input  logic [LANES-1:0] in_lane_zero_odd = '0,
    input  logic [LANES-1:0] in_lane_zero_win = '0,
    input  logic [4:0] in_winograd_component,
    input tri0 in_winograd_2d,
    input tri0 [4:0] in_winograd_layer_id,
    input  tri0 in_winograd_split_c16,
    input  tri0 [1:0] in_winograd_extension_kind,
    input  tri0 [8:0] in_output_base,
    input  tri0 [6:0] in_group,

    output logic [PE_COUNT-1:0] out_valid,
    output logic [PE_COUNT*POS_W-1:0] out_pos,
    output logic [PE_COUNT*BW_ACC-1:0] out_acc
);

    localparam integer TREE_LEVELS = (LANES <= 1) ? 1 : $clog2(LANES);
    localparam integer TREE_NODES = 1 << TREE_LEVELS;
    localparam integer TREE_W = BW_W +
        ((ENABLE_WINOGRAD_F23 != 0) ? 5 : 2) + TREE_LEVELS;
    localparam integer WIN_ACC_W = INTERNAL_ACC_W + 1;
    // 2026-09-16: factors -7/-6 and -4..8 fit in the original product width.
    localparam integer PRODUCT_W = BW_W + 4;
    localparam integer SPIKE_W = LANES * 3;
    localparam integer BCAST_GROUPS =
        (PE_COUNT + BROADCAST_GROUP_SIZE - 1) /
        BROADCAST_GROUP_SIZE;

    // Physically distinct, low-fanout copies of the single shared spike bus.
    (* max_fanout = 32 *)
    logic [SPIKE_W-1:0] spike_bcast_q [0:BCAST_GROUPS-1];
    (* max_fanout = 32 *)
    logic [LANES*6-1:0] win_spike_bcast_q [0:BCAST_GROUPS-1];

    logic [PE_COUNT-1:0] issue_valid_q;
    logic issue_depthwise_q [0:PE_COUNT-1];
    logic [DW_TAPS_PER_PE*3-1:0] issue_dw_spike_q [0:PE_COUNT-1];
    logic issue_first_q [0:PE_COUNT-1];
    logic issue_last_q [0:PE_COUNT-1];
    logic [POS_W-1:0] issue_pos_q [0:PE_COUNT-1];
    logic signed [INTERNAL_ACC_W-1:0] issue_bias_q [0:PE_COUNT-1];
    logic [LANES-1:0] issue_lane_valid_q [0:PE_COUNT-1];
    logic [LANES*BW_W-1:0] issue_weight_q [0:PE_COUNT-1];
    logic issue_win_q [0:PE_COUNT-1];
    logic issue_dual_q [0:PE_COUNT-1];
    logic [4:0] issue_component_q [0:PE_COUNT-1];
    logic issue_split_q [0:PE_COUNT-1];
    logic issue_2d_q [0:PE_COUNT-1];
    logic [TREE_LEVELS:0] mode2d_pipe [0:PE_COUNT-1];
    logic [TREE_LEVELS:0] dual_pipe [0:PE_COUNT-1];
    (* max_fanout = 16 *)
    logic signed [3:0] odd_factor_bcast_q [0:BCAST_GROUPS-1][0:LANES-1];
    // The high operand is identical across each six-PE broadcast group.
    // Register the mode select before the DSP A input. No per-DSP LUT mux.
    (* max_fanout=6 *) logic signed [5:0] packed_high_q [0:BCAST_GROUPS-1][0:LANES-1];
    logic signed [12:0] odd_leaf_raw [0:PE_COUNT-1][0:TREE_NODES-1];
    logic odd_leaf_borrow [0:PE_COUNT-1][0:TREE_NODES-1];
    logic [TREE_LEVELS:0] pair_pipe [0:PE_COUNT-1];
    logic issue_pair_q [0:PE_COUNT-1];
    logic signed [TREE_W-1:0] prior_half_q [0:PE_COUNT-1];
    logic signed [TREE_W-1:0] odd_root_q [0:PE_COUNT-1];
    // R9-1a DSP pair cascade nets (only used when ENABLE_R9_DSP_PAIR != 0).
    wire [47:0] r9_pcout [0:PE_COUNT-1][0:LANES-1];
    // Four terms per partial sum. The last group uses a pipelined
    // fabric product at C, keeping the 24-channel interface at II=1.
    wire [47:0] quad_p [0:PE_COUNT-1][0:(LANES/4)-1];
    wire [47:0] lane_c [0:PE_COUNT-1];
    localparam bit QUAD=ENABLE_R9_DSP_PAIR && ENABLE_WINOGRAD_F23;
    localparam integer META_BITS=POS_W+INTERNAL_ACC_W+11;
    logic [META_BITS-1:0] quad_meta[0:PE_COUNT-1][0:2];
    logic [3:0] quad_v[0:PE_COUNT-1];
    always_ff @(posedge clk)for(integer n=0;n<PE_COUNT;n++)begin
        quad_v[n]<=(!rst_n||clear) ? '0 : {quad_v[n][2:0],issue_valid_q[n]};
        quad_meta[n][0]<={issue_pos_q[n],issue_bias_q[n],issue_split_q[n],issue_first_q[n],
            issue_last_q[n],issue_win_q[n],issue_dual_q[n],issue_2d_q[n],issue_component_q[n]};
        quad_meta[n][1]<=quad_meta[n][0];quad_meta[n][2]<=quad_meta[n][1];
    end
    logic [2:0] quad_pair[0:PE_COUNT-1];
    logic [4:0] issue_layer_q;
    logic [1:0] issue_extension_kind_q;
    logic [8:0] issue_output_base_q;
    logic [6:0] issue_group_q;

    logic signed [TREE_W-1:0] legacy_lane_product
        [0:PE_COUNT-1][0:LANES-1];
    // Products, the reduction tree, and both accumulators use LUT/carry logic.
    (* use_dsp = "no" *)
    logic signed [TREE_W-1:0] sum_pipe
        [0:PE_COUNT-1][0:TREE_LEVELS][0:TREE_NODES-1];
    logic [TREE_LEVELS:0] valid_pipe [0:PE_COUNT-1];
    logic [TREE_LEVELS:0] first_pipe [0:PE_COUNT-1];
    logic [TREE_LEVELS:0] last_pipe [0:PE_COUNT-1];
    logic [POS_W-1:0] pos_pipe
        [0:PE_COUNT-1][0:TREE_LEVELS];
    logic signed [INTERNAL_ACC_W-1:0] bias_pipe
        [0:PE_COUNT-1][0:TREE_LEVELS];
    logic [TREE_LEVELS:0] win_pipe [0:PE_COUNT-1];
    logic [4:0] component_pipe [0:PE_COUNT-1][0:TREE_LEVELS];
    logic [TREE_LEVELS:0] split_pipe [0:PE_COUNT-1];
    logic signed [TREE_W-1:0] split_selected_sum_q [0:PE_COUNT-1];
    (* use_dsp = "no" *) logic signed [WIN_ACC_W-1:0] main_acc [0:PE_COUNT-1];
    (* use_dsp = "no" *) logic signed [WIN_ACC_W-1:0] win_acc1 [0:PE_COUNT-1];
    (* use_dsp = "no" *) logic signed [WIN_ACC_W-1:0] main_sum [0:PE_COUNT-1];
    logic signed [TREE_W-1:0] main_term0 [0:PE_COUNT-1];
    (* use_dsp = "no" *) logic signed [WIN_ACC_W-1:0] win_sum1 [0:PE_COUNT-1];
    logic signed [WIN_ACC_W-1:0] win_term1 [0:PE_COUNT-1];
    logic [WIN_ACC_W-1:0] win_term1_xor [0:PE_COUNT-1];
    logic [WIN_ACC_W:0] win_addsub1 [0:PE_COUNT-1];
    logic win_subtract1 [0:PE_COUNT-1];
    logic signed [WIN_ACC_W-1:0] win_acc2 [0:PE_COUNT-1],win_acc3 [0:PE_COUNT-1];
    logic signed [WIN_ACC_W-1:0] win_sum2 [0:PE_COUNT-1],win_sum3 [0:PE_COUNT-1];
    logic signed [WIN_ACC_W-1:0] prior_acc [0:PE_COUNT-1][0:3];
    logic signed [WIN_ACC_W-1:0] prior_sum [0:PE_COUNT-1][0:3];
    logic signed [BW_ACC-1:0] tail_q [0:PE_COUNT-1][0:3];
    logic [2:0] second_pending_q [0:PE_COUNT-1];
    logic signed [BW_ACC-1:0] third_acc_q [0:PE_COUNT-1],fourth_acc_q [0:PE_COUNT-1];
    function automatic logic signed [WIN_ACC_W-1:0] inverse2d_add(
        input logic signed [WIN_ACC_W-1:0] acc,bias,
        input logic signed [TREE_W-1:0] term, selected_half,
        input logic split_c16,
        input logic first,input logic [3:0] component,input integer output_index
    );
        logic include_term,negative_term;
        logic [1:0] r,c;
        logic signed [WIN_ACC_W-1:0] base,t;
        logic [WIN_ACC_W:0] add_carry;
        begin
            r=component[3:2];c=component[1:0];
            include_term=(output_index<2 ? r!=3 : r!=0) &&
                         (split_c16 || ((output_index%2)==0 ? c!=3 : c!=0));
            negative_term=((output_index>=2)&&r[1]) ^ (((output_index%2)!=0)&&c[1]);
            base=first ? (bias<<<2) : acc;
            t=include_term ? WIN_ACC_W'((split_c16 &&
                ((((output_index%2)==0) && c[1]) ||
                 (((output_index%2)!=0) && !c[1]))) ? selected_half : term) : '0;
            add_carry={base,1'b1}+{t^{WIN_ACC_W{negative_term}},negative_term};
            inverse2d_add=$signed(add_carry[WIN_ACC_W:1]);
        end
    endfunction
    logic signed [BW_ACC-1:0] second_acc_q [0:PE_COUNT-1];
    logic [POS_W-1:0] second_pos_q [0:PE_COUNT-1];

    logic signed [BW_ACC-1:0] tree_sum_ext [0:PE_COUNT-1];
    logic [PE_COUNT-1:0] out_valid_q;
    logic [POS_W-1:0] out_pos_q [0:PE_COUNT-1];
    logic signed [BW_ACC-1:0] out_acc_q [0:PE_COUNT-1];

    integer bcast_i;
    integer pe_comb_i;
    integer pe_seq_i;
    integer pe_assert_i;
    integer lane_assert_i;
    integer lane_i;
    integer leaf_i;
    integer level_i;
    integer node_i;
    integer meta_i;

    assign in_ready = 1'b1;
    assign out_valid = out_valid_q;

    generate
        genvar out_pe;
        for (out_pe = 0; out_pe < PE_COUNT; out_pe = out_pe + 1) begin
            assign out_pos[out_pe*POS_W +: POS_W] = out_pos_q[out_pe];
            assign out_acc[out_pe*BW_ACC +: BW_ACC] = out_acc_q[out_pe];
        end
    endgenerate

    // 2026-09-16 exact2D: factors outside {-7,-6,-4..8} are
    // two ordered provider issues. Reuse the accepted E3 carry datapath.
    // Explicit signed-digit products: two constant-shift terms and one carry
    // chain, with no general multiplier or post-register sign correction.
    // In particular 3w=4w-w, 6w=8w-2w, 7w=8w-w, and -3w=w-4w.
    // Appending the low bits implements the add/sub carry-in in the same
    // adder: ((2*a+1) + (2*(b XOR subtract)+subtract)) >> 1.
    function automatic logic signed [PRODUCT_W-1:0] f23_shiftadd_product(
        input logic signed [BW_W-1:0] weight_value,
        input logic signed [5:0] factor
    );
        logic signed [PRODUCT_W-1:0] w, term_a, term_b;
        logic subtract;
        logic [PRODUCT_W-1:0] term_b_xor;
        logic [PRODUCT_W:0] sum_with_carry;
        begin
            w = {{(PRODUCT_W-BW_W){weight_value[BW_W-1]}}, weight_value};
            term_a = '0;
            term_b = '0;
            subtract = 1'b0;
            case (factor)
                -5'sd4: begin term_b = w <<< 2; subtract = 1'b1; end
                -5'sd3: begin term_a = w; term_b = w <<< 2; subtract = 1'b1; end
                -5'sd2: begin term_b = w <<< 1; subtract = 1'b1; end
                -5'sd1: begin term_b = w; subtract = 1'b1; end
                 5'sd0: begin end
                 5'sd1: term_a = w;
                 5'sd2: term_a = w <<< 1;
                 5'sd3: begin term_a = w <<< 2; term_b = w; subtract = 1'b1; end
                 5'sd4: term_a = w <<< 2;
                 5'sd5: begin term_a = w <<< 2; term_b = w; end
                 5'sd6: begin term_a = w <<< 3; term_b = w <<< 1; subtract = 1'b1; end
                 5'sd7: begin term_a = w <<< 3; term_b = w; subtract = 1'b1; end
                 5'sd8: term_a = w <<< 3;
                default: begin end
            endcase
            term_b_xor = term_b ^ {PRODUCT_W{subtract}};
            sum_with_carry = {term_a, 1'b1} + {term_b_xor, subtract};
            f23_shiftadd_product = $signed(sum_with_carry[PRODUCT_W:1]);
        end
    endfunction

    // 2026-09-17: two signed wiring shifts for -8..16 except 11/13.
    // Those two factors use exact provider replay; no approximate products.
    function automatic logic [5:0] decode_factor(input logic signed [5:0] f);
        begin
            decode_factor=6'b0;
            case(f)
                -6'sd4:decode_factor=6'b111001;
                -6'sd3:decode_factor=6'b111101;
                -6'sd2:decode_factor=6'b111000;
                -6'sd1:decode_factor=6'b111100;
                6'sd0:decode_factor=6'b000000;
                6'sd1:decode_factor=6'b001100;
                6'sd2:decode_factor=6'b000001;
                6'sd3:decode_factor=6'b001101;
                6'sd4:decode_factor=6'b000110;
                6'sd5:decode_factor=6'b101101;
                6'sd6:decode_factor=6'b100100;
                6'sd7:decode_factor=6'b001110;
                6'sd8:decode_factor=6'b100101;
                default:;
            endcase
        end
    endfunction
    function automatic logic [5:0] decode_factor_2d(input logic signed [5:0] f);
        begin
            decode_factor_2d=6'b0;
            case(f)
                -6'sd8:decode_factor_2d=6'b111010;
                -6'sd7:decode_factor_2d=6'b111110;
                -6'sd6:decode_factor_2d=6'b110010;
                -6'sd5:decode_factor_2d=6'b011101;
                -6'sd4:decode_factor_2d=6'b111001;
                -6'sd3:decode_factor_2d=6'b111101;
                -6'sd2:decode_factor_2d=6'b111000;
                -6'sd1:decode_factor_2d=6'b111100;
                6'sd0:decode_factor_2d=6'b000000;
                6'sd1:decode_factor_2d=6'b001100;
                6'sd2:decode_factor_2d=6'b000001;
                6'sd3:decode_factor_2d=6'b001101;
                6'sd4:decode_factor_2d=6'b000110;
                6'sd5:decode_factor_2d=6'b101101;
                6'sd6:decode_factor_2d=6'b100100;
                6'sd7:decode_factor_2d=6'b001110;
                6'sd8:decode_factor_2d=6'b100101;
                6'sd9:decode_factor_2d=6'b101110;
                6'sd10:decode_factor_2d=6'b100010;
                6'sd12:decode_factor_2d=6'b100110;
                6'sd14:decode_factor_2d=6'b000011;
                6'sd15:decode_factor_2d=6'b001111;
                6'sd16:decode_factor_2d=6'b101011;
                default:;
            endcase
        end
    endfunction

    function automatic logic signed [PRODUCT_W+1:0] decoded_product_raw(
        input logic signed [BW_W+1:0] weight_value,
        input logic [5:0] code
    );
        logic [5:0] control;
        logic signed [PRODUCT_W+1:0] w,a,b;
        logic [PRODUCT_W+1:0] ax,bx;
        begin
            control=code^6'b101000;
            w=(PRODUCT_W+2)'(weight_value);
            case(control[1:0])
                2'd0:a=w<<<1;
                2'd1:a=w<<<2;
                2'd2:a=w<<<3;
                2'd3:a=w<<<4;
            endcase
            case(control[3:2])
                2'd0:b='0;
                2'd1:b=w;
                2'd2:b=w<<<1;
                2'd3:b=w<<<2;
            endcase
            ax=a^{(PRODUCT_W+2){control[4]}};
            bx=b^{(PRODUCT_W+2){control[5]}};
            decoded_product_raw=$signed(ax+bx);
        end
    endfunction

    // Scalar checker/helper. The hardware leaves use the raw value;
    // their shared complement-count correction is added at tree retirement.
    function automatic logic signed [PRODUCT_W+1:0] decoded_product(
        input logic signed [BW_W+1:0] weight_value,input logic [5:0] code
    );
        logic [5:0] c;
        begin
            c=code^6'b101000;
            decoded_product=decoded_product_raw(weight_value,code)+
                (PRODUCT_W+2)'(c[4])+(PRODUCT_W+2)'(c[5]);
        end
    endfunction

    // 261018: the diagnosed 250 MHz route left one registered group copy of
    // the shared F23 factor decode 1.5 ns from the lane DSP pre-adder term.
    // A registered group copy serves six PEs, so allow the tool to split it
    // per clock region (the physical flow forces the same on the same nets).
    (* keep = "true", max_fanout = 8 *)
    logic [LANES*6-1:0] factor_control_q [0:BCAST_GROUPS-1];
    logic [DW_TAPS_PER_PE*6-1:0] dw_factor_control_q [0:PE_COUNT-1];
    wire [LANES*6-1:0] factor_control_d [0:BCAST_GROUPS-1];
    wire [DW_TAPS_PER_PE*6-1:0] dw_factor_control_d [0:PE_COUNT-1];
    // The packed DSP accepts the actual signed factor. Keep the sparse
    // transform domain including holes at +11/+13 and zero out-of-range
    // codes just as the original decode/encode pair did.
    function automatic logic signed [6:0] direct_factor(input logic signed [5:0] x, input logic two_d);
        logic legal_1d, legal_2d;
        begin
            legal_1d = x >= -6'sd4 && x <= 6'sd8;
            legal_2d = x >= -6'sd8 && x <= 6'sd16;
            direct_factor = (two_d ? legal_2d : legal_1d) ? {x[5],x} : 7'd0;
        end
    endfunction
    function automatic logic signed [6:0] native_factor(input logic [5:0] code);
        // Exact six-input truth table; keep decode arithmetic off DSP inputs.
        case (code)
            6'd0: native_factor = 7'sd0;
            6'd1: native_factor = 7'sd2;
            6'd2: native_factor = 7'sd6;
            6'd3: native_factor = 7'sd14;
            6'd4: native_factor = -7'sd2;
            6'd5: native_factor = 7'sd0;
            6'd6: native_factor = 7'sd4;
            6'd7: native_factor = 7'sd12;
            6'd8: native_factor = 7'sd2;
            6'd9: native_factor = 7'sd4;
            6'd10: native_factor = 7'sd8;
            6'd11: native_factor = 7'sd16;
            6'd12: native_factor = 7'sd1;
            6'd13: native_factor = 7'sd3;
            6'd14: native_factor = 7'sd7;
            6'd15: native_factor = 7'sd15;
            6'd16: native_factor = -7'sd4;
            6'd17: native_factor = -7'sd6;
            6'd18: native_factor = -7'sd10;
            6'd19: native_factor = -7'sd18;
            6'd20: native_factor = -7'sd6;
            6'd21: native_factor = -7'sd8;
            6'd22: native_factor = -7'sd12;
            6'd23: native_factor = -7'sd20;
            6'd24: native_factor = -7'sd2;
            6'd25: native_factor = -7'sd4;
            6'd26: native_factor = -7'sd8;
            6'd27: native_factor = -7'sd16;
            6'd28: native_factor = -7'sd3;
            6'd29: native_factor = -7'sd5;
            6'd30: native_factor = -7'sd9;
            6'd31: native_factor = -7'sd17;
            6'd32: native_factor = 7'sd4;
            6'd33: native_factor = 7'sd6;
            6'd34: native_factor = 7'sd10;
            6'd35: native_factor = 7'sd18;
            6'd36: native_factor = 7'sd6;
            6'd37: native_factor = 7'sd8;
            6'd38: native_factor = 7'sd12;
            6'd39: native_factor = 7'sd20;
            6'd40: native_factor = 7'sd2;
            6'd41: native_factor = 7'sd4;
            6'd42: native_factor = 7'sd8;
            6'd43: native_factor = 7'sd16;
            6'd44: native_factor = 7'sd3;
            6'd45: native_factor = 7'sd5;
            6'd46: native_factor = 7'sd9;
            6'd47: native_factor = 7'sd17;
            6'd48: native_factor = 7'sd0;
            6'd49: native_factor = -7'sd2;
            6'd50: native_factor = -7'sd6;
            6'd51: native_factor = -7'sd14;
            6'd52: native_factor = 7'sd2;
            6'd53: native_factor = 7'sd0;
            6'd54: native_factor = -7'sd4;
            6'd55: native_factor = -7'sd12;
            6'd56: native_factor = -7'sd2;
            6'd57: native_factor = -7'sd4;
            6'd58: native_factor = -7'sd8;
            6'd59: native_factor = -7'sd16;
            6'd60: native_factor = -7'sd1;
            6'd61: native_factor = -7'sd3;
            6'd62: native_factor = -7'sd7;
            6'd63: native_factor = -7'sd15;
            default: native_factor = 'x;
        endcase
    endfunction
    function automatic logic signed [2:0] native_correction(input logic [5:0] code);
        // Exact six-input truth table; keep decode arithmetic off DSP inputs.
        case (code)
            6'd0: native_correction = -3'sd1;
            6'd1: native_correction = -3'sd1;
            6'd2: native_correction = -3'sd1;
            6'd3: native_correction = -3'sd1;
            6'd4: native_correction = -3'sd1;
            6'd5: native_correction = -3'sd1;
            6'd6: native_correction = -3'sd1;
            6'd7: native_correction = -3'sd1;
            6'd8: native_correction = -3'sd1;
            6'd9: native_correction = -3'sd1;
            6'd10: native_correction = -3'sd1;
            6'd11: native_correction = -3'sd1;
            6'd12: native_correction = -3'sd1;
            6'd13: native_correction = -3'sd1;
            6'd14: native_correction = -3'sd1;
            6'd15: native_correction = -3'sd1;
            6'd16: native_correction = -3'sd2;
            6'd17: native_correction = -3'sd2;
            6'd18: native_correction = -3'sd2;
            6'd19: native_correction = -3'sd2;
            6'd20: native_correction = -3'sd2;
            6'd21: native_correction = -3'sd2;
            6'd22: native_correction = -3'sd2;
            6'd23: native_correction = -3'sd2;
            6'd24: native_correction = -3'sd2;
            6'd25: native_correction = -3'sd2;
            6'd26: native_correction = -3'sd2;
            6'd27: native_correction = -3'sd2;
            6'd28: native_correction = -3'sd2;
            6'd29: native_correction = -3'sd2;
            6'd30: native_correction = -3'sd2;
            6'd31: native_correction = -3'sd2;
            6'd32: native_correction = 3'sd0;
            6'd33: native_correction = 3'sd0;
            6'd34: native_correction = 3'sd0;
            6'd35: native_correction = 3'sd0;
            6'd36: native_correction = 3'sd0;
            6'd37: native_correction = 3'sd0;
            6'd38: native_correction = 3'sd0;
            6'd39: native_correction = 3'sd0;
            6'd40: native_correction = 3'sd0;
            6'd41: native_correction = 3'sd0;
            6'd42: native_correction = 3'sd0;
            6'd43: native_correction = 3'sd0;
            6'd44: native_correction = 3'sd0;
            6'd45: native_correction = 3'sd0;
            6'd46: native_correction = 3'sd0;
            6'd47: native_correction = 3'sd0;
            6'd48: native_correction = -3'sd1;
            6'd49: native_correction = -3'sd1;
            6'd50: native_correction = -3'sd1;
            6'd51: native_correction = -3'sd1;
            6'd52: native_correction = -3'sd1;
            6'd53: native_correction = -3'sd1;
            6'd54: native_correction = -3'sd1;
            6'd55: native_correction = -3'sd1;
            6'd56: native_correction = -3'sd1;
            6'd57: native_correction = -3'sd1;
            6'd58: native_correction = -3'sd1;
            6'd59: native_correction = -3'sd1;
            6'd60: native_correction = -3'sd1;
            6'd61: native_correction = -3'sd1;
            6'd62: native_correction = -3'sd1;
            6'd63: native_correction = -3'sd1;
            default: native_correction = 'x;
        endcase
    endfunction
    generate
        if (ENABLE_WINOGRAD_F23 != 0) begin : g_private_decode
            for (genvar p=0; p<PE_COUNT; p=p+1) begin : g_pe
                for (genvar l=0; l<DW_TAPS_PER_PE; l=l+1) begin : g_factor
                    wire [2:0] code = in_dw_spike[(p*DW_TAPS_PER_PE+l)*3+:3];
                    wire active_dw = in_depthwise && !in_winograd_f23 && !((ENABLE_DUAL_POSITION != 0) && in_dual_position);
                    // Invalid/zero DW counts and inactive modes encode w-w=0.
                    assign dw_factor_control_d[p][l*6+:6] =
                            (active_dw && code<=4 && ((ENABLE_SHARED_LANE_MASK==0) || in_lane_valid[p*LANES+l])) ?
                            decode_factor($signed({3'b0,code})) : 6'b0;
                    always_ff @(posedge clk)
                        dw_factor_control_q[p][l*6+:6] <= dw_factor_control_d[p][l*6+:6];
                end
            end
        end
    endgenerate
    generate
        if (ENABLE_WINOGRAD_F23 != 0) begin : g_shared_decode
            for (genvar b=0; b<BCAST_GROUPS; b=b+1) begin : g_bcast
                for (genvar l=0; l<LANES; l=l+1) begin : g_factor
                    wire [2:0] code = in_spike[l*3+:3];
                    wire signed [5:0] factor = in_winograd_f23 ?
                        $signed(in_winograd_spike[l*6+:6]) :
                        ((code <= 4) ? $signed({3'b0,code}) : 6'sd0);
                    assign factor_control_d[b][l*6+:6] =
                            ((!in_depthwise || in_winograd_f23) && ((ENABLE_SHARED_LANE_MASK==0) || in_dual_position || in_lane_valid[(b*BROADCAST_GROUP_SIZE)*LANES+l])) ?
                                ((in_winograd_f23 && in_winograd_2d) ?
                                 decode_factor_2d(factor) : decode_factor(factor)) : 6'b0;
                    always_ff @(posedge clk)
                        factor_control_q[b][l*6+:6] <= factor_control_d[b][l*6+:6];
                    if (ENABLE_DUAL_POSITION != 0) begin : g_odd_bcast
                        wire       odd_lane_en_c = (ENABLE_SHARED_LANE_MASK == 0) || in_dual_position || in_lane_valid[(b*BROADCAST_GROUP_SIZE)*LANES+l];
                        wire [2:0] odd_raw_c     = in_winograd_spike[l*3+:3];
                        wire [2:0] odd_s_c       = (odd_lane_en_c && (odd_raw_c <= 3'd4)) ? odd_raw_c : 3'd0;
                        wire signed [5:0] packed_prev = $signed(in_prior_factor[l*6+:6]);
                        wire signed [5:0] signed_adjust = packed_prev -
                            $signed({5'b0,in_winograd_spike[l*6+5]});
                        always_ff @(posedge clk) begin
                            if (|in_issue_ce)
                                packed_high_q[b][l] <= in_tile_pair ?
                                    (odd_lane_en_c ? signed_adjust : 6'sd0) :
                                    (in_dual_position ? $signed({3'b0,odd_s_c}) : 6'sd0);
                        end
                        always_ff @(posedge clk) begin
                            if (in_dual_position && (|in_issue_ce))
                                odd_factor_bcast_q[b][l] <= {1'b0, odd_s_c};
                            else if (!in_dual_position)
                                odd_factor_bcast_q[b][l] <= 4'sd0;
                        end
                    end else begin : g_no_odd_bcast
                        assign odd_factor_bcast_q[b][l] = 4'sd0;
                    end
                end
            end
        end
    endgenerate

    // 2026-09-17: complement corrections depend on shared factors, not
    // weights. Reduce them once per broadcast group beside the data tree.
    // Dense masks zero weights before the raw product, so corrections still
    // cancel the raw zero-weight offset. DW codes0..4/default each have one
    // complemented term, exactly matching the inactive shared zero code.
    localparam integer CORR_W=$clog2(2*LANES+1);
    logic [CORR_W-1:0] correction_pipe [0:BCAST_GROUPS-1][0:TREE_LEVELS-1][0:TREE_NODES-1];
    generate
        if(ENABLE_WINOGRAD_F23!=0) begin:g_shared_correction
            for(genvar b=0;b<BCAST_GROUPS;b=b+1) begin:g_b
                for(genvar l=0;l<TREE_NODES;l=l+1) begin:g_l
                    if(l<LANES) begin
                        wire [5:0] c=factor_control_q[b][l*6+:6]^6'b101000;
                        always_ff @(posedge clk)
                            correction_pipe[b][0][l]<=CORR_W'(c[4])+CORR_W'(c[5]);
                    end else always_comb correction_pipe[b][0][l]='0;
                end
                for(genvar k=1;k<TREE_LEVELS;k=k+1) begin:g_k
                    for(genvar n=0;n<(TREE_NODES>>k);n=n+1) begin:g_n
                        always_ff @(posedge clk)
                            correction_pipe[b][k][n]<=correction_pipe[b][k-1][n*2]+correction_pipe[b][k-1][n*2+1];
                    end
                end
            end
        end
    endgenerate

    // Static, conservative interval proof per tree node. Ordinary products
    // need BW_W+3 bits (or BW_W+2 without F23), not the root width.
    // Only certified high-coefficient sites add a possible +/-8*1024 term.
    // The original wide array remains the metadata-visible interface, with
    // signed extension of each explicitly bounded arithmetic node.
    function automatic integer tree_node_width(
        input integer pe, level, node
    );
        integer lo, hi, lane, physical_pe, bound, negative_bound, positive_bound;
        begin
            lo = node * (1 << level);
            hi = lo + (1 << level);
            physical_pe = PHYSICAL_PE_BASE + pe;
            bound = 1 << (BW_W - 1 + ((ENABLE_WINOGRAD_F23 != 0) ? 4 : 2));
            negative_bound = 0;
            positive_bound = 0;
            for (lane=lo; lane<hi; lane=lane+1) begin
                if (lane < LANES) begin
                    negative_bound = negative_bound + bound;
                    positive_bound = positive_bound + bound - 1;
                    if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                        (ENABLE_WINOGRAD_F23 != 0) &&
                        (
                         ((physical_pe == 0) && (lane == 24)) ||
                         ((physical_pe == 1) && (lane == 9)) ||
                         ((physical_pe == 1) && (lane == 17)) ||
                         ((physical_pe == 1) && (lane == 25)) ||
                         ((physical_pe == 1) && (lane == 26)) ||
                         ((physical_pe == 3) && (lane == 27)) ||
                         ((physical_pe == 4) && (lane == 14)) ||
                         ((physical_pe == 5) && (lane == 0)) ||
                         ((physical_pe == 5) && (lane == 2)) ||
                         ((physical_pe == 6) && (lane == 30)) ||
                         ((physical_pe == 7) && (lane == 14)) ||
                         ((physical_pe == 8) && (lane == 2)) ||
                         ((physical_pe == 8) && (lane == 16)) ||
                         ((physical_pe == 8) && (lane == 19)) ||
                         ((physical_pe == 8) && (lane == 20)) ||
                         ((physical_pe == 8) && (lane == 22)) ||
                         ((physical_pe == 8) && (lane == 27)) ||
                         ((physical_pe == 9) && (lane == 0)) ||
                         ((physical_pe == 10) && (lane == 5)) ||
                         ((physical_pe == 10) && (lane == 9)) ||
                         ((physical_pe == 10) && (lane == 10)) ||
                         ((physical_pe == 10) && (lane == 11)) ||
                         ((physical_pe == 10) && (lane == 19)) ||
                         ((physical_pe == 10) && (lane == 21)) ||
                         ((physical_pe == 10) && (lane == 25)) ||
                         ((physical_pe == 11) && (lane == 2)) ||
                         ((physical_pe == 11) && (lane == 6)) ||
                         ((physical_pe == 11) && (lane == 7)) ||
                         ((physical_pe == 11) && (lane == 9)) ||
                         ((physical_pe == 11) && (lane == 12)) ||
                         ((physical_pe == 11) && (lane == 13)) ||
                         ((physical_pe == 11) && (lane == 16)) ||
                         ((physical_pe == 11) && (lane == 18)) ||
                         ((physical_pe == 11) && (lane == 21)) ||
                         ((physical_pe == 11) && (lane == 23)) ||
                         ((physical_pe == 11) && (lane == 24)) ||
                         ((physical_pe == 11) && (lane == 25)) ||
                         ((physical_pe == 11) && (lane == 26)) ||
                         ((physical_pe == 11) && (lane == 27)) ||
                         ((physical_pe == 11) && (lane == 29)) ||
                         ((physical_pe == 11) && (lane == 31)) ||
                         ((physical_pe == 12) && (lane == 0)) ||
                         ((physical_pe == 12) && (lane == 6)) ||
                         ((physical_pe == 12) && (lane == 16)) ||
                         ((physical_pe == 12) && (lane == 29)) ||
                         ((physical_pe == 13) && (lane == 0)) ||
                         ((physical_pe == 13) && (lane == 6)) ||
                         ((physical_pe == 13) && (lane == 16)) ||
                         ((physical_pe == 13) && (lane == 17)) ||
                         ((physical_pe == 13) && (lane == 22)) ||
                         ((physical_pe == 14) && (lane == 19)) ||
                         ((physical_pe == 15) && (lane == 6)) ||
                         ((physical_pe == 15) && (lane == 22)) ||
                         ((physical_pe == 16) && (lane == 7)) ||
                         ((physical_pe == 16) && (lane == 23)) ||
                         ((physical_pe == 16) && (lane == 29)) ||
                         ((physical_pe == 17) && (lane == 10)) ||
                         ((physical_pe == 17) && (lane == 18)) ||
                         ((physical_pe == 17) && (lane == 19)) ||
                         ((physical_pe == 17) && (lane == 21)) ||
                         ((physical_pe == 17) && (lane == 26)) ||
                         ((physical_pe == 19) && (lane == 9)) ||
                         ((physical_pe == 20) && (lane == 2)) ||
                         ((physical_pe == 20) && (lane == 4)) ||
                         ((physical_pe == 20) && (lane == 10)) ||
                         ((physical_pe == 20) && (lane == 21)) ||
                         ((physical_pe == 20) && (lane == 23)) ||
                         ((physical_pe == 20) && (lane == 25)) ||
                         ((physical_pe == 20) && (lane == 26)) ||
                         ((physical_pe == 22) && (lane == 7)) ||
                         ((physical_pe == 22) && (lane == 23)))) begin
                        negative_bound = negative_bound + 16384;
                        positive_bound = positive_bound + 16384;
                    end
                end
            end
            tree_node_width = 1 + (($clog2(negative_bound) > $clog2(positive_bound+1)) ?
                $clog2(negative_bound) : $clog2(positive_bound+1));
            if (tree_node_width < 2) tree_node_width = 2;
            // Preserve the generic legacy modulo contract outside the
            // production geometry, should an unusually small BW_W be used.
            if (tree_node_width > TREE_W) tree_node_width = TREE_W;
        end
    endfunction

    generate
        for (genvar p = 0; p < PE_COUNT; p = p + 1) begin : g_f23_shiftadd
            for (genvar l = 0; l < TREE_NODES; l = l + 1) begin : g_lane
                if (l >= LANES) begin : g_padding
                    assign sum_pipe[p][0][l] = '0;
                    assign odd_leaf_raw[p][l] = '0;
                    assign odd_leaf_borrow[p][l] = 1'b0;
                end else if (ENABLE_WINOGRAD_F23 == 0) begin : g_legacy
                    if (p < DSP_PRODUCT_PE_COUNT) begin : g_legacy_dsp_leaf
                        localparam integer LEG_LEAF_W = tree_node_width(p, 0, l);
                        wire [2:0] leg_dw_code;
                        if (l < DW_TAPS_PER_PE) begin : g_ldw
                            assign leg_dw_code = in_dw_spike[(p*DW_TAPS_PER_PE+l)*3+:3];
                        end else begin : g_nldw
                            assign leg_dw_code = 3'd0;
                        end
                        wire [2:0] leg_code = in_depthwise ? leg_dw_code : in_spike[l*3+:3];
                        wire signed [6:0] leg_factor_next =
                            (in_lane_valid[p*LANES+l] && (leg_code <= 3'd4)) ?
                            $signed({4'd0, leg_code}) : 7'sd0;
                        wire [2:0] leg_odd_raw = in_winograd_spike[l*3+:3];
                        wire dual_mode_leg_c = (ENABLE_DUAL_POSITION != 0) && (p < DUAL_PE_COUNT) && in_dual_position;
                        wire signed [3:0] leg_odd_next =
                            (dual_mode_leg_c && (leg_odd_raw <= 3'd4)) ?
                            $signed({1'b0, leg_odd_raw}) : 4'sd0;
                        (* max_fanout = 4 *) logic signed [6:0] leg_factor_q;
                        logic signed [3:0] leg_odd_q;
                        logic signed [BW_W-1:0] leg_weight_q;
                        always_ff @(posedge clk) begin
                            if (in_issue_ce[p] && in_pe_mask[p]) begin
                                leg_factor_q <= leg_factor_next;
                                leg_odd_q <= leg_odd_next;
                                leg_weight_q <= (dual_mode_leg_c || in_lane_valid[p*LANES+l]) ?
                                    in_weight[(p*LANES+l)*BW_W+:BW_W] : BW_W'(0);
                            end
                        end
                        wire signed [LEG_LEAF_W-1:0] leg_prod_q;
                        v8_zcu102_registered_predecoded_product_dsp #(
                            .IN_W(BW_W), .OUT_W(LEG_LEAF_W),
                            .ENABLE_DUAL_ODD((ENABLE_DUAL_POSITION != 0) && (p < DUAL_PE_COUNT))
                        ) u_product (
                            .clk(clk), .ce(issue_valid_q[p]),
                            .weight(leg_weight_q), .factor(leg_factor_q),
                            .odd_factor(leg_odd_q),
                            .correction(3'sd0), .value(leg_prod_q),
                            .odd_raw(odd_leaf_raw[p][l]), .odd_borrow(odd_leaf_borrow[p][l])
                        );
                        assign sum_pipe[p][0][l] = TREE_W'(leg_prod_q);
                    end else begin : g_legacy_shiftadd
                        logic signed [12:0] legacy_odd_q;
                        wire signed [BW_W-1:0] w_leg = issue_weight_q[p][l*BW_W+:BW_W];
                        wire [2:0] odd_leg = win_spike_bcast_q[p/BROADCAST_GROUP_SIZE][l*3+:3];
                        wire [2:0] odd_leg_s = (odd_leg <= 3'd4) ? odd_leg : 3'd0;
                        always_ff @(posedge clk) begin
                            if (issue_valid_q[p]) begin
                                sum_pipe[p][0][l] <= legacy_lane_product[p][l];
                                if ((ENABLE_DUAL_POSITION != 0) && issue_dual_q[p])
                                    legacy_odd_q <= 13'($signed(w_leg) * $signed({1'b0, odd_leg_s}));
                            end
                        end
                        assign odd_leaf_raw[p][l] = (ENABLE_DUAL_POSITION != 0) ? legacy_odd_q : '0;
                        assign odd_leaf_borrow[p][l] = 1'b0;
                    end
                end else begin : g_product
                    wire signed [BW_W-1:0] w = issue_weight_q[p][l*BW_W+:BW_W];
                    wire signed [5:0] x = win_spike_bcast_q[p/BROADCAST_GROUP_SIZE][l*6+:6];
                    wire [2:0] dense_code = spike_bcast_q[p/BROADCAST_GROUP_SIZE][l*3+:3];
                    wire [2:0] dw_code;
                    if (l < DW_TAPS_PER_PE) begin : g_dw
                        assign dw_code = issue_dw_spike_q[p][l*3+:3];
                    end else begin : g_no_dw
                        assign dw_code = 3'd0;
                    end
                    wire [5:0] private_control;
                    if (l < DW_TAPS_PER_PE) begin : g_private_control
                        assign private_control=dw_factor_control_q[p][l*6+:6];
                    end else begin : g_no_private_control
                        assign private_control=6'b0;
                    end
                    wire [5:0] control=private_control |
                        factor_control_q[p/BROADCAST_GROUP_SIZE][l*6+:6];
                    (* use_dsp = "no" *) wire signed [PRODUCT_W-1:0] product =
                        decoded_product(w, control);
                    // 2026-09-15: exact U=low10(U)+k*1024; only ten
                    // certified coordinates elaborate correction adders.
                    wire signed [1:0] legacy_high_correction;
                    if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                             (PHYSICAL_PE_BASE+p == 11) && (l == 9)) begin : g_fix_11_9
                        logic signed [1:0] correction;
                        always_comb begin
                            correction = '0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23)) case ({in_winograd_extension_kind,in_output_base,in_group})
                                18'h30012: correction = 2'sd1;
                                default: ;
                            endcase
                        end
                        assign legacy_high_correction = correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                             (PHYSICAL_PE_BASE+p == 11) && (l == 12)) begin : g_fix_11_12
                        logic signed [1:0] correction;
                        always_comb begin
                            correction = '0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23)) case ({in_winograd_extension_kind,in_output_base,in_group})
                                18'h30017: correction = 2'sd1;
                                default: ;
                            endcase
                        end
                        assign legacy_high_correction = correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                             (PHYSICAL_PE_BASE+p == 11) && (l == 13)) begin : g_fix_11_13
                        logic signed [1:0] correction;
                        always_comb begin
                            correction = '0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23)) case ({in_winograd_extension_kind,in_output_base,in_group})
                                18'h3000b: correction = 2'sd1;
                                default: ;
                            endcase
                        end
                        assign legacy_high_correction = correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                             (PHYSICAL_PE_BASE+p == 11) && (l == 16)) begin : g_fix_11_16
                        logic signed [1:0] correction;
                        always_comb begin
                            correction = '0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23)) case ({in_winograd_extension_kind,in_output_base,in_group})
                                18'h3000b: correction = 2'sd1;
                                default: ;
                            endcase
                        end
                        assign legacy_high_correction = correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                             (PHYSICAL_PE_BASE+p == 11) && (l == 23)) begin : g_fix_11_23
                        logic signed [1:0] correction;
                        always_comb begin
                            correction = '0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23)) case ({in_winograd_extension_kind,in_output_base,in_group})
                                18'h3000a: correction = 2'sd1;
                                default: ;
                            endcase
                        end
                        assign legacy_high_correction = correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                             (PHYSICAL_PE_BASE+p == 11) && (l == 31)) begin : g_fix_11_31
                        logic signed [1:0] correction;
                        always_comb begin
                            correction = '0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23)) case ({in_winograd_extension_kind,in_output_base,in_group})
                                18'h3000f: correction = 2'sd1;
                                default: ;
                            endcase
                        end
                        assign legacy_high_correction = correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                             (PHYSICAL_PE_BASE+p == 12) && (l == 16)) begin : g_fix_12_16
                        logic signed [1:0] correction;
                        always_comb begin
                            correction = '0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23)) case ({in_winograd_extension_kind,in_output_base,in_group})
                                18'h20c00: correction = -2'sd1;
                                18'h20c04: correction = 2'sd1;
                                default: ;
                            endcase
                        end
                        assign legacy_high_correction = correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                             (PHYSICAL_PE_BASE+p == 17) && (l == 26)) begin : g_fix_17_26
                        logic signed [1:0] correction;
                        always_comb begin
                            correction = '0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23)) case ({in_winograd_extension_kind,in_output_base,in_group})
                                18'h20005: correction = 2'sd1;
                                default: ;
                            endcase
                        end
                        assign legacy_high_correction = correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                             (PHYSICAL_PE_BASE+p == 19) && (l == 9)) begin : g_fix_19_9
                        logic signed [1:0] correction;
                        always_comb begin
                            correction = '0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23)) case ({in_winograd_extension_kind,in_output_base,in_group})
                                18'h12406: correction = 2'sd1;
                                default: ;
                            endcase
                        end
                        assign legacy_high_correction = correction;
                    end
                    else begin : g_no_fix
                        assign legacy_high_correction = '0;
                    end
                    wire signed [1:0] w2d_high_correction;
                    if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 0) && (l == 24)) begin : g_w2d_0_24
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0a3c0b: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 1) && (l == 9)) begin : g_w2d_1_9
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h043c09: correction = -2'sd1;
                                21'h043c0d: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 1) && (l == 17)) begin : g_w2d_1_17
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140c02: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 1) && (l == 25)) begin : g_w2d_1_25
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140c02: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 1) && (l == 26)) begin : g_w2d_1_26
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h04240e: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 3) && (l == 27)) begin : g_w2d_3_27
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h15001b: correction = 2'sd1;
                                21'h15001f: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 4) && (l == 14)) begin : g_w2d_4_14
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0a0c0e: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 5) && (l == 0)) begin : g_w2d_5_0
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0f540a: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 5) && (l == 2)) begin : g_w2d_5_2
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140002: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 6) && (l == 30)) begin : g_w2d_6_30
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h040c05: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 7) && (l == 14)) begin : g_w2d_7_14
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0f1808: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 8) && (l == 2)) begin : g_w2d_8_2
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h141800: correction = -2'sd1;
                                21'h141804: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 8) && (l == 16)) begin : g_w2d_8_16
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0f480a: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 8) && (l == 19)) begin : g_w2d_8_19
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0f480a: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 8) && (l == 20)) begin : g_w2d_8_20
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0f480c: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 8) && (l == 22)) begin : g_w2d_8_22
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0f480b: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 8) && (l == 27)) begin : g_w2d_8_27
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0f480a: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 9) && (l == 0)) begin : g_w2d_9_0
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h043005: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 10) && (l == 5)) begin : g_w2d_10_5
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h141803: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 10) && (l == 9)) begin : g_w2d_10_9
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h141803: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 10) && (l == 10)) begin : g_w2d_10_10
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h141806: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 10) && (l == 11)) begin : g_w2d_10_11
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h050015: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 10) && (l == 19)) begin : g_w2d_10_19
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140000: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 10) && (l == 21)) begin : g_w2d_10_21
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h141801: correction = -2'sd1;
                                21'h141803: correction = -2'sd1;
                                21'h141804: correction = -2'sd1;
                                21'h141806: correction = -2'sd1;
                                21'h141807: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 10) && (l == 25)) begin : g_w2d_10_25
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h141801: correction = 2'sd1;
                                21'h141803: correction = 2'sd1;
                                21'h141804: correction = 2'sd1;
                                21'h141807: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 2)) begin : g_w2d_11_2
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h15000f: correction = -2'sd1;
                                21'h15001f: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 6)) begin : g_w2d_11_6
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h15000b: correction = -2'sd1;
                                21'h15000f: correction = -2'sd1;
                                21'h15001b: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 7)) begin : g_w2d_11_7
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h15000e: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 9)) begin : g_w2d_11_9
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h15000a: correction = 2'sd1;
                                21'h15000e: correction = 2'sd1;
                                21'h15001a: correction = 2'sd1;
                                21'h15001e: correction = 2'sd1;
                                21'h150015: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 12)) begin : g_w2d_11_12
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h15000b: correction = 2'sd1;
                                21'h15000f: correction = 2'sd1;
                                21'h15001b: correction = 2'sd1;
                                21'h15001f: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 13)) begin : g_w2d_11_13
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h15000b: correction = 2'sd1;
                                21'h15001b: correction = 2'sd1;
                                21'h15001f: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 16)) begin : g_w2d_11_16
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h042409: correction = -2'sd1;
                                21'h150005: correction = -2'sd1;
                                21'h15000b: correction = 2'sd1;
                                21'h15000f: correction = 2'sd1;
                                21'h15001b: correction = 2'sd1;
                                21'h15001f: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 18)) begin : g_w2d_11_18
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140006: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 21)) begin : g_w2d_11_21
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h150008: correction = 2'sd1;
                                21'h15000a: correction = 2'sd1;
                                21'h15000e: correction = 2'sd1;
                                21'h150018: correction = 2'sd1;
                                21'h15001a: correction = 2'sd1;
                                21'h15001e: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 23)) begin : g_w2d_11_23
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h150006: correction = 2'sd1;
                                21'h150008: correction = 2'sd1;
                                21'h15000a: correction = 2'sd1;
                                21'h15000e: correction = 2'sd1;
                                21'h150018: correction = 2'sd1;
                                21'h15001a: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 24)) begin : g_w2d_11_24
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h150006: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 25)) begin : g_w2d_11_25
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h15001b: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 26)) begin : g_w2d_11_26
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h150002: correction = -2'sd1;
                                21'h150012: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 27)) begin : g_w2d_11_27
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h150002: correction = -2'sd1;
                                21'h150008: correction = -2'sd1;
                                21'h15000a: correction = -2'sd1;
                                21'h15000e: correction = -2'sd1;
                                21'h150018: correction = -2'sd1;
                                21'h15001a: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 29)) begin : g_w2d_11_29
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h150002: correction = -2'sd1;
                                21'h150006: correction = -2'sd1;
                                21'h150008: correction = -2'sd1;
                                21'h15000a: correction = -2'sd1;
                                21'h15000e: correction = -2'sd1;
                                21'h150016: correction = -2'sd1;
                                21'h15001a: correction = -2'sd1;
                                21'h15001e: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 11) && (l == 31)) begin : g_w2d_11_31
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h15000b: correction = 2'sd1;
                                21'h15000f: correction = 2'sd1;
                                21'h15001b: correction = 2'sd1;
                                21'h15001f: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 12) && (l == 0)) begin : g_w2d_12_0
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140c00: correction = -2'sd1;
                                21'h140c06: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 12) && (l == 6)) begin : g_w2d_12_6
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0a240a: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 12) && (l == 16)) begin : g_w2d_12_16
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140c00: correction = -2'sd1;
                                21'h140c01: correction = -2'sd1;
                                21'h140c06: correction = 2'sd1;
                                21'h140c07: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 12) && (l == 29)) begin : g_w2d_12_29
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140c00: correction = 2'sd1;
                                21'h140c06: correction = -2'sd1;
                                21'h140c07: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 13) && (l == 0)) begin : g_w2d_13_0
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140002: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 13) && (l == 6)) begin : g_w2d_13_6
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140000: correction = 2'sd1;
                                21'h140002: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 13) && (l == 16)) begin : g_w2d_13_16
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140001: correction = -2'sd1;
                                21'h140003: correction = -2'sd1;
                                21'h140007: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 13) && (l == 17)) begin : g_w2d_13_17
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140c00: correction = -2'sd1;
                                21'h140c02: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 13) && (l == 22)) begin : g_w2d_13_22
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140003: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 14) && (l == 19)) begin : g_w2d_14_19
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h0a180a: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 15) && (l == 6)) begin : g_w2d_15_6
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140000: correction = -2'sd1;
                                21'h140006: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 15) && (l == 22)) begin : g_w2d_15_22
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140000: correction = -2'sd1;
                                21'h140001: correction = -2'sd1;
                                21'h140006: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 16) && (l == 7)) begin : g_w2d_16_7
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h040c0d: correction = -2'sd1;
                                21'h043004: correction = 2'sd1;
                                21'h043007: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 16) && (l == 23)) begin : g_w2d_16_23
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h040c0d: correction = 2'sd1;
                                21'h043004: correction = -2'sd1;
                                21'h043007: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 16) && (l == 29)) begin : g_w2d_16_29
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140006: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 17) && (l == 10)) begin : g_w2d_17_10
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140000: correction = -2'sd1;
                                21'h140002: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 17) && (l == 18)) begin : g_w2d_17_18
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140007: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 17) && (l == 19)) begin : g_w2d_17_19
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140c05: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 17) && (l == 21)) begin : g_w2d_17_21
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140c01: correction = 2'sd1;
                                21'h140c05: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 17) && (l == 26)) begin : g_w2d_17_26
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h04300e: correction = 2'sd1;
                                21'h140003: correction = 2'sd1;
                                21'h140004: correction = 2'sd1;
                                21'h140005: correction = 2'sd1;
                                21'h140006: correction = 2'sd1;
                                21'h140007: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 19) && (l == 9)) begin : g_w2d_19_9
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h042408: correction = -2'sd1;
                                21'h04240a: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 20) && (l == 2)) begin : g_w2d_20_2
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140004: correction = -2'sd1;
                                21'h140006: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 20) && (l == 4)) begin : g_w2d_20_4
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140006: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 20) && (l == 10)) begin : g_w2d_20_10
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140002: correction = 2'sd1;
                                21'h140004: correction = 2'sd1;
                                21'h140006: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 20) && (l == 21)) begin : g_w2d_20_21
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140001: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 20) && (l == 23)) begin : g_w2d_20_23
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h041807: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 20) && (l == 25)) begin : g_w2d_20_25
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140001: correction = -2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 20) && (l == 26)) begin : g_w2d_20_26
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h140000: correction = -2'sd1;
                                21'h140001: correction = -2'sd1;
                                21'h140003: correction = -2'sd1;
                                21'h140006: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 22) && (l == 7)) begin : g_w2d_22_7
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h041801: correction = -2'sd1;
                                21'h04180d: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                            (PHYSICAL_PE_BASE+p == 22) && (l == 23)) begin : g_w2d_22_23
                        logic signed [1:0] correction;
                        always_comb begin
                            correction='0;
                            if (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) && (in_winograd_f23 && in_winograd_2d))
                                case ({in_winograd_layer_id,in_output_base,in_group})
                                21'h041801: correction = 2'sd1;
                                    default: ;
                                endcase
                        end
                        assign w2d_high_correction=correction;
                    end
                    else assign w2d_high_correction='0;
                    wire signed [1:0] high_correction = (in_winograd_f23 && in_winograd_2d) ?
                        w2d_high_correction : legacy_high_correction;
                    // Decode the exact high-weight correction before the
                    // existing issue boundary. The weight, factor and token
                    // still enter the leaf on the same cycle, but the DSP
                    // no longer contains the layer/group table or upper-bit
                    // addition on its combinational input path.
                    localparam integer LEAF_W = tree_node_width(p,0,l);
                    wire dual_mode_c = (ENABLE_DUAL_POSITION != 0) && (p < DUAL_PE_COUNT) && in_dual_position;
                    wire signed [BW_W-1:0] weight_next =
                        (dual_mode_c || (ENABLE_SHARED_LANE_MASK!=0 && ENABLE_WINOGRAD_F23!=0) ||
                         in_lane_valid[p*LANES+l]) ?
                        in_weight[(p*LANES+l)*BW_W+:BW_W] : BW_W'(0);
                    wire [1:0] upper_weight_next={2{weight_next[BW_W-1]}} +
                        ((!dual_mode_c && in_lane_valid[p*LANES+l]) ? high_correction : 2'd0);
                    // R8 zero hold: a zero factor makes the DSP leaf w*0+correction
                    // for any w, so keep the previous weight operand (no toggling).
                    // Inputs are cluster-local registers and stable mode flags.
                    wire r8_zero_hold_c = (ENABLE_R8_ZERO_HOLD != 0) && (p < DSP_PRODUCT_PE_COUNT) && !in_depthwise &&
                        (((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) ? (in_lane_zero_win[l] && (!in_tile_pair || in_prior_factor[l*6+:6]==0)) :
                         (((ENABLE_DUAL_POSITION != 0) && (p < DUAL_PE_COUNT) && in_dual_position) ?
                          (in_lane_zero_spike[l] && in_lane_zero_odd[l]) : in_lane_zero_spike[l]));
                    logic signed [BW_W+1:0] exact_weight;
                    always_ff @(posedge clk)
                        if (in_issue_ce[p] && in_pe_mask[p] && !r8_zero_hold_c)
                            exact_weight <= {upper_weight_next,weight_next};
`ifdef V5_SIM_ASSERTS
                    logic r8_held_q = 1'b0;
                    always_ff @(posedge clk) if (in_issue_ce[p] && in_pe_mask[p]) r8_held_q <= r8_zero_hold_c;
`endif
                    if ((ENABLE_R9_DSP_PAIR != 0) && (p < DSP_PRODUCT_PE_COUNT)) begin : g_pair_leaf
                        wire [5:0] private_next;
                        if (l < DW_TAPS_PER_PE) begin : g_private_next
                            assign private_next=dw_factor_control_d[p][l*6+:6];
                        end else assign private_next=6'b0;
                        wire [5:0] code_next=private_next |
                            factor_control_d[p/BROADCAST_GROUP_SIZE][l*6+:6];
                        (* max_fanout = 4 *) logic signed [6:0] factor_q;
                        // Select the sign-extended value after the transform
                        // lookup so the high-fanout mode bits only feed muxes.
                        wire [2:0] raw_s = in_spike[l*3+:3];
                        wire shared_en = (ENABLE_SHARED_LANE_MASK==0) ||
                            in_dual_position || in_lane_valid[(p/BROADCAST_GROUP_SIZE)*BROADCAST_GROUP_SIZE*LANES+l];
                        wire signed [6:0] win_value = direct_factor($signed(in_winograd_spike[l*6+:6]),in_winograd_2d);
                        wire [2:0] dw_value;
                        if(l < DW_TAPS_PER_PE)begin:g_dw_direct
                            wire [2:0] count = in_dw_spike[(p*DW_TAPS_PER_PE+l)*3+:3];
                            assign dw_value = ((ENABLE_SHARED_LANE_MASK==0 || in_lane_valid[p*LANES+l]) &&
                                !(ENABLE_DUAL_POSITION && in_dual_position) && count<=4) ? count : 3'd0;
                        end else assign dw_value = 3'd0;
                        wire [6:0] selected_factor = in_winograd_f23 ? (shared_en ? win_value : 7'd0) :
                            {4'd0,(in_depthwise ? dw_value : ((shared_en && raw_s<=4) ? raw_s : 3'd0))};
`ifdef V5_SIM_ASSERTS
                        always @(posedge clk) if(in_issue_ce[p] && in_pe_mask[p] &&
                            selected_factor !== 7'sd11 && selected_factor !== 7'sd13 &&
                            selected_factor !== native_factor(code_next)) $fatal(1,"DIRECT_FACTOR_MISMATCH");
`endif
                        // Native multiplication needs no shift/add correction.
                        // native_correction(c) = -(c[4] + !c[5]) exactly cancels
                        // the legacy tree correction, also for DW codes 0..4.
                        always_ff @(posedge clk) begin
                            if (in_issue_ce[p] && in_pe_mask[p])
                                factor_q <= selected_factor;
                        end
                        // Sign adjustment makes the signed 27-bit input
                        // exactly previous*2^20 + current, including current<0.
                        wire signed [5:0] high_factor =
                            ((ENABLE_DUAL_POSITION!=0) && (p<DUAL_PE_COUNT)) ?
                            packed_high_q[p/BROADCAST_GROUP_SIZE][l] : 6'sd0;
                        wire [29:0] r9_a = {{4{high_factor[5]}}, high_factor, {13{factor_q[6]}}, factor_q};
                        wire [17:0] r9_b = {{(18-BW_W-2){upper_weight_next[1]}}, upper_weight_next, weight_next};
                        wire r9_ceb = in_issue_ce[p] && in_pe_mask[p] && !r8_zero_hold_c;
`ifdef V5_SIM_ASSERTS
                        always @(posedge clk) if(rst_n && !clear && issue_valid_q[p]) begin
                            if((ENABLE_DUAL_POSITION != 0) && (p < DUAL_PE_COUNT) && !issue_dual_q[p] &&
                               (odd_factor_bcast_q[p/BROADCAST_GROUP_SIZE][l] !== 4'sd0))
                                $fatal(1,"R9_ODD_BCAST_ZERO_MISMATCH p=%0d l=%0d", p, l);
                        end
`endif
                        if(l==31)begin:g_c_term
                            logic signed [11:0] w;
                            (* use_dsp="no" *) logic signed [18:0] low,high;
                            logic [47:0] term;
                            always_ff @(posedge clk)begin
                                if(r9_ceb)w<=r9_b[11:0];
                                if(issue_valid_q[p])begin
                                    // The DSP sees the sign-filled low field as a
                                    // positive residue. Here low is already signed.
                                    low<=w*factor_q;
                                    high<=w*($signed(high_factor)+$signed({5'd0,factor_q[6]}));
                                end
                                if(quad_v[p][0])term<=(48'(high)<<<20)+48'(low);
                            end
                            assign lane_c[p]=term;
                        end else begin:g_cascade
                            localparam integer D=(l%4)+(l>=28);
                            localparam integer AR=D>2 ? 2 : D;
                            localparam integer BR=D==0 ? 1 : 2;
                            wire [4:0] token={quad_v[p],issue_valid_q[p]};
                            logic [29:0] late_a;
                            logic [17:0] late_b,late_b2;
                            always_ff @(posedge clk)begin
                                late_a<=r9_a;
                                if(r9_ceb)late_b<=r9_b;
                                late_b2<=late_b;
                            end
                            wire [29:0] a_in=D==3 ? late_a : r9_a;
                            wire [17:0] b_in=D==3 ? late_b2 : D==2 ? late_b : r9_b;
                            wire [47:0] cascade_in;
                            if(l%4==0)assign cascade_in=48'd0;
                            else assign cascade_in=r9_pcout[p][l-1];
                            wire [47:0] partial_sum;
                            if(D==3)assign quad_p[p][l/4]=partial_sum;
                            DSP48E2 #(
                                .AREG(AR),.ACASCREG(AR),.BREG(BR),.BCASCREG(BR),
                                .CREG(0),.DREG(0),.ADREG(0),.MREG(1),.PREG(1),
                                .OPMODEREG(0),.ALUMODEREG(0),.INMODEREG(0),
                                .CARRYINREG(0),.CARRYINSELREG(0),.AMULTSEL("A"),.BMULTSEL("B"),
                                .A_INPUT("DIRECT"),.B_INPUT("DIRECT"),.PREADDINSEL("A"),
                                .USE_MULT("MULTIPLY"),.USE_SIMD("ONE48"),.USE_PATTERN_DETECT("NO_PATDET")
                            ) u_quad (
                                .CLK(clk),.A(a_in),.B(b_in),.C(l==28 ? lane_c[p] : 48'd0),.D(27'd0),
                                .ACIN(30'd0),.BCIN(18'd0),.PCIN(cascade_in),.CARRYCASCIN(1'b0),.MULTSIGNIN(1'b0),
                                .CARRYIN(1'b0),.CARRYINSEL(3'd0),.ALUMODE(4'd0),.INMODE(5'd0),
                                .OPMODE(l==28 ? 9'b000110101 : (l%4)==0 ? 9'b000000101 : 9'b000010101),
                                .CEA1(AR==2),.CEA2(AR!=0),.CEB1(D>=2 || (D==1 && r9_ceb)),
                                .CEB2(D!=0 || r9_ceb),.CEC(1'b0),.CED(1'b0),
                                .CEAD(1'b0),.CEM(token[D]),.CEP(token[D+1]),.CECTRL(1'b0),.CEINMODE(1'b0),
                                .CEALUMODE(1'b0),.CECARRYIN(1'b0),
                                .RSTA(1'b0),.RSTB(1'b0),.RSTC(1'b0),.RSTD(1'b0),.RSTM(1'b0),.RSTP(1'b0),
                                .RSTCTRL(1'b0),.RSTINMODE(1'b0),.RSTALUMODE(1'b0),.RSTALLCARRYIN(1'b0),
                                .P(partial_sum),.PCOUT(r9_pcout[p][l]),.ACOUT(),.BCOUT(),.CARRYCASCOUT(),.CARRYOUT(),
                                .MULTSIGNOUT(),.OVERFLOW(),.UNDERFLOW(),.PATTERNDETECT(),.PATTERNBDETECT(),.XOROUT()
                            );
                        end
                        assign sum_pipe[p][0][l] = '0;
                        assign odd_leaf_raw[p][l] = '0;
                        assign odd_leaf_borrow[p][l] = 1'b0;
                    end else if (p < DSP_PRODUCT_PE_COUNT) begin : g_dsp_leaf
                        wire signed [PRODUCT_W+1:0] raw_product_q;
                        // Decode before the existing issue register boundary.
                        // These registers represent exactly the same issue as
                        // issue_weight_q and factor_control_q; product latency
                        // and all valid/metadata pipelines remain unchanged.
                        // Note: in Dual-Position mode, decode_factor(s_even)
                        // ALREADY produces native_factor = {4'd0, s_even} and
                        // native_correction = -1 (cancelled by correction_pipe),
                        // keeping (w*s_even - 1) in [-2049, +2043] with zero
                        // extra muxes on factor_q or correction_q!
                        wire [5:0] private_next;
                        if (l < DW_TAPS_PER_PE) begin : g_private_next
                            assign private_next=dw_factor_control_d[p][l*6+:6];
                        end else assign private_next=6'b0;
                        wire [5:0] code_next=private_next |
                            factor_control_d[p/BROADCAST_GROUP_SIZE][l*6+:6];
                        wire signed [6:0] nf_next = native_factor(code_next);
                        (* max_fanout = 4 *) logic signed [6:0] factor_q;
                        (* max_fanout = 4 *) logic signed [2:0] correction_q;
                        always_ff @(posedge clk) begin
                            if (in_issue_ce[p] && in_pe_mask[p]) begin
                                factor_q     <= nf_next;
                                correction_q <= native_correction(code_next);
                            end
                        end
`ifdef V5_SIM_ASSERTS
                        always @(posedge clk) if(rst_n && !clear && issue_valid_q[p]) begin
                            if(factor_q !== native_factor(control) ||
                               correction_q !== native_correction(control))
                                $fatal(1,"NATIVE_PRODUCT_PREDECODE_ALIGNMENT");
                            if((ENABLE_DUAL_POSITION != 0) && (p < DUAL_PE_COUNT) && !issue_dual_q[p] &&
                               (odd_factor_bcast_q[p/BROADCAST_GROUP_SIZE][l] !== 4'sd0))
                                $fatal(1,"ODD_BCAST_ZERO_MISMATCH p=%0d l=%0d", p, l);
                            if(r8_held_q && ((factor_q !== 7'sd0) ||
                               (odd_factor_bcast_q[p/BROADCAST_GROUP_SIZE][l] !== 4'sd0)))
                                $fatal(1,"R8_ZERO_HOLD_NONZERO_FACTOR p=%0d l=%0d f=%0d", p, l, factor_q);
                        end
`endif
                        v8_zcu102_registered_predecoded_product_dsp #(
                            .IN_W(BW_W+2), .OUT_W(PRODUCT_W+2),
                            .ENABLE_DUAL_ODD((ENABLE_DUAL_POSITION != 0) && (p < DUAL_PE_COUNT))
                        ) u_product (
                            .clk(clk), .ce(issue_valid_q[p]), .weight(exact_weight), .factor(factor_q),
                            .odd_factor(odd_factor_bcast_q[p/BROADCAST_GROUP_SIZE][l]),
                            .correction(correction_q), .value(raw_product_q),
                            .odd_raw(odd_leaf_raw[p][l]), .odd_borrow(odd_leaf_borrow[p][l])
                        );
                        // Match the reference raw truncation and bounded-leaf
                        // sign extension. This replaces the original one-cycle
                        // leaf register; no valid/metadata latency is added.
                        assign sum_pipe[p][0][l] = TREE_W'(LEAF_W'(raw_product_q));
                    end else begin : g_carry_leaf
                        logic signed [12:0] odd_carry_leaf_q;
                        wire signed [BW_W-1:0] w_dual_q = issue_weight_q[p][l*BW_W+:BW_W];
                        wire [2:0] odd_q   = win_spike_bcast_q[p/BROADCAST_GROUP_SIZE][l*3+:3];
                        wire [2:0] odd_s_q = (odd_q <= 3'd4) ? odd_q : 3'd0;
                        (* use_dsp="no" *) wire signed [LEAF_W-1:0] leaf_value =
                            LEAF_W'(decoded_product_raw(exact_weight,control));
                        always_ff @(posedge clk) begin
                            if (issue_valid_q[p]) begin
                                sum_pipe[p][0][l] <= TREE_W'(leaf_value);
                                if ((ENABLE_DUAL_POSITION != 0) && (p < DUAL_PE_COUNT) && issue_dual_q[p])
                                    odd_carry_leaf_q <= 13'($signed(w_dual_q) * $signed({1'b0, odd_s_q}));
                            end
                        end
                        assign odd_leaf_raw[p][l]    = ((ENABLE_DUAL_POSITION != 0) && (p < DUAL_PE_COUNT)) ? odd_carry_leaf_q : '0;
                        assign odd_leaf_borrow[p][l] = 1'b0;
                    end
                end
            end
        end
    endgenerate

    generate
        if ((ENABLE_DUAL_POSITION != 0) && (DUAL_PE_COUNT > 0)) begin : g_dual_odd_tree
            for (genvar p = 0; p < PE_COUNT; p = p + 1) begin : g_pe
                if ((ENABLE_WINOGRAD_F23 != 0) && (ENABLE_R9_DSP_PAIR != 0) && (p < DUAL_PE_COUNT) && (p < DSP_PRODUCT_PE_COUNT)) begin : g_r9_odd
                    // Signed low field borrows exactly one from the upper field.
                    logic signed [TREE_W-1:0] tree [2:4][0:7];
                    for (genvar k=0;k<8;k++) begin : g_four
                        wire [47:0] x=quad_p[p][k];
                        always_ff @(posedge clk)
                            if (valid_pipe[p][1] && (dual_pipe[p][1] || pair_pipe[p][1]))
                                tree[2][k] <= $signed(x[39:20]) + TREE_W'(x[19]);
                    end
                    for (genvar d=3;d<=4;d++) begin : g_level
                        for (genvar k=0;k<(32>>d);k++) begin : g_node
                            always_ff @(posedge clk)
                                if (valid_pipe[p][d-1] && (dual_pipe[p][d-1] || pair_pipe[p][d-1]))
                                    tree[d][k] <= tree[d-1][2*k] + tree[d-1][2*k+1];
                        end
                    end
                    always_ff @(posedge clk) begin
                        if (valid_pipe[p][4] && (dual_pipe[p][4] || pair_pipe[p][4])) begin
                            odd_root_q[p] <= tree[4][0] + tree[4][1];
                            prior_half_q[p] <= component_pipe[p][4][1] ? tree[4][0] : tree[4][1];
                        end
                    end
                end else if (p < DUAL_PE_COUNT) begin : g_active_odd
                    // Registered 1-level-per-clock LUT6_2+CARRY8 ternary/binary reduction:
                    // Preserves minimal ~280 LUTs/PE (no combinational CSA flattening),
                    // elaborated ONLY on PEs 0..DUAL_PE_COUNT-1 (0 LUTs on PEs 16..23!).
                    (* use_dsp = "no" *) logic signed [14:0] t_odd_q   [0:9];
                    (* use_dsp = "no" *) logic signed [13:0] t_odd_10_q;
                    logic [5:0]                              b_sum0_q;
                    (* use_dsp = "no" *) logic signed [16:0] q4_odd_q  [0:3];
                    (* use_dsp = "no" *) logic signed [17:0] h_odd_q   [0:1];
                    (* use_dsp = "no" *) logic signed [17:0] odd_s3_q;

                    wire [31:0] bvec_c;
                    for (genvar bl = 0; bl < 32; bl = bl + 1) begin : g_bvec
                        assign bvec_c[bl] = (bl < TREE_NODES) ? odd_leaf_borrow[p][bl] : 1'b0;
                    end
                    wire [2:0] bc0_c = bvec_c[0]  + bvec_c[1]  + bvec_c[2]  + bvec_c[3]  + bvec_c[4]  + bvec_c[5];
                    wire [2:0] bc1_c = bvec_c[6]  + bvec_c[7]  + bvec_c[8]  + bvec_c[9]  + bvec_c[10] + bvec_c[11];
                    wire [2:0] bc2_c = bvec_c[12] + bvec_c[13] + bvec_c[14] + bvec_c[15] + bvec_c[16] + bvec_c[17];
                    wire [2:0] bc3_c = bvec_c[18] + bvec_c[19] + bvec_c[20] + bvec_c[21] + bvec_c[22] + bvec_c[23];
                    wire [2:0] bc4_c = bvec_c[24] + bvec_c[25] + bvec_c[26] + bvec_c[27] + bvec_c[28] + bvec_c[29];
                    wire [1:0] bc5_c = bvec_c[30] + bvec_c[31];
                    (* use_dsp = "no" *) wire [4:0] b_half0_c = 5'(bc0_c) + 5'(bc1_c) + 5'(bc2_c);
                    (* use_dsp = "no" *) wire [4:0] b_half1_c = 5'(bc3_c) + 5'(bc4_c) + 5'(bc5_c);
                    (* use_dsp = "no" *) wire [5:0] b_sum0_d  = 6'(b_half0_c) + 6'(b_half1_c);

                    always_ff @(posedge clk) begin
                        if (valid_pipe[p][0] && dual_pipe[p][0]) begin
                            for (int k = 0; k < 10; k++) begin
                                t_odd_q[k] <= 15'(odd_leaf_raw[p][3*k + 0]) +
                                              15'(odd_leaf_raw[p][3*k + 1]) +
                                              15'(odd_leaf_raw[p][3*k + 2]);
                            end
                            t_odd_10_q <= 14'(odd_leaf_raw[p][30]) + 14'(odd_leaf_raw[p][31]);
                            b_sum0_q   <= b_sum0_d;
                        end
                        if (valid_pipe[p][1] && dual_pipe[p][1]) begin
                            q4_odd_q[0] <= 17'(t_odd_q[0]) + 17'(t_odd_q[1]) + 17'(t_odd_q[2]);
                            q4_odd_q[1] <= 17'(t_odd_q[3]) + 17'(t_odd_q[4]) + 17'(t_odd_q[5]);
                            q4_odd_q[2] <= 17'(t_odd_q[6]) + 17'(t_odd_q[7]) + 17'(t_odd_q[8]);
                            q4_odd_q[3] <= 17'(t_odd_q[9]) + 17'(t_odd_10_q) + 17'($signed({1'b0, b_sum0_q}));
                        end
                        if (valid_pipe[p][2] && dual_pipe[p][2]) begin
                            h_odd_q[0] <= 18'(q4_odd_q[0]) + 18'(q4_odd_q[1]);
                            h_odd_q[1] <= 18'(q4_odd_q[2]) + 18'(q4_odd_q[3]);
                        end
                        if (valid_pipe[p][3] && dual_pipe[p][3]) begin
                            odd_s3_q <= h_odd_q[0] + h_odd_q[1];
                        end
                        if (valid_pipe[p][4] && dual_pipe[p][4]) begin
                            odd_root_q[p] <= odd_s3_q;
                        end
                    end
                end else begin : g_inactive_odd
                    assign odd_root_q[p] = '0;
                end
            end
        end else begin : g_no_dual_odd_tree
            for (genvar p = 0; p < PE_COUNT; p = p + 1) begin : g_pe
                assign odd_root_q[p] = '0;
            end
        end
    endgenerate

    generate
        for (genvar p=0; p<PE_COUNT; p=p+1) begin : g_bounded_tree
            for (genvar level=1; level<=TREE_LEVELS; level=level+1) begin : g_level
                for (genvar node=0; node<(TREE_NODES >> level); node=node+1) begin : g_node
                    localparam integer NODE_W = tree_node_width(p,level,node);
                    wire signed [NODE_W-1:0] node_sum;
                    if(ENABLE_WINOGRAD_F23!=0 && level==TREE_LEVELS &&
                       !(ENABLE_R9_DSP_PAIR && p < DSP_PRODUCT_PE_COUNT)) begin:g_correct_root
                        wire [CORR_W-1:0] correction=
                            correction_pipe[p/BROADCAST_GROUP_SIZE][level-1][0]+
                            correction_pipe[p/BROADCAST_GROUP_SIZE][level-1][1];
                        assign node_sum=NODE_W'(sum_pipe[p][level-1][0])+
                            NODE_W'(sum_pipe[p][level-1][1])+NODE_W'(correction);
                    end else assign node_sum=NODE_W'(sum_pipe[p][level-1][node*2])+
                        NODE_W'(sum_pipe[p][level-1][node*2+1]);
                    if ((ENABLE_WINOGRAD_F23 != 0) && (ENABLE_R9_DSP_PAIR != 0) && (p < DSP_PRODUCT_PE_COUNT) && (level == 1)) begin : g_r9_level1
                        assign sum_pipe[p][level][node]='0;
                    end else if(QUAD && p<DSP_PRODUCT_PE_COUNT && level==2)begin:g_quad
                        always_ff @(posedge clk)if(valid_pipe[p][1])
                            sum_pipe[p][level][node]<=quad_p[p][node][19:0];
                    end else begin : g_level_reg
                        always_ff @(posedge clk)
                            if (valid_pipe[p][level-1])
                                sum_pipe[p][level][node] <= TREE_W'(node_sum);
                    end
                end
            end
        end
    endgenerate

    // Narrow shift/add products.  Spike codes 5..7 deliberately map to zero,
    // matching the established replay PE contract.
    always_comb begin
        for (pe_comb_i = 0; pe_comb_i < PE_COUNT;
             pe_comb_i = pe_comb_i + 1) begin
            for (lane_i = 0; lane_i < LANES; lane_i = lane_i + 1) begin
                logic signed [TREE_W-1:0] weight_ext;
                logic [2:0] spike_code;
                weight_ext = {
                    {(TREE_W-BW_W){
                        issue_weight_q[pe_comb_i]
                            [lane_i*BW_W + BW_W - 1]}},
                    issue_weight_q[pe_comb_i][lane_i*BW_W +: BW_W]
                };
                spike_code = spike_bcast_q[
                    pe_comb_i / BROADCAST_GROUP_SIZE][lane_i*3 +: 3];
                if (issue_depthwise_q[pe_comb_i]) begin
                    if (lane_i < DW_TAPS_PER_PE)
                        spike_code = issue_dw_spike_q[pe_comb_i]
                            [lane_i*3 +: 3];
                    else
                        spike_code = 3'd0;
                end
                legacy_lane_product[pe_comb_i][lane_i] = '0;
                if (issue_lane_valid_q[pe_comb_i][lane_i]) begin
                    unique case (spike_code)
                        3'd0: legacy_lane_product[pe_comb_i][lane_i] = '0;
                        3'd1: legacy_lane_product[pe_comb_i][lane_i] = weight_ext;
                        3'd2: legacy_lane_product[pe_comb_i][lane_i] = weight_ext <<< 1;
                        3'd3: legacy_lane_product[pe_comb_i][lane_i] =
                                  (weight_ext <<< 1) + weight_ext;
                        3'd4: legacy_lane_product[pe_comb_i][lane_i] = weight_ext <<< 2;
                        default: legacy_lane_product[pe_comb_i][lane_i] = '0;
                    endcase
                end
            end
            tree_sum_ext[pe_comb_i] = {
                {(BW_ACC-TREE_W){
                    sum_pipe[pe_comb_i][TREE_LEVELS][0][TREE_W-1]}},
                sum_pipe[pe_comb_i][TREE_LEVELS][0]
            };
            // Direct and F23 output 0 share one BW_ACC+1-bit accumulator.
            // Direct takes the low BW_ACC bits, so its extra carry bit never
            // changes the original modulo-2**BW_ACC result. F23 starts from
            // 2*bias and divides the even final sum by two. Every first group
            // initializes from its own mode/bias, including a mode transition.
            main_sum[pe_comb_i] = main_acc[pe_comb_i];
            if (first_pipe[pe_comb_i][TREE_LEVELS]) begin
                main_sum[pe_comb_i] = WIN_ACC_W'(bias_pipe[pe_comb_i][TREE_LEVELS]);
                if ((ENABLE_WINOGRAD_F23 != 0) && win_pipe[pe_comb_i][TREE_LEVELS])
                    main_sum[pe_comb_i] = main_sum[pe_comb_i] <<< (mode2d_pipe[pe_comb_i][TREE_LEVELS] ? 2 : 1);
            end
            win_sum1[pe_comb_i] = first_pipe[pe_comb_i][TREE_LEVELS] ?
                (((ENABLE_DUAL_POSITION != 0) && dual_pipe[pe_comb_i][TREE_LEVELS]) ?
                 WIN_ACC_W'(bias_pipe[pe_comb_i][TREE_LEVELS]) :
                 (WIN_ACC_W'(bias_pipe[pe_comb_i][TREE_LEVELS]) <<< (mode2d_pipe[pe_comb_i][TREE_LEVELS] ? 2 : 1))) :
                win_acc1[pe_comb_i];
            // Select or zero the narrow tree operand before extension. This
            // implements the component3 hold without a wide mux after the
            // accumulator carry chain; first-group bias semantics stay exact.
            main_term0[pe_comb_i] = sum_pipe[pe_comb_i][TREE_LEVELS][0];
            if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                split_pipe[pe_comb_i][TREE_LEVELS] &&
                component_pipe[pe_comb_i][TREE_LEVELS][1])
                main_term0[pe_comb_i] = split_selected_sum_q[pe_comb_i];
            if ((ENABLE_WINOGRAD_F23 != 0) && win_pipe[pe_comb_i][TREE_LEVELS] &&
                ((component_pipe[pe_comb_i][TREE_LEVELS][1:0] == 2'd3) ||
                 (mode2d_pipe[pe_comb_i][TREE_LEVELS] && (component_pipe[pe_comb_i][TREE_LEVELS][3:2] == 2'd3))))
                main_term0[pe_comb_i] = '0;
            main_sum[pe_comb_i] = main_sum[pe_comb_i] + WIN_ACC_W'(main_term0[pe_comb_i]);
            // Select the operand before one shared carry chain. C16 pair01
            // adds m1; pair23 subtracts m2+m3. Ordinary components1/2/3
            // add/subtract the full tree. Component0 contributes zero.
            // The appended carry bit merges the two's-complement +1 into
            // that same adder, preserving the original modulo-2**WIN_ACC_W
            // result and output latency without duplicate add/sub circuits.
            if ((ENABLE_DUAL_POSITION != 0) && dual_pipe[pe_comb_i][TREE_LEVELS]) begin
                win_subtract1[pe_comb_i] = 1'b0;
                win_term1[pe_comb_i] = WIN_ACC_W'(odd_root_q[pe_comb_i]);
            end else begin
                win_subtract1[pe_comb_i] = component_pipe[pe_comb_i][TREE_LEVELS][1];
                win_term1[pe_comb_i] = WIN_ACC_W'(tree_sum_ext[pe_comb_i]);
                if ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                    split_pipe[pe_comb_i][TREE_LEVELS]) begin
                    if (!win_subtract1[pe_comb_i])
                        win_term1[pe_comb_i] = WIN_ACC_W'(split_selected_sum_q[pe_comb_i]);
                end else if (component_pipe[pe_comb_i][TREE_LEVELS] == 0)
                    win_term1[pe_comb_i] = '0;
                if (mode2d_pipe[pe_comb_i][TREE_LEVELS] &&
                    ((component_pipe[pe_comb_i][TREE_LEVELS][3:2]==3) ||
                     (component_pipe[pe_comb_i][TREE_LEVELS][1:0]==0 && !split_pipe[pe_comb_i][TREE_LEVELS])))
                    win_term1[pe_comb_i]='0;
            end
            win_term1_xor[pe_comb_i] = win_term1[pe_comb_i] ^
                {WIN_ACC_W{win_subtract1[pe_comb_i]}};
            win_addsub1[pe_comb_i] = {win_sum1[pe_comb_i],1'b1} +
                {win_term1_xor[pe_comb_i],win_subtract1[pe_comb_i]};
            win_sum1[pe_comb_i] = $signed(win_addsub1[pe_comb_i][WIN_ACC_W:1]);
            for (int o=0;o<4;o++)
                prior_sum[pe_comb_i][o]=inverse2d_add(prior_acc[pe_comb_i][o],
                    WIN_ACC_W'(bias_pipe[pe_comb_i][TREE_LEVELS]), odd_root_q[pe_comb_i],
                    prior_half_q[pe_comb_i], split_pipe[pe_comb_i][TREE_LEVELS],
                    first_pipe[pe_comb_i][TREE_LEVELS], component_pipe[pe_comb_i][TREE_LEVELS][3:0],o);
            win_sum2[pe_comb_i]=inverse2d_add(win_acc2[pe_comb_i],WIN_ACC_W'(bias_pipe[pe_comb_i][TREE_LEVELS]),
                sum_pipe[pe_comb_i][TREE_LEVELS][0],split_selected_sum_q[pe_comb_i],split_pipe[pe_comb_i][TREE_LEVELS],first_pipe[pe_comb_i][TREE_LEVELS],component_pipe[pe_comb_i][TREE_LEVELS][3:0],2);
            win_sum3[pe_comb_i]=inverse2d_add(win_acc3[pe_comb_i],WIN_ACC_W'(bias_pipe[pe_comb_i][TREE_LEVELS]),
                sum_pipe[pe_comb_i][TREE_LEVELS][0],split_selected_sum_q[pe_comb_i],split_pipe[pe_comb_i][TREE_LEVELS],first_pipe[pe_comb_i][TREE_LEVELS],component_pipe[pe_comb_i][TREE_LEVELS][3:0],3);

        end
    end

    always_ff @(posedge clk) begin
        issue_layer_q <= in_winograd_layer_id;
        issue_extension_kind_q <= in_winograd_extension_kind;
        issue_output_base_q <= in_output_base;
        issue_group_q <= in_group;
        // One shared spike input becomes BCAST_GROUPS physical register copies.
        for (bcast_i = 0; bcast_i < BCAST_GROUPS;
             bcast_i = bcast_i + 1) begin
            if (|in_issue_ce)
                spike_bcast_q[bcast_i] <= in_spike;
            if ((in_winograd_f23 || ((ENABLE_DUAL_POSITION != 0) && in_dual_position)) && (|in_issue_ce))
                win_spike_bcast_q[bcast_i][95:0] <= in_winograd_spike[95:0];
            if (in_winograd_f23 && (|in_issue_ce))
                win_spike_bcast_q[bcast_i][LANES*6-1:96] <= in_winograd_spike[LANES*6-1:96];
        end

        // Private PE payload travels beside the registered spike broadcast.
        issue_valid_q <= {PE_COUNT{in_valid}} & in_pe_mask;
        for (pe_seq_i = 0; pe_seq_i < PE_COUNT;
             pe_seq_i = pe_seq_i + 1) begin
            issue_depthwise_q[pe_seq_i] <= in_depthwise;
            issue_win_q[pe_seq_i] <= (ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23;
            issue_dual_q[pe_seq_i] <= (ENABLE_DUAL_POSITION != 0) && (pe_seq_i < DUAL_PE_COUNT) && in_dual_position;
            issue_pair_q[pe_seq_i] <= in_tile_pair;
            quad_pair[pe_seq_i]<={quad_pair[pe_seq_i][1:0],issue_pair_q[pe_seq_i]};
            pair_pipe[pe_seq_i] <= {pair_pipe[pe_seq_i][TREE_LEVELS-1:0],
                QUAD ? quad_pair[pe_seq_i][2] : issue_pair_q[pe_seq_i]};
            issue_component_q[pe_seq_i] <= in_winograd_component;
            issue_2d_q[pe_seq_i] <= in_winograd_f23 && in_winograd_2d;
            issue_split_q[pe_seq_i] <= (ENABLE_F23_EXACT_EXTENSION != 0) &&
                in_winograd_f23 && in_winograd_split_c16;
            if (in_depthwise && in_issue_ce[pe_seq_i] && in_pe_mask[pe_seq_i]) begin
                issue_dw_spike_q[pe_seq_i] <=
                    in_dw_spike[pe_seq_i*DW_TAPS_PER_PE*3 +:
                                DW_TAPS_PER_PE*3];
            end
            issue_first_q[pe_seq_i] <= in_first[pe_seq_i];
            issue_last_q[pe_seq_i] <= in_last[pe_seq_i];
            if (in_issue_ce[pe_seq_i] && in_pe_mask[pe_seq_i]) begin
                issue_pos_q[pe_seq_i] <=
                    in_pos[pe_seq_i*POS_W +: POS_W];
                issue_bias_q[pe_seq_i] <=
                    in_bias[pe_seq_i*BW_ACC +: BW_ACC];
                issue_lane_valid_q[pe_seq_i] <=
                    in_lane_valid[pe_seq_i*LANES +: LANES];
            end
            if ((ENABLE_WINOGRAD_F23 == 0 || pe_seq_i >= DSP_PRODUCT_PE_COUNT) &&
                in_issue_ce[pe_seq_i] && in_pe_mask[pe_seq_i]) begin
                for (integer lane=0; lane<LANES; lane=lane+1)
                    issue_weight_q[pe_seq_i][lane*BW_W+:BW_W] <=
                        (((ENABLE_DUAL_POSITION != 0) && in_dual_position) ||
                         (ENABLE_SHARED_LANE_MASK!=0 && ENABLE_WINOGRAD_F23!=0) ||
                         in_lane_valid[pe_seq_i*LANES+lane]) ?
                        in_weight[(pe_seq_i*LANES+lane)*BW_W+:BW_W] : BW_W'(0);
            end
        end

        // Leaf-product registers are generated above. One tree level per clock.
        for (pe_seq_i = 0; pe_seq_i < PE_COUNT;
             pe_seq_i = pe_seq_i + 1) begin
            valid_pipe[pe_seq_i][0] <= QUAD ? quad_v[pe_seq_i][2] : issue_valid_q[pe_seq_i];
            if (valid_pipe[pe_seq_i][TREE_LEVELS-1]) begin
                split_selected_sum_q[pe_seq_i] <=
                    (component_pipe[pe_seq_i][TREE_LEVELS-1][1] ?
                        sum_pipe[pe_seq_i][TREE_LEVELS-1][0] :
                        sum_pipe[pe_seq_i][TREE_LEVELS-1][1]) +
                    ((ENABLE_WINOGRAD_F23!=0 &&
                      !(ENABLE_R9_DSP_PAIR && pe_seq_i < DSP_PRODUCT_PE_COUNT)) ?
                        TREE_W'(component_pipe[pe_seq_i][TREE_LEVELS-1][1] ?
                            correction_pipe[pe_seq_i/BROADCAST_GROUP_SIZE][TREE_LEVELS-1][0] :
                            correction_pipe[pe_seq_i/BROADCAST_GROUP_SIZE][TREE_LEVELS-1][1]) : TREE_W'(0));
            end
            if(QUAD)begin
                {pos_pipe[pe_seq_i][0],bias_pipe[pe_seq_i][0],split_pipe[pe_seq_i][0],
                 first_pipe[pe_seq_i][0],last_pipe[pe_seq_i][0],win_pipe[pe_seq_i][0],
                 dual_pipe[pe_seq_i][0],mode2d_pipe[pe_seq_i][0],component_pipe[pe_seq_i][0]}
                    <=quad_meta[pe_seq_i][2];
            end else begin
            split_pipe[pe_seq_i][0] <= issue_split_q[pe_seq_i];
            first_pipe[pe_seq_i][0] <= issue_first_q[pe_seq_i];
            last_pipe[pe_seq_i][0] <= issue_last_q[pe_seq_i];
            if (issue_valid_q[pe_seq_i]) begin
                pos_pipe[pe_seq_i][0] <= issue_pos_q[pe_seq_i];
                bias_pipe[pe_seq_i][0] <= issue_bias_q[pe_seq_i];
            end
            win_pipe[pe_seq_i][0] <= issue_win_q[pe_seq_i];
            dual_pipe[pe_seq_i][0] <= issue_dual_q[pe_seq_i];
            mode2d_pipe[pe_seq_i][0] <= issue_2d_q[pe_seq_i];
            component_pipe[pe_seq_i][0] <= issue_component_q[pe_seq_i];
            end
            for (meta_i = 0; meta_i < TREE_LEVELS;
                 meta_i = meta_i + 1) begin
                valid_pipe[pe_seq_i][meta_i+1] <=
                    valid_pipe[pe_seq_i][meta_i];
                first_pipe[pe_seq_i][meta_i+1] <=
                    first_pipe[pe_seq_i][meta_i];
                last_pipe[pe_seq_i][meta_i+1] <=
                    last_pipe[pe_seq_i][meta_i];
                if (valid_pipe[pe_seq_i][meta_i]) begin
                    pos_pipe[pe_seq_i][meta_i+1] <=
                        pos_pipe[pe_seq_i][meta_i];
                    bias_pipe[pe_seq_i][meta_i+1] <=
                        bias_pipe[pe_seq_i][meta_i];
                end
                win_pipe[pe_seq_i][meta_i+1] <= win_pipe[pe_seq_i][meta_i];
                dual_pipe[pe_seq_i][meta_i+1] <= dual_pipe[pe_seq_i][meta_i];
                mode2d_pipe[pe_seq_i][meta_i+1] <= mode2d_pipe[pe_seq_i][meta_i];
                component_pipe[pe_seq_i][meta_i+1] <= component_pipe[pe_seq_i][meta_i];
                split_pipe[pe_seq_i][meta_i+1] <= split_pipe[pe_seq_i][meta_i];
            end

            out_valid_q[pe_seq_i] <= 1'b0;
            second_pending_q[pe_seq_i] <= (second_pending_q[pe_seq_i]!=0) ? second_pending_q[pe_seq_i]-1'b1 : 2'd0;
            if (((ENABLE_WINOGRAD_F23 != 0) || (ENABLE_DUAL_POSITION != 0)) && second_pending_q[pe_seq_i]) begin
                out_valid_q[pe_seq_i] <= 1'b1;
                out_pos_q[pe_seq_i] <= second_pos_q[pe_seq_i];
                out_acc_q[pe_seq_i] <= second_acc_q[pe_seq_i];
                second_acc_q[pe_seq_i] <= third_acc_q[pe_seq_i];
                third_acc_q[pe_seq_i] <= fourth_acc_q[pe_seq_i];
                fourth_acc_q[pe_seq_i] <= tail_q[pe_seq_i][0];
                for (int o=0;o<3;o++) tail_q[pe_seq_i][o] <= tail_q[pe_seq_i][o+1];
                second_pos_q[pe_seq_i] <= second_pos_q[pe_seq_i]+1'b1;
            end
            if (valid_pipe[pe_seq_i][TREE_LEVELS]) begin
                main_acc[pe_seq_i] <= main_sum[pe_seq_i];
                if (pair_pipe[pe_seq_i][TREE_LEVELS])
                    for (int o=0;o<4;o++) prior_acc[pe_seq_i][o] <= prior_sum[pe_seq_i][o];
                if (mode2d_pipe[pe_seq_i][TREE_LEVELS]) begin
                    win_acc2[pe_seq_i]<=win_sum2[pe_seq_i];
                    win_acc3[pe_seq_i]<=win_sum3[pe_seq_i];
                end
                if ((ENABLE_DUAL_POSITION != 0) && dual_pipe[pe_seq_i][TREE_LEVELS]) begin
                    win_acc1[pe_seq_i] <= win_sum1[pe_seq_i];
                    if (last_pipe[pe_seq_i][TREE_LEVELS]) begin
                        out_valid_q[pe_seq_i] <= 1'b1;
                        out_pos_q[pe_seq_i] <= pos_pipe[pe_seq_i][TREE_LEVELS];
                        out_acc_q[pe_seq_i] <= BW_ACC'(main_sum[pe_seq_i]);
                        second_pending_q[pe_seq_i] <= 2'd1;
                        second_pos_q[pe_seq_i] <= pos_pipe[pe_seq_i][TREE_LEVELS] + 1'b1;
                        second_acc_q[pe_seq_i] <= BW_ACC'(win_sum1[pe_seq_i]);
                    end
                end else if ((ENABLE_WINOGRAD_F23 != 0) && win_pipe[pe_seq_i][TREE_LEVELS]) begin
                    win_acc1[pe_seq_i] <= win_sum1[pe_seq_i];
                    if (last_pipe[pe_seq_i][TREE_LEVELS]) begin
                        out_valid_q[pe_seq_i] <= 1'b1;
                        out_pos_q[pe_seq_i] <= pos_pipe[pe_seq_i][TREE_LEVELS];
                        out_acc_q[pe_seq_i] <= BW_ACC'(main_sum[pe_seq_i] >>> 1);
                        second_pending_q[pe_seq_i] <= 1'b1;
                        second_pos_q[pe_seq_i] <= pos_pipe[pe_seq_i][TREE_LEVELS] + 1'b1;
                        second_acc_q[pe_seq_i] <= BW_ACC'(win_sum1[pe_seq_i] >>> 1);
                        if (mode2d_pipe[pe_seq_i][TREE_LEVELS]) begin
                            out_acc_q[pe_seq_i] <= BW_ACC'(main_sum[pe_seq_i] >>> 2);
                            second_pending_q[pe_seq_i] <= 2'd3;
                            second_acc_q[pe_seq_i] <= BW_ACC'(win_sum1[pe_seq_i] >>> 2);
                            third_acc_q[pe_seq_i] <= BW_ACC'(win_sum2[pe_seq_i] >>> 2);
                            fourth_acc_q[pe_seq_i] <= BW_ACC'(win_sum3[pe_seq_i] >>> 2);
                            if (pair_pipe[pe_seq_i][TREE_LEVELS]) begin
                                // Retire the saved tile before the current tile.
                                second_pending_q[pe_seq_i] <= 3'd7;
                                out_pos_q[pe_seq_i] <= pos_pipe[pe_seq_i][TREE_LEVELS] - POS_W'(4);
                                second_pos_q[pe_seq_i] <= pos_pipe[pe_seq_i][TREE_LEVELS] - POS_W'(3);
                                out_acc_q[pe_seq_i] <= BW_ACC'(prior_sum[pe_seq_i][0] >>> 2);
                                second_acc_q[pe_seq_i] <= BW_ACC'(prior_sum[pe_seq_i][1] >>> 2);
                                third_acc_q[pe_seq_i] <= BW_ACC'(prior_sum[pe_seq_i][2] >>> 2);
                                fourth_acc_q[pe_seq_i] <= BW_ACC'(prior_sum[pe_seq_i][3] >>> 2);
                                tail_q[pe_seq_i][0] <= BW_ACC'(main_sum[pe_seq_i] >>> 2);
                                tail_q[pe_seq_i][1] <= BW_ACC'(win_sum1[pe_seq_i] >>> 2);
                                tail_q[pe_seq_i][2] <= BW_ACC'(win_sum2[pe_seq_i] >>> 2);
                                tail_q[pe_seq_i][3] <= BW_ACC'(win_sum3[pe_seq_i] >>> 2);
                            end
                        end
                    end
                end else begin
                    if (last_pipe[pe_seq_i][TREE_LEVELS]) begin
                    out_valid_q[pe_seq_i] <= 1'b1;
                    out_pos_q[pe_seq_i] <=
                        pos_pipe[pe_seq_i][TREE_LEVELS];
                    out_acc_q[pe_seq_i] <= BW_ACC'(main_sum[pe_seq_i]);
                    end
                end
            end
        end

        // First initializes every live accumulator from the current
        // bias. Flush only occupancy, never distribute clear across the
        // wide accumulator and serializer payload banks.
        if (!rst_n || clear) begin
            issue_valid_q <= '0;
            out_valid_q <= '0;
            for (pe_seq_i = 0; pe_seq_i < PE_COUNT; pe_seq_i++) begin
                valid_pipe[pe_seq_i] <= '0;
                second_pending_q[pe_seq_i] <= '0;
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic [PE_COUNT-1:0] issue_position_open_q;
    logic [POS_W-1:0] issue_position_q [0:PE_COUNT-1];
    logic issue_position_depthwise_q [0:PE_COUNT-1];
    logic issue_position_win_q [0:PE_COUNT-1];

    initial begin
        if (PE_COUNT < 1)
            $fatal(1, "v5_spike_replay_pe_cluster: PE_COUNT must be >= 1");
        if (LANES < 1)
            $fatal(1, "v5_spike_replay_pe_cluster: LANES must be >= 1");
        if (BROADCAST_GROUP_SIZE < 1)
            $fatal(1,
                "v5_spike_replay_pe_cluster: BROADCAST_GROUP_SIZE must be >= 1");
        if ((INTERNAL_ACC_W > BW_ACC) || (INTERNAL_ACC_W < TREE_W))
            $fatal(1, "PE_INTERNAL_ACC_WIDTH_INVALID");
        if (BW_ACC < TREE_W)
            $fatal(1,
                "v5_spike_replay_pe_cluster: BW_ACC too narrow for exact lane sum");
        if ((ENABLE_WINOGRAD_F23 != 0) && (ENABLE_WINOGRAD_F23 != 1))
            $fatal(1, "F23_BAD_ENABLE_PARAMETER");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            issue_position_open_q <= '0;
            for (pe_assert_i = 0; pe_assert_i < PE_COUNT;
                 pe_assert_i = pe_assert_i + 1) begin
                issue_position_q[pe_assert_i] <= '0;
                issue_position_depthwise_q[pe_assert_i] <= 1'b0;
                issue_position_win_q[pe_assert_i] <= 1'b0;
            end
        end else if (in_valid) begin
            for (pe_assert_i = 0; pe_assert_i < PE_COUNT;
                 pe_assert_i = pe_assert_i + 1) begin
                // Once a PE opens a position, every subsequent global-valid
                // issue through its last group must include that PE.  Only a
                // global in_valid bubble may pause all open positions; a
                // local mask hole would silently drop one replay group.
                if (issue_position_open_q[pe_assert_i] &&
                    !in_pe_mask[pe_assert_i])
                    $fatal(1,
                        "v5_spike_replay_pe_cluster: mask hole inside position pe=%0d",
                        pe_assert_i);
                if (in_pe_mask[pe_assert_i]) begin
                    if ((ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23) begin
                        if (in_depthwise || in_pos[pe_assert_i*POS_W] ||
                            (in_winograd_2d && in_pos[pe_assert_i*POS_W+1]) ||
                            (in_first[pe_assert_i] && in_winograd_component[3:0] != 0) ||
                            (in_last[pe_assert_i] && (in_winograd_component[4] ||
                             in_winograd_component[3:0] != (in_winograd_2d ? (in_winograd_split_c16 ? 14 : 15) :
                             (((ENABLE_F23_EXACT_EXTENSION != 0) &&
                               in_winograd_split_c16) ? 2 : 3)))))
                            $fatal(1, "F23_BAD_ISSUE_METADATA");
                        for (lane_assert_i = 0; lane_assert_i < LANES; lane_assert_i = lane_assert_i + 1)
                            if (in_lane_valid[pe_assert_i*LANES+lane_assert_i] &&
                                (in_winograd_2d ?
                                 (($signed(in_winograd_spike[lane_assert_i*6+:6]) < -8) ||
                                  ($signed(in_winograd_spike[lane_assert_i*6+:6]) > 16)) :
                                 (($signed(in_winograd_spike[lane_assert_i*6+:6]) < -4) ||
                                  ($signed(in_winograd_spike[lane_assert_i*6+:6]) > 8))))
                                $fatal(1, "F23_INPUT_RANGE");
                    end
                    if (in_depthwise) begin
                        if (LANES < DW_TAPS_PER_PE)
                            $fatal(1,
                                "v5_spike_replay_pe_cluster: depthwise mode requires LANES >= DW_TAPS_PER_PE");
                        for (lane_assert_i = DW_TAPS_PER_PE;
                             lane_assert_i < LANES;
                             lane_assert_i = lane_assert_i + 1) begin
                            if (in_lane_valid[pe_assert_i*LANES +
                                              lane_assert_i])
                                $fatal(1,
                                    "v5_spike_replay_pe_cluster: depthwise lane_valid outside private-tap lanes pe=%0d lane=%0d",
                                    pe_assert_i, lane_assert_i);
                        end
                    end
                    if ((INTERNAL_ACC_W < BW_ACC) && in_first[pe_assert_i] &&
                        ($signed(in_bias[pe_assert_i*BW_ACC+:BW_ACC]) !=
                         BW_ACC'($signed(in_bias[pe_assert_i*BW_ACC+:INTERNAL_ACC_W]))))
                        $fatal(1, "PE_BIAS_OUTSIDE_PROVEN_INTERVAL");
                    if (in_first[pe_assert_i] &&
                        issue_position_open_q[pe_assert_i])
                        $fatal(1,
                            "v5_spike_replay_pe_cluster: nested first pe=%0d",
                            pe_assert_i);
                    if (!in_first[pe_assert_i] &&
                        !issue_position_open_q[pe_assert_i])
                        $fatal(1,
                            "v5_spike_replay_pe_cluster: missing first pe=%0d",
                            pe_assert_i);
                    if (!in_first[pe_assert_i] &&
                        (in_pos[pe_assert_i*POS_W +: POS_W] !=
                         issue_position_q[pe_assert_i]))
                        $fatal(1,
                            "v5_spike_replay_pe_cluster: position changed pe=%0d",
                            pe_assert_i);
                    if (!in_first[pe_assert_i] &&
                        (in_depthwise !=
                         issue_position_depthwise_q[pe_assert_i]))
                        $fatal(1,
                            "v5_spike_replay_pe_cluster: mode changed inside position pe=%0d",
                            pe_assert_i);
                    if ((ENABLE_WINOGRAD_F23 != 0) && !in_first[pe_assert_i] &&
                        (in_winograd_f23 != issue_position_win_q[pe_assert_i]))
                        $fatal(1, "F23_MODE_CHANGED_IN_PAIR");
                    if (in_first[pe_assert_i]) begin
                        issue_position_q[pe_assert_i] <=
                            in_pos[pe_assert_i*POS_W +: POS_W];
                        issue_position_depthwise_q[pe_assert_i] <=
                            in_depthwise;
                        issue_position_win_q[pe_assert_i] <=
                            (ENABLE_WINOGRAD_F23 != 0) && in_winograd_f23;
                    end
                    issue_position_open_q[pe_assert_i] <=
                        !in_last[pe_assert_i];
                end
            end
        end
    end
    always_ff @(posedge clk) begin
        if (rst_n && !clear && ((ENABLE_WINOGRAD_F23 != 0) || (ENABLE_DUAL_POSITION != 0))) begin
            for (integer p = 0; p < PE_COUNT; p = p + 1) begin
                if (valid_pipe[p][TREE_LEVELS] && last_pipe[p][TREE_LEVELS]) begin
                    if (pair_pipe[p][TREE_LEVELS])
                        for (int o=0;o<4;o++)
                            if (prior_sum[p][o][1:0] != 0) $fatal(1,"F23_PRIOR_TILE_NOT_DIVISIBLE_BY_FOUR");
                    if (second_pending_q[p]) $fatal(1, "F23_RESULT_SERIALIZER_COLLISION");
                    if (win_pipe[p][TREE_LEVELS] && (main_sum[p][0] || win_sum1[p][0]))
                        $fatal(1, "F23_INVERSE_NOT_EXACTLY_DIVISIBLE_BY_TWO");
                end
            end
        end
    end
    // synthesis translate_on
`endif

`ifdef V5_SIM_ASSERTS
    // The optimization relies on architectural broadcast, never on equality
    // observed only in one test image. Tail PE validity is a separate token.
    always @(posedge clk) begin
        if(rst_n && !clear && in_valid && ENABLE_SHARED_LANE_MASK && !in_depthwise)
            for(integer p=0;p<PE_COUNT;p=p+1)
                if(in_pe_mask[p] &&
                   in_lane_valid[p*LANES+:LANES] !==
                   in_lane_valid[(p/BROADCAST_GROUP_SIZE)*BROADCAST_GROUP_SIZE*LANES+:LANES])
                    $fatal(1,"SHARED_LANE_MASK_CONTRACT p=%0d",p);
    end
`endif
endmodule

// 26101304: exact, registered DSP leaf. Complement correction remains in the tree.
module v8_zcu102_registered_raw_product_dsp #(parameter integer IN_W=12, OUT_W=16)(
    input logic clk,
    input logic signed [IN_W-1:0] weight,
    input logic [5:0] code,
    output logic signed [OUT_W-1:0] value
);
    wire [5:0] control=code^6'b101000;
    logic signed [6:0] a_factor,b_factor,factor;
    always_comb begin
        case(control[1:0])
            0:a_factor=7'sd2;
            1:a_factor=7'sd4;
            2:a_factor=7'sd8;
            default:a_factor=7'sd16;
        endcase
        case(control[3:2])
            0:b_factor=7'sd0;
            1:b_factor=7'sd1;
            2:b_factor=7'sd2;
            default:b_factor=7'sd4;
        endcase
        // 26101801: exact six-input factor decode, one LUT level per bit.
        // The default preserves four-state simulation behavior for X/Z codes.
        case (control)
            6'd0: factor=7'sd2;
            6'd1: factor=7'sd4;
            6'd2: factor=7'sd8;
            6'd3: factor=7'sd16;
            6'd4: factor=7'sd3;
            6'd5: factor=7'sd5;
            6'd6: factor=7'sd9;
            6'd7: factor=7'sd17;
            6'd8: factor=7'sd4;
            6'd9: factor=7'sd6;
            6'd10: factor=7'sd10;
            6'd11: factor=7'sd18;
            6'd12: factor=7'sd6;
            6'd13: factor=7'sd8;
            6'd14: factor=7'sd12;
            6'd15: factor=7'sd20;
            6'd16: factor=-7'sd2;
            6'd17: factor=-7'sd4;
            6'd18: factor=-7'sd8;
            6'd19: factor=-7'sd16;
            6'd20: factor=-7'sd1;
            6'd21: factor=-7'sd3;
            6'd22: factor=-7'sd7;
            6'd23: factor=-7'sd15;
            6'd24: factor=7'sd0;
            6'd25: factor=-7'sd2;
            6'd26: factor=-7'sd6;
            6'd27: factor=-7'sd14;
            6'd28: factor=7'sd2;
            6'd29: factor=7'sd0;
            6'd30: factor=-7'sd4;
            6'd31: factor=-7'sd12;
            6'd32: factor=7'sd2;
            6'd33: factor=7'sd4;
            6'd34: factor=7'sd8;
            6'd35: factor=7'sd16;
            6'd36: factor=7'sd1;
            6'd37: factor=7'sd3;
            6'd38: factor=7'sd7;
            6'd39: factor=7'sd15;
            6'd40: factor=7'sd0;
            6'd41: factor=7'sd2;
            6'd42: factor=7'sd6;
            6'd43: factor=7'sd14;
            6'd44: factor=-7'sd2;
            6'd45: factor=7'sd0;
            6'd46: factor=7'sd4;
            6'd47: factor=7'sd12;
            6'd48: factor=-7'sd2;
            6'd49: factor=-7'sd4;
            6'd50: factor=-7'sd8;
            6'd51: factor=-7'sd16;
            6'd52: factor=-7'sd3;
            6'd53: factor=-7'sd5;
            6'd54: factor=-7'sd9;
            6'd55: factor=-7'sd17;
            6'd56: factor=-7'sd4;
            6'd57: factor=-7'sd6;
            6'd58: factor=-7'sd10;
            6'd59: factor=-7'sd18;
            6'd60: factor=-7'sd6;
            6'd61: factor=-7'sd8;
            6'd62: factor=-7'sd12;
            6'd63: factor=-7'sd20;
            default: factor=(control[4] ? -a_factor : a_factor)+
                            (control[5] ? -b_factor : b_factor);
        endcase
    end
    wire signed [2:0] correction=-$signed({2'b0,control[4]})-
                                 $signed({2'b0,control[5]});
    (* use_dsp="yes" *) logic signed [IN_W+7:0] result;
    always_comb result=weight*factor+correction;
    always_ff @(posedge clk) value<=OUT_W'(result);
endmodule


// A decoded issue reaches the DSP directly, without a code LUT or subtractor
// between the issue registers and the multiply/add. One product clock, as in
// v8_zcu102_registered_raw_product_dsp; no reset on unqualified payload.
module v8_zcu102_registered_predecoded_product_dsp #(
    parameter integer IN_W=12, OUT_W=16,
    parameter bit ENABLE_DUAL_ODD = 1'b0
)(
    input logic clk,
    input logic ce = 1'b1,
    input logic signed [IN_W-1:0] weight,
    input logic signed [6:0] factor,
    input logic signed [3:0] odd_factor = 4'sd0,
    input logic signed [2:0] correction,
    output logic signed [OUT_W-1:0] value,
    output logic signed [12:0] odd_raw,
    output logic odd_borrow
);
    generate
        if (ENABLE_DUAL_ODD) begin : g_dual_dsp
            wire signed [26:0] dsp_a = $signed({{7{odd_factor[3]}}, odd_factor, {9{factor[6]}}, factor});
            (* use_dsp="yes" *) logic signed [IN_W+26:0] result;
            (* use_dsp="yes" *) logic signed [28:0] p_q;
            always_comb result = weight * dsp_a + correction;
            always_ff @(posedge clk) if (ce) p_q <= result[28:0];
            assign value      = p_q[OUT_W-1:0];
            assign odd_raw    = $signed(p_q[28:16]);
            assign odd_borrow = p_q[15];
        end else begin : g_std_dsp
            (* use_dsp="yes" *) logic signed [IN_W+7:0] result;
            always_comb result = weight * factor + correction;
            always_ff @(posedge clk) if (ce) value <= OUT_W'(result);
            assign odd_raw    = '0;
            assign odd_borrow = 1'b0;
        end
    endgenerate
endmodule
