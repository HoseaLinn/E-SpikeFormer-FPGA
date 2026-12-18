`timescale 1ns/1ps

// Private TF transport decoder: exact EBPC adjacent-plane XOR format.
// An eight-word ring replaces the wide variable barrel-shift reservoir.
// Decode two planes per cycle while another weight tile is computing.
module v8_tf_compact_bitplane_decoder #(
    parameter integer RECORD_COUNT_W = 12
)(
    input logic clk, rst_n, clear, start,
    input logic [RECORD_COUNT_W-1:0] record_count,
    input logic s_valid,
    output logic s_ready,
    input logic [63:0] s_data,
    input logic s_last,
    output logic m_valid,
    input logic m_ready,
    output logic [319:0] m_record,
    output logic m_last,
    output logic busy, done, fault,
    output logic [31:0] input_beats, output_records
);
    localparam logic [1:0] HEADER=0, PAIRS=1, EMIT=2, WAIT_OUTPUT=3;
    logic [1:0] state_q;
    logic active_q, input_last_q, fault_q;
    logic [63:0] ring_q [0:3];
    logic [1:0] wr_q;
    logic [2:0] rd_q;
    logic [3:0] count_q;
    logic [RECORD_COUNT_W-1:0] remaining_q;
    logic [19:0] codes_q;
    logic [2:0] pair_q;
    logic [319:0] xor_planes_q;
    logic [319:0] decoded_record;
    wire [1:0] next_read_bank = rd_q[2:1]+2'd1;
    wire [63:0] read_pair = rd_q[0] ?
        {ring_q[next_read_bank][31:0],ring_q[rd_q[2:1]][63:32]} :
        ring_q[rd_q[2:1]];
    wire [1:0] literal_count = {1'b0,(codes_q[1:0]==2'd2)} +
                                      {1'b0,(codes_q[3:2]==2'd2)};
    wire [31:0] plane0 = codes_q[1:0]==0 ? 32'b0 :
                              codes_q[1:0]==1 ? 32'hffffffff : read_pair[31:0];
    wire [31:0] plane1 = codes_q[3:2]==0 ? 32'b0 :
                              codes_q[3:2]==1 ? 32'hffffffff :
                              codes_q[1:0]==2 ? read_pair[63:32] : read_pair[31:0];
    logic header_ok;
    logic [1:0] consume_words;
    wire header_fire = active_q && !fault_q && state_q==HEADER && count_q!=0 && header_ok;
    wire pair_fire = active_q && !fault_q && state_q==PAIRS && count_q>={2'b0,literal_count};
    wire final_shape_ok = input_last_q &&
        (count_q==0 || (count_q==1 && read_pair[31:0]==0));
    wire emit_fire = active_q && !fault_q && state_q==EMIT &&
        (!m_valid || m_ready) && (remaining_q!=1 || final_shape_ok);
    wire input_fire = s_valid && s_ready;
    wire output_fire = m_valid && m_ready;

    assign busy = active_q || m_valid;
    assign fault = fault_q;
    assign s_ready = rst_n && !clear && !start && active_q && !fault_q &&
        !input_last_q && state_q!=WAIT_OUTPUT && count_q<=6;

    always_comb begin
        header_ok = read_pair[31:20]==12'hb2c;
        for (integer b=0;b<10;b++)
            if (read_pair[b*2+:2]==3) header_ok=0;
        consume_words = header_fire ? 2'd1 : pair_fire ? literal_count : 2'd0;
        decoded_record='0;
        for (integer lane=0;lane<32;lane++) begin
            decoded_record[lane*10+9]=xor_planes_q[9*32+lane];
            for (integer b=8;b>=0;b--)
                decoded_record[lane*10+b]=xor_planes_q[b*32+lane]^decoded_record[lane*10+b+1];
        end
    end

    always_ff @(posedge clk) begin
        if (input_fire) ring_q[wr_q] <= s_data;
    end
    always_ff @(posedge clk) begin
        done<=0;
        if (!rst_n || clear) begin
            state_q<=HEADER; active_q<=0; input_last_q<=0; fault_q<=0;
            wr_q<=0; rd_q<=0; count_q<=0; remaining_q<=0;
            codes_q<=0; pair_q<=0; xor_planes_q<=0;
            m_valid<=0; m_record<=0; m_last<=0;
            input_beats<=0; output_records<=0;
        end else if (start) begin
            state_q<=HEADER; active_q<=1; input_last_q<=0;
            fault_q<=busy || record_count==0;
            wr_q<=0; rd_q<=0; count_q<=0; remaining_q<=record_count;
            codes_q<=0; pair_q<=0;
            m_valid<=0; m_last<=0; input_beats<=0; output_records<=0;
        end else begin
            count_q<=count_q-{2'b0,consume_words}+(input_fire?4'd2:4'd0);
            rd_q<=rd_q+{1'b0,consume_words};
            if (input_fire) begin
                wr_q<=wr_q+1'b1; input_beats<=input_beats+1'b1;
                if (s_last) input_last_q<=1;
            end
            if (output_fire) begin
                m_valid<=0; output_records<=output_records+1'b1;
                if (m_last) begin active_q<=0; done<=1; end
            end
            if (header_fire) begin
                codes_q<=read_pair[19:0]; pair_q<=0; state_q<=PAIRS;
            end
            if (pair_fire) begin
                xor_planes_q<={plane1,plane0,xor_planes_q[319:64]};
                codes_q<={4'b0,codes_q[19:4]}; pair_q<=pair_q+1'b1;
                if (pair_q==4) state_q<=EMIT;
            end
            if (emit_fire) begin
                m_record<=decoded_record; m_valid<=1; m_last<=remaining_q==1;
                remaining_q<=remaining_q-1'b1;
                state_q<=remaining_q==1 ? WAIT_OUTPUT : HEADER;
            end
            if (active_q && !fault_q) begin
                if (state_q==HEADER && ((count_q!=0 && !header_ok) ||
                    (count_q==0 && input_last_q))) fault_q<=1;
                if (state_q==PAIRS && input_last_q && count_q<{2'b0,literal_count}) fault_q<=1;
                if (state_q==EMIT && remaining_q==1 && input_last_q && !final_shape_ok) fault_q<=1;
            end
        end
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    assert property (@(posedge clk) disable iff (!rst_n || clear || start)
        m_valid && !m_ready |=> m_valid && $stable({m_record,m_last}))
        else $fatal(1,"G6_BPC_OUTPUT_CHANGED_WHILE_STALLED");
    always @(posedge clk) if (rst_n && !clear && !start) begin
        if (count_q>8) $fatal(1,"G6_BPC_RING_OVERFLOW");
        if (consume_words>count_q) $fatal(1,"G6_BPC_RING_UNDERFLOW");
        if (emit_fire && remaining_q==0) $fatal(1,"G6_BPC_RECORD_UNDERFLOW");
    end
    // synthesis translate_on
`endif
endmodule
