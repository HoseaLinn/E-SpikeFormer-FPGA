`timescale 1ns/1ps
// Exact adjacent-plane XOR transport, unchanged external binary format.
// Header, literal capture and XOR reconstruction are separate stages.
// Literal capture and reconstruction stay registered; next-header parsing
// overlaps emission. With available words, records start every two clocks.
// A restore record (12'hB3C) may precede a weight record (12'hB2C). Its two low planes give, per lane,
// the signed multiple of 1024 that the 10-bit weight has lost. It is not counted as a weight record.
module v8_zcu102_bitplane_decoder #(
    parameter integer RECORD_COUNT_W=12, OUTPUT_COPIES=0
)(
    input logic clk,rst_n,clear,start,
    input logic [RECORD_COUNT_W-1:0] record_count,
    input logic s_valid,output wire s_ready,
    input logic [63:0] s_data,input logic s_last,
    output logic m_valid,input logic m_ready,
    output logic [319:0] m_record,output logic m_last,
    output logic m_restore,
    output wire [((OUTPUT_COPIES>0)?OUTPUT_COPIES:1)*320-1:0] m_record_copies,
    output wire busy,fault,output logic done,
    output logic [31:0] input_beats,output_records
);
    localparam logic [1:0] HEADER=0,LITERALS=1,EMIT=2,WAIT_OUTPUT=3;
    logic [1:0] state_q;
    logic active_q,input_last_q,fault_q;
    logic [31:0] ring[0:15];
    // Owned FIFO words carry precomputed format certificates. Payload,
    // pointer/count ownership, emission latency and binary format are unchanged.
    logic [15:0] ring_header_legal,ring_is_zero;
    function automatic logic word_header_legal(input logic [31:0] word);
        logic legal;
        begin
            legal=(word[31:25]==7'h59)&&(word[23:20]==4'hc);
            for(integer b=0;b<10;b++)
                if(word[b*2+:2]==2'b11)legal=1'b0;
            word_header_legal=legal;
        end
    endfunction
    logic [3:0] wr_q,rd_q,literal_addr[0:9],literal_count;
    logic [4:0] count_q;
    logic [19:0] codes_q;
    logic restore_q; // the record in flight is a restore record
    logic [319:0] xor_planes_q,decoded_record;
    logic [RECORD_COUNT_W-1:0] remaining_q;
    wire [31:0] head_word=ring[rd_q];
    logic header_ok;
    wire input_fire=s_valid&&s_ready;
    wire output_fire=m_valid&&m_ready;
    wire literal_fire=active_q&&!fault_q&&state_q==LITERALS&&count_q>={1'b0,literal_count};
    wire final_shape_ok=input_last_q&&(count_q==0||(count_q==1&&ring_is_zero[rd_q]));
    wire emit_fire=active_q&&!fault_q&&state_q==EMIT&&(!m_valid||m_ready)&&(restore_q||remaining_q!=1||final_shape_ok);
    wire header_window=(state_q==HEADER)||(emit_fire&&(restore_q||remaining_q>1));
    wire header_fire=active_q&&!fault_q&&header_window&&count_q!=0&&header_ok;
    wire [3:0] consume_words=header_fire?4'd1:literal_fire?literal_count:4'd0;
    assign busy=active_q||m_valid;
    assign fault=fault_q;
    assign s_ready=rst_n&&!clear&&!start&&active_q&&!fault_q&&!input_last_q&&state_q!=WAIT_OUTPUT&&count_q<=14;
    always_comb begin
        header_ok=ring_header_legal[rd_q];
        decoded_record='0;
        for(integer l=0;l<32;l++)begin
            decoded_record[l*10+9]=xor_planes_q[9*32+l];
            for(integer b=8;b>=0;b--)decoded_record[l*10+b]=xor_planes_q[b*32+l]^decoded_record[l*10+b+1];
        end
    end
    // Replicate the existing EMIT register edge, not a new downstream stage.
    // Every destination copy has exactly the canonical output's reset, start,
    // backpressure and acceptance semantics; only placement locality differs.
    generate if(OUTPUT_COPIES>0)begin:g_local_outputs
        for(genvar copy_index=0;copy_index<OUTPUT_COPIES;copy_index++)begin:g_record_replica
            (* keep="true",dont_touch="true",equivalent_register_removal="no",shreg_extract="no" *)
            logic [319:0] record_q;
            always_ff @(posedge clk)begin
                // 26101927: payload only. record_q is observed exclusively through
                // the m_record* ports while m_valid is high, and m_valid still
                // clears in the clear cycle, so a stale record is never visible.
                // Dropping this reset removes OUTPUT_COPIES*320 synchronous-reset
                // loads from the shared clear cone that forced the global buffer.
                if(!start&&emit_fire)record_q<=decoded_record;
            end
            assign m_record_copies[copy_index*320+:320]=record_q;
`ifdef V5_SIM_ASSERTS
            always_ff @(posedge clk)if(rst_n&&!clear)
                if(record_q!==m_record)$fatal(1,"ZCU_BPC_LOCAL_COPY_EDGE_MISMATCH copy=%0d",copy_index);
`endif
        end
    end else begin:g_no_local_outputs
        assign m_record_copies='0;
    end endgenerate
    // The write pointer advances in pairs. With two free words its targets
    // are disjoint from the owned span [rd_q, rd_q + count_q). Capture
    // into these unowned words using only local registers. Only input_fire
    // publishes the pair and advances wr_q. A stalled or cancelled transfer
    // thus has no visible effect, even across ring wrap.
    wire pair_writable = active_q && !input_last_q && !fault_q && count_q<=14;
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (rst_n && !clear && !start && active_q) begin
        assert (count_q<=16 && wr_q[0]==0 && (rd_q+count_q[3:0])==wr_q)
            else $fatal(1,"decoder ring ownership mismatch");
        assert (!input_fire || pair_writable);
    end
`endif
    always_ff @(posedge clk)if(pair_writable)begin
        ring[wr_q]<=s_data[31:0];ring[wr_q+4'd1]<=s_data[63:32];
        ring_header_legal[wr_q]<=word_header_legal(s_data[31:0]);
        ring_header_legal[wr_q+4'd1]<=word_header_legal(s_data[63:32]);
        ring_is_zero[wr_q]<=(s_data[31:0]==32'd0);
        ring_is_zero[wr_q+4'd1]<=(s_data[63:32]==32'd0);
    end
    // Match the replica edge even when clear cancels an EMIT. The
    // cancelled payload remains invalid. No reset/clear fanout on data.
    always_ff @(posedge clk) if (!start && emit_fire) m_record<=decoded_record;
    always_ff @(posedge clk)begin
        done<=0;
        if(!rst_n||clear)begin
            state_q<=HEADER;active_q<=0;input_last_q<=0;fault_q<=0;
            wr_q<=0;rd_q<=0;count_q<=0;remaining_q<=0;
            // 26101927: codes_q/literal_count keep their reset (protocol adjacent).
            // xor_planes_q and m_record are pure payload, gated by m_valid, and are
            // no longer reset. m_record and the g_record_replica copies remain in
            // lockstep because neither side is cleared any more.
            codes_q<=0;literal_count<=0;restore_q<=0;m_restore<=0;
            m_valid<=0;m_last<=0;input_beats<=0;output_records<=0;
        end else if(start)begin
            state_q<=HEADER;active_q<=1;input_last_q<=0;fault_q<=busy||record_count==0;
            wr_q<=0;rd_q<=0;count_q<=0;remaining_q<=record_count;
            m_valid<=0;m_last<=0;input_beats<=0;output_records<=0;
        end else begin
            count_q<=count_q-{1'b0,consume_words}+(input_fire?5'd2:5'd0);
            rd_q<=rd_q+consume_words;
            if(input_fire)begin
                wr_q<=wr_q+4'd2;input_beats<=input_beats+1'b1;
                if(s_last)input_last_q<=1;
            end
            if(output_fire)begin
                m_valid<=0;output_records<=output_records+1'b1;
                if(m_last)begin active_q<=0;done<=1;end
            end
            if(header_fire)begin:parse_header
                integer literals;
                literals=0;
                for(integer b=0;b<10;b++)begin
                    literal_addr[b]<=rd_q+4'd1+4'(literals);
                    if(head_word[b*2+:2]==2)literals=literals+1;
                end
                codes_q<=head_word[19:0];literal_count<=4'(literals);state_q<=LITERALS;
                restore_q<=head_word[24];
            end
            if(literal_fire)begin
                for(integer b=0;b<10;b++)begin
                    case(codes_q[b*2+:2])
                        0:xor_planes_q[b*32+:32]<=0;
                        1:xor_planes_q[b*32+:32]<=32'hffffffff;
                        default:xor_planes_q[b*32+:32]<=ring[literal_addr[b]];
                    endcase
                end
                state_q<=EMIT;
            end
            if(emit_fire)begin
                m_valid<=1;m_last<=!restore_q&&remaining_q==1;m_restore<=restore_q;
                remaining_q<=remaining_q-RECORD_COUNT_W'(!restore_q);
                state_q<=(!restore_q&&remaining_q==1)?WAIT_OUTPUT:(header_fire?LITERALS:HEADER);
            end
            if(active_q&&!fault_q)begin
                if(state_q==HEADER&&((count_q!=0&&!header_ok)||(count_q==0&&input_last_q)))fault_q<=1;
                if(state_q==LITERALS&&input_last_q&&count_q<{1'b0,literal_count})fault_q<=1;
                if(state_q==EMIT&&!restore_q&&remaining_q==1&&input_last_q&&!final_shape_ok)fault_q<=1;
            end
        end
    end
`ifdef V5_SIM_ASSERTS
    assert property(@(posedge clk)disable iff(!rst_n||clear||start)
        m_valid&&!m_ready |=> m_valid&&$stable({m_record,m_last,m_restore}))else $fatal(1,"ZCU_BPC_STALL");
    always_ff @(posedge clk)if(rst_n&&!clear&&!start)begin
        if(count_q>16||consume_words>count_q)$fatal(1,"ZCU_BPC_RING_BOUNDS");
        if(count_q!=0)begin
            if(header_ok!==word_header_legal(head_word))$fatal(1,"ZCU_BPC_HEADER_CERTIFICATE");
            if(ring_is_zero[rd_q]!==(head_word==32'd0))$fatal(1,"ZCU_BPC_PADDING_CERTIFICATE");
        end
        if(emit_fire&&remaining_q==0)$fatal(1,"ZCU_BPC_RECORD_UNDERFLOW");
    end
`endif
endmodule
