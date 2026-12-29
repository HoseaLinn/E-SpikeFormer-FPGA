`timescale 1ns/1ps
// Command-level immutable encoded-weight cache. Clear aborts incomplete work;
// hard reset invalidates completed entries before accepting another command.
// Research proposal:72-bit BRAM gearbox. Interface bases are physical72-bit rows.
// Nine64-bit encoded words occupy eight72-bit rows; weight bytes stay exact.
// Numerical and physical acceptance are separate.
module v8_zcu102_encoded_tile_cache #(
    parameter integer AXI_ADDR_W=32,COUNT_W=16,MAX_BURST_BEATS=16,
    parameter integer MAX_OUTSTANDING_BURSTS=8,BANK_ADDR_W=16,ROW_W=12,
    SUBBANK_BITS=5,REGION_SELECT_BITS=3,
    TOTAL_BANKS=3*(1<<SUBBANK_BITS),DISTRIBUTED_BANKS_PER_REGION=0,
    parameter logic [31:0] DISTRIBUTED_REGION_MASK=32'h00000555
)(
    input logic clk,rst_n,clear,
    input tri0 invalidate,
    input logic cmd_valid,output wire cmd_ready,
    input logic [63:0] cmd_addr,input logic [COUNT_W-1:0] cmd_beats,
    input logic cache_eligible,input logic [ROW_W-1:0] cache_row,
    input logic [BANK_ADDR_W+1:0] cache_word_base,
    output wire beat_valid,input logic beat_ready,
    output wire [63:0] beat_data,output wire beat_last,
    output wire [COUNT_W-1:0] beat_index,output wire beat_error,
    output wire busy,fault,output wire done,
    output wire [63:0] commands_accepted,bursts_issued,beats_forwarded,
    output wire [63:0] output_backpressure_cycles,descriptor_plan_cycles,
    output logic [63:0] cache_hits,cache_misses,cache_bytes,
    output wire [AXI_ADDR_W-1:0] m_axi_araddr,output wire [7:0] m_axi_arlen,
    output wire [2:0] m_axi_arsize,output wire [1:0] m_axi_arburst,
    output wire m_axi_arvalid,input logic m_axi_arready,
    input logic [63:0] m_axi_rdata,input logic [1:0] m_axi_rresp,
    input logic m_axi_rvalid,m_axi_rlast,output wire m_axi_rready
);
    localparam integer AW=BANK_ADDR_W+2;
    localparam integer LOCAL_W=BANK_ADDR_W-SUBBANK_BITS;
    localparam integer REGION_W=AW-LOCAL_W-REGION_SELECT_BITS;
    localparam integer REGIONS=(TOTAL_BANKS+(1<<REGION_SELECT_BITS)-1)/(1<<REGION_SELECT_BITS);
    localparam integer BANKS_PER_REGION=1<<REGION_SELECT_BITS;
    localparam integer CAPACITY=TOTAL_BANKS*(1<<LOCAL_W);
    (* ram_style="distributed" *) logic valid_entries[0:(1<<ROW_W)-1];
    logic [ROW_W:0] invalidate_cursor;
    localparam logic [2:0] IDLE=0,LOOKUP=1,ISSUE=2,BACKING=3,HIT=4,BIAS_PF_DRAIN=5;
    logic [2:0] state_q;
    logic [63:0] address_q;
    logic eligible_q,valid_probe;
    logic hit_active,miss_fill,miss_error,local_fault,hit_done;
    logic follow_valid_q,follow_used_q,hit_bias_pf_active_q,pf_done_q,pf_reader_done_q;
    logic [63:0] follow_addr_q;
    logic [COUNT_W-1:0] follow_beats_q,pf_out_idx_q;
    logic [1:0] backing_cmds_remaining_q;
    (* ram_style="distributed" *) logic [65:0] bias_pf_mem[0:15];
    logic [3:0] pf_wr_ptr_q,pf_rd_ptr_q;
    logic [4:0] pf_count_q;
    logic [ROW_W-1:0] row_q;
    logic [AW-1:0] base_q;
    logic [COUNT_W-1:0] length_q,issue_index;
    logic [5:0] read_valid;
    logic [COUNT_W-1:0] index_pipe[0:5];
    logic [REGION_SELECT_BITS-1:0] subselect_pipe[0:2];
    logic [REGION_W-1:0] region_pipe[0:3];
    wire [71:0] region_data[0:REGIONS-1];
    logic [63:0] final_data;
    logic [71:0] selected_word_q;
    logic [63:0] read_remainder_q,fill_remainder_q;
    logic [3:0] read_phase_q,fill_phase_q,read_phase_pipe[0:4];
    logic [AW-1:0] packed_issue_offset_q,packed_write_offset_q;
    logic fill_tail_q,reader_done_seen_q;
    logic [2:0] fill_publish_pipe;
    logic [71:0] packed_write_data;
    // ceil(8*n/9) <= CAPACITY-base iff 9*base+8*n <= 9*CAPACITY.
    // Widen before shifts/adds: no divide-by-nine chain or truncated count.
    // Exact unsigned inequality, including non-multiple-of-nine tails.
    localparam integer BOUNDS_W = ((AW+4 > COUNT_W+3) ? AW+4 : COUNT_W+3)+1;
    wire [BOUNDS_W-1:0] nine_base =
        (BOUNDS_W'(cache_word_base)<<3)+BOUNDS_W'(cache_word_base);
    wire [BOUNDS_W-1:0] scaled_cmd_end =
        nine_base+(BOUNDS_W'(cmd_beats)<<3);
    wire cached_cmd_bounds_bad = (cmd_beats==0) ||
        (scaled_cmd_end>BOUNDS_W'(9*CAPACITY));
    (* ram_style="distributed" *) logic [63:0] fifo_data[0:7];
    (* ram_style="distributed" *) logic [COUNT_W-1:0] fifo_index[0:7];
    logic [2:0] fifo_wp,fifo_rp;
    logic [3:0] fifo_count,read_credits;
    logic [63:0] hit_commands,hit_beats,hit_bp;
    wire initialized=invalidate_cursor[ROW_W];
    wire entry_valid=valid_entries[cache_row];
    wire select_hit=eligible_q&&valid_probe;
    wire reader_ready,reader_busy,reader_done,reader_fault,reader_valid,reader_last,reader_error;
    wire [63:0] reader_data,reader_commands,reader_bursts,reader_beats,reader_bp,reader_plan;
    wire [COUNT_W-1:0] reader_index;
    wire idle_cmd_ready=rst_n&&!clear&&initialized&&(state_q==IDLE)&&reader_ready&&!reader_busy&&
        !fill_tail_q&&(fill_publish_pipe==3'd0)&&!local_fault;
    wire follow_cmd_ready=rst_n&&!clear&&initialized&&!local_fault&&
        !cache_eligible&&!follow_valid_q&&!follow_used_q&&
        !fill_tail_q&&(fill_publish_pipe==3'd0)&&
        (((state_q==BACKING)&&!reader_done&&!reader_done_seen_q&&(backing_cmds_remaining_q!=2'd0))||
         ((state_q==HIT)&&hit_active));
    wire idle_cmd_fire=cmd_valid&&idle_cmd_ready;
    wire follow_cmd_fire=cmd_valid&&follow_cmd_ready;
    wire command_fire=cmd_valid&&cmd_ready;
    wire hit_pop=hit_active&&!hit_done&&!pf_done_q&&fifo_count!=0&&beat_ready;
    wire read_fire=hit_active&&issue_index<length_q&&read_credits<8;
    wire fifo_push=read_valid[5];
    wire [AW-1:0] read_addr=base_q+packed_issue_offset_q;
    wire write_fire=miss_fill&&(state_q==BACKING)&&!hit_done&&!pf_done_q&&reader_valid&&beat_ready&&!reader_error;
    wire packed_write_fire=fill_tail_q||(write_fire&&(fill_phase_q!=0||reader_last));
    wire [AW-1:0] write_addr=base_q+packed_write_offset_q;
    wire fill_finish=miss_fill&&(state_q==BACKING)&&!hit_done&&!pf_done_q&&reader_valid&&beat_ready&&reader_last&&!reader_error&&!miss_error;
    wire pf_mode=(state_q==BIAS_PF_DRAIN);
    wire [65:0] pf_head_word=bias_pf_mem[pf_rd_ptr_q];
    wire pf_push_ready=hit_bias_pf_active_q&&(pf_count_q<5'd16);
    wire pf_push=reader_valid&&pf_push_ready;
    wire pf_valid=pf_mode&&!hit_done&&!pf_done_q&&(pf_count_q!=5'd0);
    wire pf_pop=pf_valid&&beat_ready;
    wire backing_cmd_valid=rst_n&&!clear&&!local_fault&&
        ((state_q==ISSUE)||
         (((state_q==BACKING)||(state_q==HIT)||(state_q==BIAS_PF_DRAIN))&&follow_valid_q));
    wire [63:0] backing_cmd_addr=(state_q==ISSUE)?address_q:follow_addr_q;
    wire [COUNT_W-1:0] backing_cmd_beats=(state_q==ISSUE)?length_q:follow_beats_q;
    wire backing_beat_ready=hit_bias_pf_active_q?(pf_count_q<5'd16):
        (beat_ready&&!hit_active&&(state_q==BACKING)&&!hit_done&&!pf_done_q);
    // A final short word can require two writes; publish only after both bank
    // write pipelines retire. Clear cancels this token and never publishes it.
    always_comb begin
        packed_write_data=72'd0;
        if(fill_tail_q)packed_write_data={8'd0,fill_remainder_q};
        else case(fill_phase_q)
            0:packed_write_data={8'd0,reader_data};
            1:packed_write_data={reader_data[7:0],fill_remainder_q[63:0]};
            2:packed_write_data={reader_data[15:0],fill_remainder_q[55:0]};
            3:packed_write_data={reader_data[23:0],fill_remainder_q[47:0]};
            4:packed_write_data={reader_data[31:0],fill_remainder_q[39:0]};
            5:packed_write_data={reader_data[39:0],fill_remainder_q[31:0]};
            6:packed_write_data={reader_data[47:0],fill_remainder_q[23:0]};
            7:packed_write_data={reader_data[55:0],fill_remainder_q[15:0]};
            8:packed_write_data={reader_data[63:0],fill_remainder_q[7:0]};
            default:packed_write_data=72'd0;
        endcase
    end
    assign cmd_ready=idle_cmd_ready||follow_cmd_ready;
    assign busy=!initialized||state_q!=IDLE||reader_busy;
    assign fault=local_fault||reader_fault;
    assign done=hit_done||pf_done_q||(reader_done&&!hit_bias_pf_active_q);
    assign beat_valid=hit_active?(!hit_done&&!pf_done_q&&(fifo_count!=0)):
                      pf_mode?pf_valid:
                      ((state_q==BACKING)&&!hit_done&&!pf_done_q&&reader_valid);
    assign beat_data=hit_active?fifo_data[fifo_rp]:pf_mode?pf_head_word[63:0]:reader_data;
    assign beat_last=hit_active?(fifo_index[fifo_rp]==length_q-1'b1):pf_mode?pf_head_word[64]:reader_last;
    assign beat_index=hit_active?fifo_index[fifo_rp]:pf_mode?pf_out_idx_q:reader_index;
    assign beat_error=hit_active?1'b0:pf_mode?pf_head_word[65]:reader_error;
    assign commands_accepted=reader_commands+hit_commands;
    assign bursts_issued=reader_bursts;
    assign beats_forwarded=reader_beats+hit_beats;
    assign output_backpressure_cycles=reader_bp+hit_bp;
    assign descriptor_plan_cycles=reader_plan;
    // Physical72-bit payload banks use one write and one read port, preserving
    // native SDP72 inference. The output gearbox produces64 bits each virtual
    // read:phases0..7 read72 bits,phase8 reuses the64-bit carry without a RAM read.
    // Six read stages separate region selection from bit extraction; eight credits
    // still cover the return latency for one virtual64-bit word per cycle.
    for(genvar g=0;g<REGIONS;g++)begin:region
        (* keep="true",equivalent_register_removal="no",max_fanout=12,shreg_extract="no" *) logic [LOCAL_W-1:0] local_write_addr;
        (* keep="true",equivalent_register_removal="no",max_fanout=12,shreg_extract="no" *) logic [71:0] local_write_data;
        wire [71:0] bank_data[0:BANKS_PER_REGION-1];
        logic [71:0] selected_data;
        always_ff @(posedge clk)begin
            local_write_addr<=write_addr[LOCAL_W-1:0];
            local_write_data<=packed_write_data;
            selected_data<=bank_data[subselect_pipe[2]];
        end
        for(genvar b=0;b<BANKS_PER_REGION;b++)begin:bank
            if(g*BANKS_PER_REGION+b<TOTAL_BANKS)begin:occupied
                // Each bank captures its own decoded enable/address on E0.
                // This removes the regional enable -> bank decode -> BRAM EN
                // path and bounds every address root to one physical bank.
                (* keep="true",equivalent_register_removal="no",shreg_extract="no" *) logic read_enable_q,write_enable_q;
                (* keep="true",equivalent_register_removal="no",shreg_extract="no" *) logic [LOCAL_W-1:0] read_address_q;
                logic [71:0] bank_output_q;
                always_ff @(posedge clk)begin
                    read_address_q<=read_addr[LOCAL_W-1:0];
                    read_enable_q<=read_fire&&read_phase_q!=8&&read_addr[AW-1:LOCAL_W]==(REGION_W+REGION_SELECT_BITS)'(g*BANKS_PER_REGION+b);
                    write_enable_q<=rst_n&&!clear&&packed_write_fire&&write_addr[AW-1:LOCAL_W]==(REGION_W+REGION_SELECT_BITS)'(g*BANKS_PER_REGION+b);
                end
                // SDP72 uses every BRAM bit, including its parity/data lanes.
                (* ram_style="block",cascade_height=2 *) logic [71:0] payload[0:(1<<LOCAL_W)-1];
                logic [71:0] read_q;
                always_ff @(posedge clk)begin
                    if(write_enable_q)payload[local_write_addr]<=local_write_data;
                    if(read_enable_q)read_q<=payload[read_address_q];
                    bank_output_q<=read_q;
                end
                assign bank_data[b]=bank_output_q;
            end else assign bank_data[b]=72'd0;
        end
        assign region_data[g]=selected_data;
    end
    always_ff @(posedge clk)begin
        subselect_pipe[0]<=read_addr[LOCAL_W+:REGION_SELECT_BITS];subselect_pipe[1]<=subselect_pipe[0];subselect_pipe[2]<=subselect_pipe[1];
        region_pipe[0]<=read_addr[AW-1:LOCAL_W+REGION_SELECT_BITS];
        region_pipe[1]<=region_pipe[0];region_pipe[2]<=region_pipe[1];region_pipe[3]<=region_pipe[2];
        index_pipe[0]<=issue_index;for(integer i=1;i<6;i++)index_pipe[i]<=index_pipe[i-1];
        read_phase_pipe[0]<=read_phase_q;
        for(integer p=1;p<5;p++)read_phase_pipe[p]<=read_phase_pipe[p-1];
        selected_word_q<=region_data[region_pipe[3]];
        if(read_valid[4])case(read_phase_pipe[4])
            0:begin final_data<=selected_word_q[63:0];read_remainder_q<={56'd0,selected_word_q[71:64]};end
            1:begin final_data<={selected_word_q[55:0],read_remainder_q[7:0]};read_remainder_q<={48'd0,selected_word_q[71:56]};end
            2:begin final_data<={selected_word_q[47:0],read_remainder_q[15:0]};read_remainder_q<={40'd0,selected_word_q[71:48]};end
            3:begin final_data<={selected_word_q[39:0],read_remainder_q[23:0]};read_remainder_q<={32'd0,selected_word_q[71:40]};end
            4:begin final_data<={selected_word_q[31:0],read_remainder_q[31:0]};read_remainder_q<={24'd0,selected_word_q[71:32]};end
            5:begin final_data<={selected_word_q[23:0],read_remainder_q[39:0]};read_remainder_q<={16'd0,selected_word_q[71:24]};end
            6:begin final_data<={selected_word_q[15:0],read_remainder_q[47:0]};read_remainder_q<={8'd0,selected_word_q[71:16]};end
            7:begin final_data<={selected_word_q[7:0],read_remainder_q[55:0]};read_remainder_q<=selected_word_q[71:8];end
            8:final_data<=read_remainder_q;
            default:final_data<=64'd0;
        endcase
        if(fifo_push)begin fifo_data[fifo_wp]<=final_data;fifo_index[fifo_wp]<=index_pipe[5];end
    end
    always_ff @(posedge clk)begin
        if(!rst_n || invalidate)invalidate_cursor<=0;
        else if(!initialized)invalidate_cursor<=invalidate_cursor+1'b1;
        if(rst_n&&!initialized)valid_entries[invalidate_cursor[ROW_W-1:0]]<=0;
        else if(rst_n&&!clear&&fill_publish_pipe[2]&&!miss_error)valid_entries[row_q]<=1;
    end
    always_ff @(posedge clk)begin
        hit_done<=0;
        pf_done_q<=0;
        if(!rst_n||clear)begin // 'invalidate' arrives only while idle
            state_q<=IDLE;address_q<=0;eligible_q<=0;valid_probe<=0;
            hit_active<=0;miss_fill<=0;miss_error<=0;local_fault<=0;
            follow_valid_q<=0;follow_used_q<=0;hit_bias_pf_active_q<=0;pf_done_q<=0;pf_reader_done_q<=0;
            follow_addr_q<=0;follow_beats_q<=0;pf_out_idx_q<=0;backing_cmds_remaining_q<=0;
            pf_wr_ptr_q<=0;pf_rd_ptr_q<=0;pf_count_q<=0;
            read_valid<=0;fifo_wp<=0;fifo_rp<=0;fifo_count<=0;read_credits<=0;issue_index<=0;length_q<=0;
            hit_commands<=0;hit_beats<=0;hit_bp<=0;
            read_phase_q<=0;fill_phase_q<=0;packed_issue_offset_q<=0;packed_write_offset_q<=0;
            fill_tail_q<=0;fill_publish_pipe<=0;reader_done_seen_q<=0;
            cache_hits<=0;cache_misses<=0;cache_bytes<=0;
        end else begin
            fill_publish_pipe<={fill_publish_pipe[1:0],fill_finish};
            if(fill_tail_q)fill_tail_q<=0;
            if(packed_write_fire)packed_write_offset_q<=packed_write_offset_q+1'b1;
            if(write_fire)begin
                fill_phase_q<=(fill_phase_q==8)?4'd0:fill_phase_q+1'b1;
                case(fill_phase_q)
                    0:fill_remainder_q<=reader_data;
                    1:fill_remainder_q<=reader_data>>8;
                    2:fill_remainder_q<=reader_data>>16;
                    3:fill_remainder_q<=reader_data>>24;
                    4:fill_remainder_q<=reader_data>>32;
                    5:fill_remainder_q<=reader_data>>40;
                    6:fill_remainder_q<=reader_data>>48;
                    7:fill_remainder_q<=reader_data>>56;
                    default:fill_remainder_q<=64'd0;
                endcase
                if(reader_last&&fill_phase_q>0&&fill_phase_q<8)fill_tail_q<=1;
            end
            if(idle_cmd_fire)begin
                row_q<=cache_row;base_q<=cache_word_base;length_q<=cmd_beats;
                address_q<=cmd_addr;eligible_q<=cache_eligible;valid_probe<=entry_valid;
                state_q<=LOOKUP;miss_error<=0;
                follow_valid_q<=0;follow_used_q<=0;hit_bias_pf_active_q<=0;pf_reader_done_q<=0;
                pf_wr_ptr_q<=0;pf_rd_ptr_q<=0;pf_count_q<=0;pf_out_idx_q<=0;
                backing_cmds_remaining_q<=0;
                read_phase_q<=0;fill_phase_q<=0;packed_issue_offset_q<=0;packed_write_offset_q<=0;
                fill_tail_q<=0;fill_publish_pipe<=0;reader_done_seen_q<=0;
                if(cache_eligible&&cached_cmd_bounds_bad)local_fault<=1;
            end
            if(follow_cmd_fire)begin
                follow_valid_q<=1;
                follow_used_q<=1;
                follow_addr_q<=cmd_addr;
                follow_beats_q<=cmd_beats;
                if(cmd_beats==0)local_fault<=1;
                if(state_q==BACKING)backing_cmds_remaining_q<=backing_cmds_remaining_q+2'd1;
            end
            if(state_q==LOOKUP)begin
                if(select_hit)begin
                    state_q<=HIT;hit_active<=1;issue_index<=0;miss_fill<=0;
                    hit_commands<=hit_commands+1'b1;cache_hits<=cache_hits+1'b1;
                end else begin
                    state_q<=ISSUE;miss_fill<=eligible_q;backing_cmds_remaining_q<=2'd1;
                    if(eligible_q)cache_misses<=cache_misses+1'b1;
                end
            end
            if(state_q==ISSUE&&reader_ready)state_q<=BACKING;
            if(state_q==BACKING&&follow_valid_q&&reader_ready)follow_valid_q<=0;
            if((state_q==HIT||state_q==BIAS_PF_DRAIN)&&follow_valid_q&&reader_ready)begin
                follow_valid_q<=0;
                hit_bias_pf_active_q<=1;
                pf_wr_ptr_q<=0;pf_rd_ptr_q<=0;pf_count_q<=0;pf_out_idx_q<=0;pf_reader_done_q<=0;
            end
            if(hit_bias_pf_active_q)begin
                if(reader_done)pf_reader_done_q<=1;
                if(pf_push)begin
                    bias_pf_mem[pf_wr_ptr_q]<={reader_error,reader_last,reader_data};
                    pf_wr_ptr_q<=pf_wr_ptr_q+4'd1;
                end
                if(pf_pop)begin
                    pf_rd_ptr_q<=pf_rd_ptr_q+4'd1;
                    pf_out_idx_q<=pf_out_idx_q+1'b1;
                end
                case({pf_push,pf_pop})
                    2'b10:pf_count_q<=pf_count_q+5'd1;
                    2'b01:pf_count_q<=pf_count_q-5'd1;
                    default:pf_count_q<=pf_count_q;
                endcase
            end
            if(state_q==BACKING&&reader_done&&!follow_cmd_fire)begin
                if(backing_cmds_remaining_q==2'd1)begin
                    backing_cmds_remaining_q<=2'd0;
                    reader_done_seen_q<=1;
                end else if(backing_cmds_remaining_q==2'd2)begin
                    backing_cmds_remaining_q<=2'd1;
                end
            end
            if(state_q==BACKING&&
               (reader_done_seen_q||((backing_cmds_remaining_q==2'd1)&&reader_done&&!follow_cmd_fire))&&
               ((!fill_tail_q&&fill_publish_pipe==0)||fill_publish_pipe[2]))begin
                state_q<=IDLE;
                reader_done_seen_q<=0;
            end
            if(miss_fill&&(state_q==BACKING)&&!hit_done&&!pf_done_q&&reader_valid&&beat_ready)begin
                if(reader_error)miss_error<=1;
                if(reader_last)miss_fill<=0;
            end
            read_valid<={read_valid[4:0],read_fire};
            if(read_fire)begin
                issue_index<=issue_index+1'b1;
                read_phase_q<=(read_phase_q==8)?4'd0:read_phase_q+1'b1;
                if(read_phase_q!=8)packed_issue_offset_q<=packed_issue_offset_q+1'b1;
            end
            if(fifo_push)fifo_wp<=fifo_wp+1'b1;
            if(hit_pop)fifo_rp<=fifo_rp+1'b1;
            case({fifo_push,hit_pop})
                2'b10:fifo_count<=fifo_count+1'b1;
                2'b01:fifo_count<=fifo_count-1'b1;
                default:fifo_count<=fifo_count;
            endcase
            case({read_fire,hit_pop})
                2'b10:read_credits<=read_credits+1'b1;
                2'b01:read_credits<=read_credits-1'b1;
                default:read_credits<=read_credits;
            endcase
            if(hit_active)begin
                if(fifo_count!=0&&!beat_ready)hit_bp<=hit_bp+1'b1;
                if(hit_pop)begin
                    hit_beats<=hit_beats+1'b1;cache_bytes<=cache_bytes+64'd8;
                    if(fifo_index[fifo_rp]==length_q-1'b1)begin
                        hit_active<=0;hit_done<=1;
                        if(follow_cmd_fire||follow_valid_q||hit_bias_pf_active_q)
                            state_q<=BIAS_PF_DRAIN;
                        else
                            state_q<=IDLE;
                    end
                end
            end
            if(state_q==BIAS_PF_DRAIN)begin
                if(pf_valid&&!beat_ready)hit_bp<=hit_bp+1'b1;
                if(pf_pop&&pf_head_word[64])begin
                    pf_done_q<=1;
                    hit_bias_pf_active_q<=0;
                    pf_reader_done_q<=0;
                    state_q<=IDLE;
                end
            end
        end
    end
    // One fall-through response slot. AXI RREADY depends only on local
    // registered state, never on downstream weight decode or fault logic.
    logic skid_valid_q;
    logic [66:0] skid_payload_q;
    wire reader_rready;
    wire [66:0] bus_payload = {m_axi_rlast,m_axi_rresp,m_axi_rdata};
    wire [66:0] reader_payload = skid_valid_q ? skid_payload_q : bus_payload;
    assign m_axi_rready = rst_n && !clear && reader_busy && !skid_valid_q;
    wire reader_rvalid = skid_valid_q || (m_axi_rvalid && m_axi_rready);
    always_ff @(posedge clk) begin
        if (!rst_n || clear) skid_valid_q <= 1'b0;
        else if (skid_valid_q) begin
            if (reader_rready) skid_valid_q <= 1'b0;
        end else if (m_axi_rvalid && m_axi_rready && !reader_rready) begin
            skid_valid_q <= 1'b1;
            skid_payload_q <= bus_payload;
        end
    end
`ifdef V5_SIM_ASSERTS
    assert property(@(posedge clk) disable iff(!rst_n || clear)
        reader_rvalid && !reader_rready |=> reader_rvalid && $stable(reader_payload));
    assert property(@(posedge clk) disable iff(!rst_n || clear)
        skid_valid_q |-> reader_busy && !m_axi_rready);
`endif
    v5_axi64_burst_stream_reader #(.AXI_ADDR_W(AXI_ADDR_W),.COUNT_W(COUNT_W),
        .MAX_BURST_BEATS(MAX_BURST_BEATS),.MAX_OUTSTANDING_BURSTS(MAX_OUTSTANDING_BURSTS)) backing_reader(
        .clk(clk),.rst_n(rst_n),.clear(clear),
        .cmd_valid(backing_cmd_valid),.cmd_ready(reader_ready),
        .cmd_addr(backing_cmd_addr),.cmd_beats(backing_cmd_beats),.beat_valid(reader_valid),.beat_ready(backing_beat_ready),
        .beat_data(reader_data),.beat_last(reader_last),.beat_index(reader_index),.beat_error(reader_error),
        .busy(reader_busy),.done(reader_done),.fault(reader_fault),.commands_accepted(reader_commands),
        .bursts_issued(reader_bursts),.beats_forwarded(reader_beats),.output_backpressure_cycles(reader_bp),
        .descriptor_plan_cycles(reader_plan),.m_axi_araddr(m_axi_araddr),.m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize),.m_axi_arburst(m_axi_arburst),.m_axi_arvalid(m_axi_arvalid),.m_axi_arready(m_axi_arready),
        .m_axi_rdata(reader_payload[63:0]),.m_axi_rresp(reader_payload[65:64]),.m_axi_rvalid(reader_rvalid),
        .m_axi_rlast(reader_payload[66]),.m_axi_rready(reader_rready));
`ifdef V5_SIM_ASSERTS
    assert property(@(posedge clk)disable iff(!rst_n||clear)
        beat_valid&&!beat_ready|=>beat_valid&&$stable({beat_data,beat_last,beat_index,beat_error}))else $fatal(1,"ZCU_WEIGHT_CACHE_STALL");
    always_ff @(posedge clk)if(rst_n&&!clear)begin
        if(fifo_count>8||read_credits>8||(fifo_push&&fifo_count==8&&!hit_pop))$fatal(1,"ZCU_WEIGHT_CACHE_FIFO_CREDIT");
        if(pf_count_q>16||(pf_push&&pf_count_q==16&&!pf_pop))$fatal(1,"ZCU_WEIGHT_CACHE_PF_FIFO_OVERFLOW");
        if(fill_tail_q&&write_fire)$fatal(1,"ZCU_WEIGHT_CACHE_TAIL_TWO_WRITES");
        if(read_fire&&read_phase_q>8)$fatal(1,"ZCU_WEIGHT_CACHE_READ_PHASE");
        if(write_fire&&fill_phase_q>8)$fatal(1,"ZCU_WEIGHT_CACHE_FILL_PHASE");
        if(command_fire&&(fill_tail_q||fill_publish_pipe!=0))$fatal(1,"ZCU_WEIGHT_CACHE_EARLY_COMMAND");
        if(hit_active&&reader_busy&&!hit_bias_pf_active_q)$fatal(1,"ZCU_WEIGHT_CACHE_TWO_OWNERS");
        if((read_fire&&read_phase_q!=8&&read_addr>=CAPACITY)||(packed_write_fire&&write_addr>=CAPACITY))$fatal(1,"ZCU_WEIGHT_CACHE_BOUNDS");
    end
`endif
endmodule
