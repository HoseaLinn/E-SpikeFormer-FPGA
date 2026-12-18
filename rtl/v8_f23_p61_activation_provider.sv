`timescale 1ns/1ps

// Exact horizontal F(2,3) source for the frozen P61 geometry (C128/H14/W14).
// Four input columns are buffered for each {output pair, kernel row}. Two
// native parity reads fill 24 P24 records in 12 launches; the next buffer is
// filled while 16 component/channel groups consume the current buffer.
// Payload never changes while a published buffer is owned by the consumer.
module v8_f23_p61_activation_provider #(
    parameter integer POS_W = 8,
    parameter integer GROUP_W = 6,
    parameter integer ADDR_W = 13
)(
    input logic clk, rst_n, clear,
    input logic cfg_valid,
    output logic cfg_ready,
    input logic [8:0] cfg_position_count,
    input logic [15:0] cfg_in_h, cfg_in_w, cfg_out_h, cfg_out_w,
    input logic [15:0] cfg_in_channels,
    input logic [GROUP_W-1:0] cfg_group_count,
    output logic busy, fault,
    input logic req_valid,
    output logic req_ready,
    input logic [POS_W-1:0] req_position,
    input logic [GROUP_W-1:0] req_group,
    output logic rsp_valid,
    input logic rsp_ready,
    output logic [POS_W-1:0] rsp_position,
    output logic [GROUP_W-1:0] rsp_group,
    output logic [191:0] rsp_spike,
    output logic [31:0] rsp_lane_valid,
    output logic [4:0] rsp_component,
    output logic rd0_req_valid,
    input logic rd0_req_ready,
    output logic [ADDR_W-1:0] rd0_req_addr,
    input logic rd0_rsp_valid,
    output logic rd0_rsp_ready,
    input logic [ADDR_W-1:0] rd0_rsp_addr,
    input logic [71:0] rd0_rsp_data,
    output logic rd1_req_valid,
    input logic rd1_req_ready,
    output logic [ADDR_W-1:0] rd1_req_addr,
    input logic rd1_rsp_valid,
    output logic rd1_rsp_ready,
    input logic [ADDR_W-1:0] rd1_rsp_addr,
    input logic [71:0] rd1_rsp_data,
    output logic [63:0] accepted_requests, retired_responses,
    output logic [63:0] physical_reads, dual_read_cycles,
    output logic [63:0] queue_full_stalls
);
    logic active_q, fault_q, issue_finished_q;
    logic producer_bank_q, consumer_bank_q, producer_done_q;
    logic [1:0] published_q;
    logic filling_q;
    // The two physical input ports always return even/odd native records.
    // Splitting by that parity gives each small memory one write port and
    // permits LUTRAM inference. Bit 4 selects the protected producer bank;
    // entries 12..15 in each half are unused, never published or addressed.
    (* ram_style = "distributed" *) logic [71:0] payload_even [0:31];
    (* ram_style = "distributed" *) logic [71:0] payload_odd [0:31];
    logic [3:0] column_valid [0:1];
    logic [7:0] buffer_position [0:1];
    logic [1:0] buffer_kh [0:1];
    logic [7:0] producer_position_q;
    logic [3:0] producer_row_q, producer_col_q;
    logic [1:0] producer_kh_q;
    logic [7:0] expected_position_q;
    logic [5:0] expected_group_q;
    logic [3:0] fill_step_q;
    logic fill_requests_done_q;
    logic [1:0] half_issued_q;
    logic [23:0] fill_complete_q;
    logic [ADDR_W-1:0] column_address_q [0:3];
    logic [3:0] fill_column_valid;
    logic [2:0] tag_wr_q [0:1], tag_rd_q [0:1];
    logic [3:0] tag_count_q [0:1];
    logic [4:0] tag_record [0:1][0:7];
    logic [ADDR_W-1:0] tag_address [0:1][0:7];
    logic [1:0] fill_col;
    logic [2:0] fill_pair;
    logic [4:0] fill_record;
    logic column_present, fill_step_done;
    logic [1:0] request_fire, response_fire;
    logic req_fire, rsp_fire;
    logic [1:0] source_col_a, source_col_b;
    logic [95:0] source_a, source_b;
    logic source_a_valid, source_b_valid;
    logic [191:0] transformed;
    logic [23:0] completion_next;

    // Four C32 groups from the six canonical P24 records. The final record
    // has only eight live channels; its high lanes were zeroed by the store.
    function automatic [95:0] c32_vector(
        input logic bank, input logic [1:0] col, input logic [1:0] grp);
        logic [143:0] pair;
        logic [71:0] even_record, odd_record;
        logic [3:0] base, even_index, odd_index;
        begin
            base = 4'(integer'(col)*3);
            case (grp)
                0: begin even_index=base; odd_index=base; end
                1: begin even_index=base+1'b1; odd_index=base; end
                2: begin even_index=base+1'b1; odd_index=base+1'b1; end
                default: begin even_index=base+4'd2; odd_index=base+4'd2; end
            endcase
            even_record=payload_even[{bank,even_index}];
            odd_record=payload_odd[{bank,odd_index}];
            case (grp)
                0: begin pair={odd_record,even_record};
                    c32_vector=pair[95:0]; end
                1: begin pair={even_record,odd_record};
                    c32_vector=pair[119:24]; end
                2: begin pair={odd_record,even_record};
                    c32_vector=pair[143:48]; end
                default: begin pair={odd_record,even_record};
                    c32_vector=pair[95:0]; end
            endcase
        end
    endfunction

    always_ff @(posedge clk) begin
        if (rst_n && !clear && response_fire[0])
            payload_even[{producer_bank_q,tag_record[0][tag_rd_q[0]][4:1]}]
                <= rd0_rsp_data;
        if (rst_n && !clear && response_fire[1])
            payload_odd[{producer_bank_q,tag_record[1][tag_rd_q[1]][4:1]}]
                <= rd1_rsp_data;
    end

    // Assert busy on the accepting edge. Retire it only after observing all
    // local work empty; this deliberately delays idle by one clock and cuts
    // queue-count reductions off remote ownership/control timing paths.
    logic busy_q, busy_raw;
    assign busy_raw = active_q || filling_q || (|published_q) || rsp_valid ||
                      (tag_count_q[0]!=0) || (tag_count_q[1]!=0);
    always_ff @(posedge clk) begin
        if (!rst_n || clear) busy_q <= 1'b0;
        else if (cfg_valid && cfg_ready) busy_q <= 1'b1;
        else if (!busy_raw) busy_q <= 1'b0;
    end
    assign busy = busy_q;
`ifdef V5_SIM_ASSERTS
    always @(posedge clk) begin
        if (rst_n && !clear && busy_raw && !busy)
            $fatal(1,"F23_BUSY_CERTIFICATE_EARLY_IDLE");
    end
`endif
    assign fault = fault_q;
    assign cfg_ready = rst_n && !clear && !busy && !fault_q;
    assign req_ready = active_q && !fault_q && !issue_finished_q &&
        published_q[consumer_bank_q] && (!rsp_valid || rsp_ready);
    assign req_fire = req_valid && req_ready;
    assign rsp_fire = rsp_valid && rsp_ready;
    // 0..11 maps to {column 0..3, native tile pair 0..2}.
    always_comb begin
        fill_col = 0; fill_pair = 0;
        case (fill_step_q)
            0: begin fill_col=0; fill_pair=0; end
            1: begin fill_col=0; fill_pair=1; end
            2: begin fill_col=0; fill_pair=2; end
            3: begin fill_col=1; fill_pair=0; end
            4: begin fill_col=1; fill_pair=1; end
            5: begin fill_col=1; fill_pair=2; end
            6: begin fill_col=2; fill_pair=0; end
            7: begin fill_col=2; fill_pair=1; end
            8: begin fill_col=2; fill_pair=2; end
            9: begin fill_col=3; fill_pair=0; end
            10: begin fill_col=3; fill_pair=1; end
            default: begin fill_col=3; fill_pair=2; end
        endcase
        fill_record = 5'(integer'(fill_col)*6 + integer'(fill_pair)*2);
    end
    assign column_present = column_valid[producer_bank_q][fill_col];
    assign rd0_req_valid = filling_q && !fill_requests_done_q &&
        column_present && !half_issued_q[0] && tag_count_q[0]<8 && !fault_q;
    assign rd1_req_valid = filling_q && !fill_requests_done_q &&
        column_present && !half_issued_q[1] && tag_count_q[1]<8 && !fault_q;
    assign rd0_req_addr = column_address_q[fill_col]+ADDR_W'(fill_pair*2);
    assign rd1_req_addr = column_address_q[fill_col]+ADDR_W'(fill_pair*2+1);
    // Every outstanding tag belongs to the active fill. Completion consumes
    // the final tag on the same edge that clears filling_q. Let local tag
    // ownership provide response credit without routing the fill-state bit
    // through both downstream BRAM enable cones.
    // Predict local response credit at the tag-count edge. Fault events
    // suppress credit on the same edge that sets sticky fault, so no extra
    // response is accepted while the output now comes directly from a flop.
    (* shreg_extract = "no", max_fanout = 4 *)
    logic [1:0] response_credit_q;
    wire request_identity_fault = req_fire &&
        (req_position!=expected_position_q || req_group!=expected_group_q ||
         buffer_position[consumer_bank_q]!=req_position ||
         buffer_kh[consumer_bank_q]!=req_group[5:4]);
    wire response0_identity_fault = response_fire[0] &&
        rd0_rsp_addr!=tag_address[0][tag_rd_q[0]];
    wire response1_identity_fault = response_fire[1] &&
        rd1_rsp_addr!=tag_address[1][tag_rd_q[1]];
    wire runtime_fault = request_identity_fault ||
        response0_identity_fault || response1_identity_fault;
    always_ff @(posedge clk)begin
        if(!rst_n || clear) response_credit_q <= '0;
        else if(cfg_valid && cfg_ready) response_credit_q <= '0;
        else if(fault_q || runtime_fault) response_credit_q <= '0;
        else for(integer p=0;p<2;p++)begin
            case({request_fire[p],response_fire[p]})
                2'b10: response_credit_q[p] <= 1'b1;
                2'b01: response_credit_q[p] <= tag_count_q[p]>1;
                default: response_credit_q[p] <= tag_count_q[p]!=0;
            endcase
        end
    end
    assign rd0_rsp_ready = response_credit_q[0];
    assign rd1_rsp_ready = response_credit_q[1];
`ifdef V5_SIM_ASSERTS
    always @(posedge clk)if(rst_n&&!clear)
        for(integer p=0;p<2;p++)
            if(response_credit_q[p] !== ((tag_count_q[p]!=0)&&!fault_q))
                $fatal(1,"F23_RESPONSE_CREDIT_CYCLE_MISMATCH port=%0d",p);
`endif
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk)if(rst_n&&!clear&&!fault_q&&
        ((tag_count_q[0]!=0)||(tag_count_q[1]!=0))&&!filling_q)
        $fatal(1,"F23_OUTSTANDING_TAG_WITHOUT_FILL");
`endif
    assign request_fire = {rd1_req_valid&&rd1_req_ready,rd0_req_valid&&rd0_req_ready};
    assign response_fire = {rd1_rsp_valid&&rd1_rsp_ready,rd0_rsp_valid&&rd0_rsp_ready};
    assign fill_step_done = filling_q && !fill_requests_done_q &&
        (!column_present || (&(half_issued_q | request_fire)));
    always_comb begin
        completion_next=fill_complete_q;
        if (fill_step_done && !column_present) begin
            completion_next[fill_record]=1'b1;
            completion_next[fill_record+1'b1]=1'b1;
        end
        if (response_fire[0]) completion_next[tag_record[0][tag_rd_q[0]]]=1'b1;
        if (response_fire[1]) completion_next[tag_record[1][tag_rd_q[1]]]=1'b1;
    end
    always_comb begin
        case (req_group[3:2])
            0: begin source_col_a=0; source_col_b=2; end
            1: begin source_col_a=1; source_col_b=2; end
            2: begin source_col_a=2; source_col_b=1; end
            default: begin source_col_a=1; source_col_b=3; end
        endcase
        source_a_valid=column_valid[consumer_bank_q][source_col_a];
        source_b_valid=column_valid[consumer_bank_q][source_col_b];
        source_a=source_a_valid ? c32_vector(consumer_bank_q,source_col_a,req_group[1:0]) : '0;
        source_b=source_b_valid ? c32_vector(consumer_bank_q,source_col_b,req_group[1:0]) : '0;
        for (integer lane=0;lane<32;lane=lane+1) begin
            if (req_group[3:2]==1)
                transformed[lane*6+:6]=$signed({2'b00,source_a[lane*3+:3]})+
                                         $signed({2'b00,source_b[lane*3+:3]});
            else
                transformed[lane*6+:6]=$signed({2'b00,source_a[lane*3+:3]})-
                                         $signed({2'b00,source_b[lane*3+:3]});
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            rsp_spike <= '0;
        end else if (req_fire) begin
            rsp_spike <= transformed;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            active_q<=0; fault_q<=0; issue_finished_q<=0;
            producer_bank_q<=0; consumer_bank_q<=0; producer_done_q<=0;
            published_q<=0; filling_q<=0; fill_step_q<=0;
            fill_requests_done_q<=0; half_issued_q<=0; fill_complete_q<=0;
            producer_position_q<=0; producer_row_q<=0; producer_col_q<=0; producer_kh_q<=0;
            expected_position_q<=0; expected_group_q<=0;
            rsp_valid<=0; rsp_position<=0; rsp_group<=0;
            rsp_lane_valid<=0; rsp_component<=0;
            accepted_requests<=0; retired_responses<=0; physical_reads<=0;
            dual_read_cycles<=0; queue_full_stalls<=0;
            for (integer p=0;p<2;p=p+1) begin
                tag_wr_q[p]<=0; tag_rd_q[p]<=0; tag_count_q[p]<=0;
                column_valid[p]<=0; buffer_position[p]<=0; buffer_kh[p]<=0;
            end
        end else if (cfg_valid && cfg_ready) begin
            fault_q<=cfg_position_count!=196 || cfg_in_h!=14 || cfg_in_w!=14 ||
                cfg_out_h!=14 || cfg_out_w!=14 || cfg_in_channels!=128 || cfg_group_count!=48;
            active_q<=1; issue_finished_q<=0; producer_done_q<=0;
            producer_bank_q<=0; consumer_bank_q<=0; published_q<=0;
            producer_position_q<=0; producer_row_q<=0; producer_col_q<=0; producer_kh_q<=0;
            expected_position_q<=0; expected_group_q<=0;
            accepted_requests<=0; retired_responses<=0; physical_reads<=0;
            dual_read_cycles<=0; queue_full_stalls<=0;
        end else begin
            if(runtime_fault) fault_q <= 1'b1;
            if (rsp_fire) begin
                rsp_valid<=0;
                retired_responses<=retired_responses+1'b1;
                if (rsp_position==194 && rsp_group==47) active_q<=0;
            end
            if (req_valid && !req_ready && active_q)
                queue_full_stalls<=queue_full_stalls+1'b1;
            if (req_fire) begin
                rsp_valid<=1; rsp_position<=req_position; rsp_group<=req_group;
                rsp_component<=req_group[3:2];
                rsp_lane_valid<={32{source_a_valid||source_b_valid}};
                accepted_requests<=accepted_requests+1'b1;

                if (req_group==47) begin
                    expected_group_q<=0;
                    if (req_position==194) issue_finished_q<=1;
                    else expected_position_q<=expected_position_q+2;
                end else expected_group_q<=expected_group_q+1'b1;
                if (req_group[3:0]==15) begin
                    published_q[consumer_bank_q]<=0;
                    consumer_bank_q<=!consumer_bank_q;
                end
            end

            if (active_q && !producer_done_q && !filling_q &&
                !published_q[producer_bank_q] && !fault_q) begin
                filling_q<=1; fill_step_q<=0; fill_requests_done_q<=0;
                half_issued_q<=0; fill_complete_q<=0;
                buffer_position[producer_bank_q]<=producer_position_q;
                buffer_kh[producer_bank_q]<=producer_kh_q;
                for (integer col=0;col<4;col=col+1) begin
                    column_valid[producer_bank_q][col]<=
                        (integer'(producer_row_q)+integer'(producer_kh_q)>=1) &&
                        (integer'(producer_row_q)+integer'(producer_kh_q)<=14) &&
                        (integer'(producer_col_q)+col>=1) && (integer'(producer_col_q)+col<=14);
                    column_address_q[col]<=ADDR_W'(((integer'(producer_row_q)+integer'(producer_kh_q)-1)*14+
                                                 integer'(producer_col_q)+col-1)*32);
                end
            end
            if (filling_q) begin
                fill_complete_q<=completion_next;
                half_issued_q<=half_issued_q|request_fire;
                if (fill_step_done) begin
                    half_issued_q<=0;
                    if (fill_step_q==11) fill_requests_done_q<=1;
                    else fill_step_q<=fill_step_q+1'b1;
                end
                if (&completion_next) begin
                    filling_q<=0; published_q[producer_bank_q]<=1;
                    producer_bank_q<=!producer_bank_q;
                    if (producer_kh_q==2) begin
                        producer_kh_q<=0;
                        if (producer_position_q==194) producer_done_q<=1;
                        else begin
                            producer_position_q<=producer_position_q+2;
                            if (producer_col_q==12) begin
                                producer_col_q<=0; producer_row_q<=producer_row_q+1'b1;
                            end else producer_col_q<=producer_col_q+2;
                        end
                    end else producer_kh_q<=producer_kh_q+1'b1;
                end
            end
            physical_reads<=physical_reads+64'(request_fire[0])+64'(request_fire[1]);
            if (&request_fire) dual_read_cycles<=dual_read_cycles+1'b1;
            for (integer p=0;p<2;p=p+1) begin
                case ({request_fire[p],response_fire[p]})
                    2'b10:tag_count_q[p]<=tag_count_q[p]+1'b1;
                    2'b01:tag_count_q[p]<=tag_count_q[p]-1'b1;
                    default: ;
                endcase
                if (request_fire[p]) begin
                    tag_record[p][tag_wr_q[p]]<=fill_record+5'(p);
                    tag_address[p][tag_wr_q[p]]<=p==0 ? rd0_req_addr : rd1_req_addr;
                    tag_wr_q[p]<=tag_wr_q[p]+1'b1;
                end
                if (response_fire[p]) begin

                    tag_rd_q[p]<=tag_rd_q[p]+1'b1;
                end
            end
        end
    end
endmodule
