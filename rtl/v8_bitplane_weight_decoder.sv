`timescale 1ns/1ps

// Exact transport decoder for the EBPC-derived adjacent-plane XOR format.
// Arithmetic remains signed10. A record output writes all five staging
// stripes together, so decompression is not serialized back into five beats.
// ZCU102 defaults to the registered-ring path; legacy decoding remains an
// explicit ablation option. Two-clock II trades implicit-only peak rate for
// removal of the 512-bit variable-shift feedback at the 300MHz target.
module v8_bitplane_weight_decoder #(
    parameter integer RECORD_COUNT_W = 12,
    parameter integer REGISTERED_RING_DECODE = 1,
    parameter integer OUTPUT_COPIES = 0
)(
    input logic clk, rst_n, clear,
    input logic start,
    input logic [RECORD_COUNT_W-1:0] record_count,
    input logic s_valid,
    output logic s_ready,
    input logic [63:0] s_data,
    input logic s_last,
    output logic m_valid,
    input logic m_ready,
    output logic [319:0] m_record,
    output wire [((OUTPUT_COPIES>0)?OUTPUT_COPIES:1)*320-1:0] m_record_copies,
    output logic m_last,
    output wire m_restore,
    output logic busy, done, fault,
    output logic [31:0] input_beats, output_records
);
    generate if(REGISTERED_RING_DECODE!=0)begin:g_ring
        wire record_valid;
        v8_zcu102_bitplane_decoder #(.RECORD_COUNT_W(RECORD_COUNT_W),.OUTPUT_COPIES(OUTPUT_COPIES)) decoder(
            .clk(clk),.rst_n(rst_n),.clear(clear),.start(start),.record_count(record_count),
            .s_valid(s_valid),.s_ready(s_ready),.s_data(s_data),.s_last(s_last),
            .m_valid(record_valid),.m_ready(m_ready),.m_record(m_record),.m_last(m_last),.m_restore(m_restore),
            .m_record_copies(m_record_copies),
            .busy(busy),.done(done),.fault(fault),.input_beats(input_beats),.output_records(output_records));
        // Preserve the original public fail-closed interface on malformed data.
        assign m_valid=record_valid&&!fault;
    end else begin:g_legacy
    assign m_restore=1'b0; // the legacy decoder accepts 12'hB2C only
    logic active_q, input_last_q, parsed_last_q, fault_q;
    logic [511:0] words_q, words_next;
    logic [4:0] word_count_q, word_count_next;
    logic [RECORD_COUNT_W-1:0] remaining_q;
    logic [319:0] record_q, decoded_record;
    logic record_valid_q, record_last_q;
    logic [31:0] xor_plane [0:9];
    logic [31:0] bit_plane [0:9];
    logic header_ok, parse_valid, parse_fire, input_fire, output_fire;
    logic [4:0] record_words;
    logic final_shape_ok;
    // 2026-09-09: the last accepted AXI beat fixes the stream's final word.
    // Front consumption cannot change that word before the frame retires.
    // Capture its zero predicate before header decoding, removing the
    // record_words-selected 32-bit padding mux from the reservoir feedback.
    logic last_word_zero_q;
    integer literal_cursor;

    assign busy = active_q || record_valid_q;
    assign fault = fault_q;
    assign m_valid = record_valid_q && !fault_q;
    assign m_record = record_q;
    // Legacy ablation retains its original storage edge; only the registered
    // ring implementation creates physical local copies.
    for(genvar c=0;c<((OUTPUT_COPIES>0)?OUTPUT_COPIES:1);c++)begin:g_legacy_alias
        assign m_record_copies[c*320+:320]=(OUTPUT_COPIES>0)?record_q:320'd0;
    end
    assign m_last = record_last_q;
    assign output_fire = m_valid && m_ready;
    // Registered reservoir occupancy terminates downstream backpressure.
    // 2026-09-16: the reservoir and counters consume input_fire only in
    // the sequential branch guarded by rst_n && !clear && !start. Keeping
    // reset/clear in that branch and on the external READY removes their
    // redundant path through occupancy arithmetic and the 512-bit shifter.
    wire input_eligible = active_q && !input_last_q &&
                          !parsed_last_q && !fault_q && (word_count_q <= 14);
    assign s_ready = rst_n && !clear && input_eligible;
    assign input_fire = s_valid && input_eligible;

    always_comb begin
        header_ok = (words_q[31:20] == 12'hb2c);
        literal_cursor = 1;
        for (integer bit_index = 0; bit_index < 10; bit_index = bit_index+1) begin
            xor_plane[bit_index] = '0;
            case (words_q[bit_index*2 +: 2])
                2'd0: xor_plane[bit_index] = '0;
                2'd1: xor_plane[bit_index] = '1;
                2'd2: begin
                    xor_plane[bit_index] = words_q[literal_cursor*32 +: 32];
                    literal_cursor = literal_cursor+1;
                end
                default: header_ok = 1'b0;
            endcase
        end
        record_words = 5'(literal_cursor);
        bit_plane[9] = xor_plane[9];
        for (integer bit_index = 8; bit_index >= 0; bit_index = bit_index-1)
            bit_plane[bit_index] = xor_plane[bit_index] ^ bit_plane[bit_index+1];
        decoded_record = '0;
        for (integer lane = 0; lane < 32; lane = lane+1)
            for (integer bit_index = 0; bit_index < 10; bit_index = bit_index+1)
                decoded_record[lane*10+bit_index] = bit_plane[bit_index][lane];
    end

    assign final_shape_ok = input_last_q &&
        ((word_count_q == record_words) ||
         ((word_count_q == record_words+1) &&
          last_word_zero_q));
    assign parse_valid = active_q && !fault_q && !parsed_last_q &&
        (word_count_q != 0) && header_ok &&
        (word_count_q >= record_words) &&
        ((remaining_q != 1) || final_shape_ok);
    assign parse_fire = parse_valid && (!record_valid_q || m_ready);

    always_comb begin
        words_next = words_q;
        word_count_next = word_count_q;
        if (parse_fire) begin
            words_next = words_q >> (record_words*32);
            word_count_next = word_count_q-record_words;
        end
        if (input_fire) begin
            words_next = words_next |
                ({{448{1'b0}}, s_data} << (word_count_next*32));
            word_count_next = word_count_next+2;
        end
    end

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (!rst_n || clear) begin
            active_q <= 1'b0;
            input_last_q <= 1'b0;
            last_word_zero_q <= 1'b0;
            parsed_last_q <= 1'b0;
            fault_q <= 1'b0;
            words_q <= '0;
            word_count_q <= '0;
            remaining_q <= '0;
            record_valid_q <= 1'b0;
            record_last_q <= 1'b0;
            record_q <= '0;
            input_beats <= '0;
            output_records <= '0;
        end else if (start) begin
            active_q <= 1'b1;
            input_last_q <= 1'b0;
            last_word_zero_q <= 1'b0;
            parsed_last_q <= 1'b0;
            fault_q <= busy || (record_count == 0);
            words_q <= '0;
            word_count_q <= '0;
            remaining_q <= record_count;
            record_valid_q <= 1'b0;
            record_last_q <= 1'b0;
            input_beats <= '0;
            output_records <= '0;
        end else begin
            words_q <= words_next;
            word_count_q <= word_count_next;
            if (input_fire) begin
                input_beats <= input_beats+1;
                if (s_last) begin
                    input_last_q <= 1'b1;
                    last_word_zero_q <= (s_data[63:32] == 0);
                end
            end
            if (output_fire) begin
                record_valid_q <= 1'b0;
                output_records <= output_records+1;
                if (record_last_q) begin
                    active_q <= 1'b0;
                    done <= 1'b1;
                end
            end
            if (parse_fire) begin
                record_q <= decoded_record;
                record_valid_q <= 1'b1;
                record_last_q <= (remaining_q == 1);
                remaining_q <= remaining_q-1;
                if (remaining_q == 1) parsed_last_q <= 1'b1;
            end
            if (active_q && !parsed_last_q && (word_count_q != 0)) begin
                if (!header_ok) fault_q <= 1'b1;
                if (input_last_q && header_ok &&
                    ((word_count_q < record_words) ||
                     ((remaining_q == 1) && !final_shape_ok)))
                    fault_q <= 1'b1;
            end
            if (active_q && input_last_q && !parsed_last_q &&
                (word_count_q == 0)) fault_q <= 1'b1;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    property p_output_hold;
        @(posedge clk) disable iff (!rst_n || clear)
        m_valid && !m_ready |=> m_valid && $stable({m_record,m_last});
    endproperty
    assert property (p_output_hold) else $fatal(1,"V8_BPC_RECORD_CHANGED_WHILE_STALLED");
    always @(posedge clk) if (rst_n && !clear) begin
        if (word_count_q > 16) $fatal(1,"V8_BPC_RESERVOIR_OVERFLOW");
        if (parse_fire && remaining_q == 0) $fatal(1,"V8_BPC_RECORD_UNDERFLOW");
        if (input_fire && parsed_last_q) $fatal(1,"V8_BPC_INPUT_AFTER_FINAL_RECORD");
        if (input_last_q && (word_count_q != 0) &&
            (last_word_zero_q !== (words_q[(word_count_q-1)*32 +: 32] == 0)))
            $fatal(1,"V8_BPC_LAST_WORD_CERTIFICATE_MISMATCH");
        if (final_shape_ok !== (input_last_q &&
            ((word_count_q == record_words) ||
             ((word_count_q == record_words+1) &&
              (words_q[record_words*32 +: 32] == 0)))))
            $fatal(1,"V8_BPC_FINAL_SHAPE_CERTIFICATE_MISMATCH");
    end
    // synthesis translate_on
`endif
    end endgenerate
endmodule
