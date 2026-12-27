`ifdef TF_TRACE
    // Observation only: tile life cycle of the Transformer endpoint and engine activity.
    integer tr_fd; initial tr_fd = $fopen("tf_trace.txt", "w");
    `define TEP dut.u_fullchain.u_transformer_core.u_weighted_layer.g_private_linear.u_endpoint.g_quad.parallel_endpoint
    always @(posedge clk) if (rst_n) begin
        if (dut.u_fullchain.u_transformer_core.weighted_start_valid && dut.u_fullchain.u_transformer_core.weighted_start_ready)
            $fwrite(tr_fd, "L %0d %0d\n", total_cycles, dut.u_fullchain.u_transformer_core.weighted_program_index);
        if (dut.u_fullchain.u_transformer_core.weighted_done) $fwrite(tr_fd, "E %0d\n", total_cycles);
        if (`TEP.begin_fire) $fwrite(tr_fd, "B %0d %0d %0d\n", total_cycles, `TEP.stage_begin_group_count, `TEP.stage_begin_output_count);
        if (`TEP.stage_done) $fwrite(tr_fd, "S %0d\n", total_cycles);
        if (`TEP.activate_fire) $fwrite(tr_fd, "V %0d\n", total_cycles);
        if (`TEP.start_fire) $fwrite(tr_fd, "R %0d\n", total_cycles);
        if (`TEP.done) $fwrite(tr_fd, "D %0d\n", total_cycles);
    end
    final $fclose(tr_fd);
`endif
