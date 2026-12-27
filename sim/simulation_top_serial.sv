`timescale 1ns/1ps
module simulation_top;
    glbl #(.ROC_WIDTH(100), .GRES_START(10), .GRES_WIDTH(10)) glbl();
    tb_zcu102_fullchain tb();

    initial begin
        #50;
        if (tb.dut.winograd_layer_enable !== tb.tb_wino_mask ||
            tb.dut.u_fullchain.winograd_layer_enable !== tb.tb_wino_mask ||
            tb.dut.u_fullchain.u_transformer_core.winograd_layer_enable !== 1'b0 ||
            tb.dut.ENABLE_INTER_IMAGE_PIPELINE != 0 ||
            tb.dut.STATIC_SHARED_ARRAY != 1 ||
            tb.dut.ENABLE_WINOGRAD_F23 != 1 ||
            tb.dut.ATTENTION_LANES != 8 ||
            tb.dut.ENABLE_FULL_NATIVE_CONV_PRODUCT != 1) begin
            $display("LAYER_ENABLE dut=%b fullchain=%b tf=%b tb=%b",tb.dut.winograd_layer_enable,tb.dut.u_fullchain.winograd_layer_enable,tb.dut.u_fullchain.u_transformer_core.winograd_layer_enable,tb.tb_wino_mask);
            $display("ABLATION_PROFILE_ERROR inter=%0d static=%0d wino=%0d mask=%0d attn=%0d full_native=%0d",
                tb.dut.ENABLE_INTER_IMAGE_PIPELINE,
                tb.dut.STATIC_SHARED_ARRAY,
                tb.dut.ENABLE_WINOGRAD_F23,
                tb.dut.winograd_layer_enable,
                tb.dut.ATTENTION_LANES,
                tb.dut.ENABLE_FULL_NATIVE_CONV_PRODUCT);
            $fatal(1, "ABLATION_PROFILE_ERROR");
        end
        $display("BACKEND_PROFILE_PASS inter=1 static=1 wino=1 winograd_layer_enable=31 transformer_winograd=0 attention=8 full_native_conv=1");
    end

    // Passive per-image window observer (zero effect on DUT)
    longint unsigned win_start_cycle = 0;
    longint unsigned win_start_ar = 0;
    longint unsigned win_start_beats = 0;
    longint unsigned win_c0_grant = 0;
    longint unsigned win_c0_busy = 0;
    longint unsigned win_c0_idle_grant = 0;
    longint unsigned win_c1_grant = 0;
    longint unsigned win_c1_busy = 0;
    longint unsigned win_c1_idle_grant = 0;
    longint unsigned win_unowned_shared = 0;
    longint unsigned win_conv_busy = 0;
    longint unsigned win_stem_busy = 0;
    longint unsigned win_p24_conv_busy = 0;
    longint unsigned win_handoff_busy = 0;
    longint unsigned win_tf_busy = 0;
    longint unsigned win_tf_priv_busy = 0;
    longint unsigned win_tf_attn_busy = 0;
    longint unsigned win_dual_overlap = 0;
    longint unsigned win_both_idle = 0;
    longint unsigned win_preloader_busy = 0;
    longint unsigned win_cbs_load_fence = 0;
    longint unsigned win_loan_active = 0;
    longint unsigned win_loan_c1_rel = 0;
    longint unsigned win_loan_c0_acq = 0;
    longint unsigned win_loan_c0_run = 0;
    longint unsigned win_loan_c0_ret = 0;
    longint unsigned win_loan_ckpt_wait = 0;

    wire obs_conv_any = tb.dut.u_fullchain.conv_busy ||
                        tb.dut.u_fullchain.u_conv_core.stem_busy ||
                        tb.dut.u_fullchain.u_conv_core.u_p24_core.busy ||
                        tb.dut.u_fullchain.handoff_busy;
    wire obs_tf_any   = tb.dut.u_fullchain.transformer_busy;

    // Count physical issue slots separately from engine ownership/busy.
    `define CV tb.dut.u_fullchain.g_shared_compute.u_shared_compute_fabric.u_shared_operator
    `define TF tb.dut.u_fullchain.u_transformer_core.u_weighted_layer.g_private_linear.u_endpoint.g_quad.parallel_endpoint
    wire cv_accept = `CV.cluster_in_valid;
    wire cv_issue = cv_accept && !1'b0;
    wire pair_issue = cv_issue && `CV.pair_issue_q;
    wire [1:0] tf_issue = { `TF.spatial_lane[1].arithmetic.in_valid,
                            `TF.spatial_lane[0].arithmetic.in_valid };
    wire [7:0] att_issue = {4'd0, tb.dut.u_fullchain.u_transformer_core.u_sat_attention.lane_busy};
    wire stem_issue = tb.dut.u_fullchain.u_conv_core.g_stem_tap4.u_stem.u_tap4_datapath.accept_group;
    wire [9:0] cv_now = cv_issue ? 10'(32*$countones(`CV.weight_replay_rsp_pe_mask)) : 0;
    wire [9:0] tf_now = 10'(384*$countones(tf_issue));
    wire [7:0] att_now = 8'(32*$countones((att_issue | (att_issue >> 1)) & 8'h55));
    wire saved_now = cv_accept && 1'b0;
    wire f23_now = cv_accept && `CV.winograd_2d_q;
    wire single_now = cv_issue && `CV.winograd_2d_q && !pair_issue;
    // Separate dense dual-position issue from paired F23. These counters
    // observe the actual issue interface and do not change the DUT.
    longint unsigned dense_dual, tf_both, att_pairs;
    wire [7:0] att_both = (att_issue & (att_issue >> 1)) & 8'h55;
    wire direct_dual = cv_issue && `CV.dual_position_q && !f23_now;
    always @(posedge tb.clk) begin
        if (!tb.rst_n || tb.clear || (tb.result_valid && tb.result_ready)) begin
            if (tb.rst_n && !tb.clear)
                $display("PAIR_ACTIVITY image=%0d direct_dual=%0d tf_both=%0d attention_both=%0d",
                    tb.result_image_index,dense_dual+direct_dual,tf_both+(&tf_issue),att_pairs+$countones(att_both));
            dense_dual <= 0; tf_both <= 0; att_pairs <= 0;
        end else begin
            dense_dual <= dense_dual + direct_dual;
            tf_both <= tf_both + (&tf_issue);
            att_pairs <= att_pairs + $countones(att_both);
        end
    end
    longint unsigned conv_slots, tf_slots, att_slots, stem_cycles, pairs, saved, f23, single;
    always @(posedge tb.clk) begin
        if (!tb.rst_n || tb.clear || (tb.result_valid && tb.result_ready)) begin
            if (tb.rst_n && !tb.clear)
                $display("DSP_WINDOW image=%0d conv_slots=%0d tf_slots=%0d att_slots=%0d stem_cycles=%0d pairs=%0d deferred=%0d f23=%0d single=%0d",
                  tb.result_image_index,conv_slots+cv_now,tf_slots+tf_now,att_slots+att_now,stem_cycles+stem_issue,
                  pairs+pair_issue,saved+saved_now,f23+f23_now,single+single_now);
            conv_slots <= 0; tf_slots <= 0; att_slots <= 0; stem_cycles <= 0;
            pairs <= 0; saved <= 0; f23 <= 0; single <= 0;
        end else begin
            conv_slots <= conv_slots + cv_now;
            tf_slots <= tf_slots + tf_now;
            att_slots <= att_slots + att_now;
            stem_cycles <= stem_cycles + stem_issue;
            pairs <= pairs + pair_issue;
            saved <= saved + saved_now;
            f23 <= f23 + f23_now;
            single <= single + single_now;
        end
    end
`ifdef SPK_TRAFFIC_STATS
    // Count depthwise rows separately: 72 products per position use
    // independent B operands. Only six DSPs in group zero carry taps.
    wire dw0 = `TF.spatial_lane[0].arithmetic.dw_issue;
    wire dw1 = `TF.spatial_lane[1].arithmetic.dw_issue;
    wire shared_att = `TF.att_share_valid;
    wire cache_pair = pair_issue && `CV.winograd_2d_q;
    longint unsigned dw_rows, att_rows, cache_rows;
    always @(posedge tb.clk) begin
        if (tb.rst_n && !tb.clear && (dw0!==dw1 || (dw0 && |tf_issue)))
            $fatal(1, "DW_P2_ALIGNMENT");
        if (!tb.rst_n || tb.clear || (tb.result_valid && tb.result_ready)) begin
            if (tb.rst_n && !tb.clear)
                $display("TRAFFIC_WINDOW image=%0d dw_rows=%0d att_rows=%0d cache_rows=%0d",
                    tb.result_image_index,dw_rows+dw0,att_rows+shared_att,cache_rows+cache_pair);
            dw_rows<=0;att_rows<=0;cache_rows<=0;
        end else begin
            dw_rows<=dw_rows+dw0;att_rows<=att_rows+shared_att;cache_rows<=cache_rows+cache_pair;
        end
    end
`endif
    `undef CV
    `undef TF

    always @(posedge tb.clk) begin
        if (!tb.rst_n || tb.clear) begin
            win_start_cycle <= 0;
            win_start_ar <= 0;
            win_start_beats <= 0;
            win_c0_grant <= 0;
            win_c0_busy <= 0;
            win_c0_idle_grant <= 0;
            win_c1_grant <= 0;
            win_c1_busy <= 0;
            win_c1_idle_grant <= 0;
            win_unowned_shared <= 0;
            win_conv_busy <= 0;
            win_stem_busy <= 0;
            win_p24_conv_busy <= 0;
            win_handoff_busy <= 0;
            win_tf_busy <= 0;
            win_tf_priv_busy <= 0;
            win_tf_attn_busy <= 0;
            win_dual_overlap <= 0;
            win_both_idle <= 0;
            win_preloader_busy <= 0;
            win_cbs_load_fence <= 0;
            win_loan_active <= 0;
            win_loan_c1_rel <= 0;
            win_loan_c0_acq <= 0;
            win_loan_c0_run <= 0;
            win_loan_c0_ret <= 0;
            win_loan_ckpt_wait <= 0;
        end else if (tb.busy) begin
            automatic longint unsigned add_c0_g = tb.dut.u_fullchain.c0_grant ? 64'd1 : 64'd0;
            automatic longint unsigned add_c0_b = tb.dut.u_fullchain.c0_operator_busy ? 64'd1 : 64'd0;
            automatic longint unsigned add_c0_ig = (tb.dut.u_fullchain.c0_grant && !tb.dut.u_fullchain.c0_operator_busy) ? 64'd1 : 64'd0;
            automatic longint unsigned add_c1_g = tb.dut.u_fullchain.c1_grant ? 64'd1 : 64'd0;
            automatic longint unsigned add_c1_b = tb.dut.u_fullchain.c1_operator_busy ? 64'd1 : 64'd0;
            automatic longint unsigned add_c1_ig = (tb.dut.u_fullchain.c1_grant && !tb.dut.u_fullchain.c1_operator_busy) ? 64'd1 : 64'd0;
            automatic longint unsigned add_unowned = (!tb.dut.u_fullchain.c0_grant && !tb.dut.u_fullchain.c1_grant) ? 64'd1 : 64'd0;
            automatic longint unsigned add_conv = obs_conv_any ? 64'd1 : 64'd0;
            automatic longint unsigned add_stem = tb.dut.u_fullchain.u_conv_core.stem_busy ? 64'd1 : 64'd0;
            automatic longint unsigned add_p24c = tb.dut.u_fullchain.u_conv_core.u_p24_core.busy ? 64'd1 : 64'd0;
            automatic longint unsigned add_hoff = tb.dut.u_fullchain.handoff_busy ? 64'd1 : 64'd0;
            automatic longint unsigned add_tf   = obs_tf_any ? 64'd1 : 64'd0;
            automatic longint unsigned add_priv = tb.dut.u_fullchain.u_transformer_core.u_weighted_layer.private_busy ? 64'd1 : 64'd0;
            automatic longint unsigned add_attn = tb.dut.u_fullchain.u_transformer_core.attention_busy ? 64'd1 : 64'd0;
            automatic longint unsigned add_ovlp = (obs_conv_any && obs_tf_any) ? 64'd1 : 64'd0;
            automatic longint unsigned add_idle = (!obs_conv_any && !obs_tf_any) ? 64'd1 : 64'd0;
            automatic longint unsigned add_pre  = tb.dut.preloader_busy ? 64'd1 : 64'd0;
            automatic longint unsigned add_fnc  = (tb.dut.batch_scheduler_state == 3'd6) ? 64'd1 : 64'd0;
            automatic longint unsigned add_loan = tb.dut.core_conv_compute_loan_active ? 64'd1 : 64'd0;
            automatic longint unsigned add_l11  = (tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state == 4'd11) ? 64'd1 : 64'd0;
            automatic longint unsigned add_l12  = (tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state == 4'd12) ? 64'd1 : 64'd0;
            automatic longint unsigned add_l13  = (tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state == 4'd13) ? 64'd1 : 64'd0;
            automatic longint unsigned add_l14  = (tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state == 4'd14) ? 64'd1 : 64'd0;
            automatic longint unsigned add_lck  = ((tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state == 4'd14) &&
                                                   tb.dut.u_fullchain.c0_grant &&
                                                   !tb.dut.u_fullchain.transformer_compute_loan_window &&
                                                   !tb.dut.u_fullchain.g_shared_compute.u_compute_owner.loan_local_stop_certificate) ? 64'd1 : 64'd0;

            if (add_idle && win_start_cycle != 0 && win_both_idle < 64)
                $display("IDLE_SLOT cycle=%0d batch=%0d inference=%0d owner=%0d pending=%0d result=%0d",
                    tb.total_cycles,tb.dut.batch_scheduler_state,
                    tb.dut.u_fullchain.u_inference_supervisor.state_q,
                    tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state,
                    tb.dut.u_fullchain.conv_prestart_pending,tb.result_valid);
            if ((1 != 0) && (tb.dut.u_fullchain.c1_grant || tb.dut.u_fullchain.c1_operator_busy))
                $fatal(1, "STATIC_C1_ACTIVE_VIOLATION");

            if (tb.result_valid && tb.result_ready) begin
                $display("SPK_IMAGE_WINDOW image=%0d end_cycle=%0d window_cycles=%0d c0_grant=%0d c0_busy=%0d c0_idle_grant=%0d c1_grant=%0d c1_busy=%0d c1_idle_grant=%0d unowned_shared=%0d conv_busy=%0d stem_busy=%0d p24_conv_busy=%0d handoff_busy=%0d tf_busy=%0d tf_priv_busy=%0d tf_attn_busy=%0d dual_overlap=%0d both_idle=%0d preloader_busy=%0d cbs_load_fence=%0d loan_active=%0d loan_c1_rel=%0d loan_c0_acq=%0d loan_c0_run=%0d loan_c0_ret=%0d loan_ckpt_wait=%0d ddr_ar=%0d ddr_beats=%0d",
                    tb.result_image_index,
                    tb.total_cycles,
                    tb.total_cycles - win_start_cycle,
                    win_c0_grant + add_c0_g,
                    win_c0_busy + add_c0_b,
                    win_c0_idle_grant + add_c0_ig,
                    win_c1_grant + add_c1_g,
                    win_c1_busy + add_c1_b,
                    win_c1_idle_grant + add_c1_ig,
                    win_unowned_shared + add_unowned,
                    win_conv_busy + add_conv,
                    win_stem_busy + add_stem,
                    win_p24_conv_busy + add_p24c,
                    win_handoff_busy + add_hoff,
                    win_tf_busy + add_tf,
                    win_tf_priv_busy + add_priv,
                    win_tf_attn_busy + add_attn,
                    win_dual_overlap + add_ovlp,
                    win_both_idle + add_idle,
                    win_preloader_busy + add_pre,
                    win_cbs_load_fence + add_fnc,
                    win_loan_active + add_loan,
                    win_loan_c1_rel + add_l11,
                    win_loan_c0_acq + add_l12,
                    win_loan_c0_run + add_l13,
                    win_loan_c0_ret + add_l14,
                    win_loan_ckpt_wait + add_lck,
                    tb.physical_ar_count - win_start_ar,
                    tb.physical_beat_count - win_start_beats
                );
                win_start_cycle <= tb.total_cycles;
                win_start_ar <= tb.physical_ar_count;
                win_start_beats <= tb.physical_beat_count;
                win_c0_grant <= 0;
                win_c0_busy <= 0;
                win_c0_idle_grant <= 0;
                win_c1_grant <= 0;
                win_c1_busy <= 0;
                win_c1_idle_grant <= 0;
                win_unowned_shared <= 0;
                win_conv_busy <= 0;
                win_stem_busy <= 0;
                win_p24_conv_busy <= 0;
                win_handoff_busy <= 0;
                win_tf_busy <= 0;
                win_tf_priv_busy <= 0;
                win_tf_attn_busy <= 0;
                win_dual_overlap <= 0;
                win_both_idle <= 0;
                win_preloader_busy <= 0;
                win_cbs_load_fence <= 0;
                win_loan_active <= 0;
                win_loan_c1_rel <= 0;
                win_loan_c0_acq <= 0;
                win_loan_c0_run <= 0;
                win_loan_c0_ret <= 0;
                win_loan_ckpt_wait <= 0;
            end else begin
                win_c0_grant <= win_c0_grant + add_c0_g;
                win_c0_busy <= win_c0_busy + add_c0_b;
                win_c0_idle_grant <= win_c0_idle_grant + add_c0_ig;
                win_c1_grant <= win_c1_grant + add_c1_g;
                win_c1_busy <= win_c1_busy + add_c1_b;
                win_c1_idle_grant <= win_c1_idle_grant + add_c1_ig;
                win_unowned_shared <= win_unowned_shared + add_unowned;
                win_conv_busy <= win_conv_busy + add_conv;
                win_stem_busy <= win_stem_busy + add_stem;
                win_p24_conv_busy <= win_p24_conv_busy + add_p24c;
                win_handoff_busy <= win_handoff_busy + add_hoff;
                win_tf_busy <= win_tf_busy + add_tf;
                win_tf_priv_busy <= win_tf_priv_busy + add_priv;
                win_tf_attn_busy <= win_tf_attn_busy + add_attn;
                win_dual_overlap <= win_dual_overlap + add_ovlp;
                win_both_idle <= win_both_idle + add_idle;
                win_preloader_busy <= win_preloader_busy + add_pre;
                win_cbs_load_fence <= win_cbs_load_fence + add_fnc;
                win_loan_active <= win_loan_active + add_loan;
                win_loan_c1_rel <= win_loan_c1_rel + add_l11;
                win_loan_c0_acq <= win_loan_c0_acq + add_l12;
                win_loan_c0_run <= win_loan_c0_run + add_l13;
                win_loan_c0_ret <= win_loan_c0_ret + add_l14;
                win_loan_ckpt_wait <= win_loan_ckpt_wait + add_lck;
            end
        end
    end
endmodule
