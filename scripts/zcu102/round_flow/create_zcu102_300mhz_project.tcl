# Recreate the ZCU102 300 MHz Vivado project cleanly on any PC from repo files.
if {![info exists repo_root]} {
    set repo_root [file normalize [file join [file dirname [info script]] ../../..]]
}
if {![info exists output]} {
    error "Set output variable before sourcing create_zcu102_300mhz_project.tcl"
}
set flow_dir [file normalize [file dirname [info script]]]
set proj_dir "$output/project"
file mkdir $output
file mkdir $proj_dir

create_project spikformer_zcu102 $proj_dir -part xczu9eg-ffvb1156-2-e -force
set_property board_part xilinx.com:zcu102:part0:3.4 [current_project]
set_property target_language Verilog [current_project]

set rtl_sources [list \
    "$repo_root/rtl/v5_axi64_burst_stream_reader.sv" \
    "$repo_root/rtl/v5_axi64_read_phase_owner_mux.sv" \
    "$repo_root/rtl/v5_axi_read_record512_adapter.sv" \
    "$repo_root/rtl/v5_conv_stem16_snn_core.sv" \
    "$repo_root/rtl/v5_conv_stem16_tap4_snn_core.sv" \
    "$repo_root/rtl/v5_exact_common_event_dual_weight_dsp_pack_group4.sv" \
    "$repo_root/rtl/v5_op05_exact_p8_tail_array.sv" \
    "$repo_root/rtl/v5_op05_p24p8_e32_result_path.sv" \
    "$repo_root/rtl/v5_p24_activation_replay_shell.sv" \
    "$repo_root/rtl/v9_acc4x12.sv" \
    "$repo_root/rtl/v9_sat_event_lane.sv" \
    "$repo_root/rtl/v9_sat_attention_subsystem.sv" \
    "$repo_root/rtl/v10_axi_r_slice.sv" \
    "$repo_root/rtl/v13_tf_bitplane_decoder.sv" \
    "$repo_root/rtl/v13_tf_stream_port.sv" \
    "$repo_root/rtl/v13_tf_stream_refill.sv" \
    "$repo_root/rtl/v10_raster_pair_feeder.sv" \
    "$repo_root/rtl/v5_p24_batch_result_postprocess.sv" \
    "$repo_root/rtl/v5_p24_batch_result_store_router.sv" \
    "$repo_root/rtl/v5_p24_compact_tile_streamer.sv" \
    "$repo_root/rtl/v5_p24_compact_weight_refill_engine.sv" \
    "$repo_root/rtl/v5_p24_compact_weight_refill_frontend.sv" \
    "$repo_root/rtl/v5_p24_compact_weight_tile_staged_buffer.sv" \
    "$repo_root/rtl/v5_p24_conv_banked_window_provider.sv" \
    "$repo_root/rtl/v5_p24_conv_compact_weight_axi_service.sv" \
    "$repo_root/rtl/v5_p24_conv_descriptor_loader.sv" \
    "$repo_root/rtl/v5_p24_conv_exact_event_support_sidecar.sv" \
    "$repo_root/rtl/v5_p24_conv_frame_store.sv" \
    "$repo_root/rtl/v5_p24_conv_q6_identity_store.sv" \
    "$repo_root/rtl/v5_p24_conv_q6_identity_store_signed12.sv" \
    "$repo_root/rtl/v5_p24_conv_snn_core.sv" \
    "$repo_root/rtl/v5_p24_conv_stage12_chain.sv" \
    "$repo_root/rtl/v5_p24_conv_stage12_supervisor.sv" \
    "$repo_root/rtl/v5_p24_conv_weight_op_remap.sv" \
    "$repo_root/rtl/v5_p24_dual_compute_owner_supervisor.sv" \
    "$repo_root/rtl/v5_p24_dual_context_store.sv" \
    "$repo_root/rtl/v5_p24_dual_core_fullchain.sv" \
    "$repo_root/rtl/v5_p24_dual_core_inference_supervisor.sv" \
    "$repo_root/rtl/v5_p24_gap_vector_accumulator.sv" \
    "$repo_root/rtl/v5_p24_local_activation_provider.sv" \
    "$repo_root/rtl/v5_p24_local_replay_operator.sv" \
    "$repo_root/rtl/v5_p24_production_axi_lite_top.sv" \
    "$repo_root/rtl/v5_p24_production_pipeline.sv" \
    "$repo_root/rtl/v5_p24_q6_identity_store.sv" \
    "$repo_root/rtl/v5_p24_result_identity_join.sv" \
    "$repo_root/rtl/v5_p24_shared_replay_compute_fabric.sv" \
    "$repo_root/rtl/v5_p24_stage1_crop_controller.sv" \
    "$repo_root/rtl/v5_p24_stage2_to_stage3_repacker.sv" \
    "$repo_root/rtl/v5_p24_stage3_downsample_activation_provider.sv" \
    "$repo_root/rtl/v5_p24_stem_ddr_preloader.sv" \
    "$repo_root/rtl/v5_p24_stem_phase_packer.sv" \
    "$repo_root/rtl/v5_p24_stem_stripe_buffer.sv" \
    "$repo_root/rtl/v5_p24_tiled_activation_store.sv" \
    "$repo_root/rtl/v5_p24_top5_reducer.sv" \
    "$repo_root/rtl/v5_p24_transformer_external_weight_streamer.sv" \
    "$repo_root/rtl/v5_p24_transformer_program_adapter.sv" \
    "$repo_root/rtl/v5_p24_transformer_snn_core.sv" \
    "$repo_root/rtl/v5_p24_transformer_supervisor.sv" \
    "$repo_root/rtl/v5_p24_transformer_weighted_layer.sv" \
    "$repo_root/rtl/v5_rgb_stem16_tap4_datapath.sv" \
    "$repo_root/rtl/v5_rgb_stem16_vector_datapath.sv" \
    "$repo_root/rtl/v5_spike_replay_pe_cluster.sv" \
    "$repo_root/rtl/v5_stage1_spike_assembly_buffer.sv" \
    "$repo_root/rtl/v5_stage1_stripe_schedule.sv" \
    "$repo_root/rtl/v5_transformer_program_rom.sv" \
    "$repo_root/rtl/v8_bitplane_axi_reader.sv" \
    "$repo_root/rtl/v8_bitplane_weight_decoder.sv" \
    "$repo_root/rtl/v8_bitplane_weight_lookup.sv" \
    "$repo_root/rtl/v8_f23_p61_activation_provider.sv" \
    "$repo_root/rtl/v8_p24_continuous_batch_supervisor.sv" \
    "$repo_root/rtl/v8_p24_hp0_burst_token_arbiter_proto.sv" \
    "$repo_root/rtl/v8_tf_compact_bitplane_decoder.sv" \
    "$repo_root/rtl/v8_tf_dual_position_compute.sv" \
    "$repo_root/rtl/v8_tf_fourbank_activation_store.sv" \
    "$repo_root/rtl/v8_tf_private_linear_endpoint.sv" \
    "$repo_root/rtl/v8_zcu102_bitplane_decoder.sv" \
    "$repo_root/rtl/v8_zcu102_encoded_tile_cache.sv" \
    "$repo_root/rtl/v8_zcu102_parallel_linear.sv" \
    "$repo_root/rtl/v5_p24_production_bd_wrapper.v" \
    "$repo_root/rtl/v8_zcu102_weight_cache_map.sv" \
]
add_files -norecurse -fileset sources_1 $rtl_sources
foreach df [list \
    "$repo_root/rtl/v8_zcu102_weight_cache_map.sv"
] {
    set fobj [get_files -quiet $df]
    if {[llength $fobj] > 0} {
        set_property is_enabled false $fobj
    }
}
update_compile_order -fileset sources_1

set bd_dst_dir "$proj_dir/spikformer_zcu102.srcs/sources_1/bd/zcu102_system"
file mkdir $bd_dst_dir
file copy -force "$flow_dir/zcu102_system.bd" "$bd_dst_dir/zcu102_system.bd"
set bd_file [read_bd "$bd_dst_dir/zcu102_system.bd"]
open_bd_design $bd_file
# The archived BD has legacy borrowing enabled. Override its
# persisted parameters on every build, including a clean project.

source "$flow_dir/dual_config.tcl"
validate_bd_design -force
save_bd_design
generate_target all $bd_file
set wrapper [make_wrapper -files $bd_file -top]
add_files -norecurse $wrapper
set_property top zcu102_system_wrapper [current_fileset]
close_bd_design [get_bd_designs zcu102_system]
create_ip_run $bd_file

file copy -force "$flow_dir/input_jitter.xdc" "$output/input_jitter.xdc"
add_files -fileset constrs_1 -norecurse "$output/input_jitter.xdc"
set_property PROCESSING_ORDER LATE [get_files "$output/input_jitter.xdc"]
set_property USED_IN_SYNTHESIS false [get_files "$output/input_jitter.xdc"]

file copy -force "$flow_dir/core_ooc.xdc" "$output/core_ooc.xdc"
file copy -force "$flow_dir/core_ooc_pre.tcl" "$output/core_ooc_pre.tcl"
file copy -force "$flow_dir/core_ooc_post.tcl" "$output/core_ooc_post.tcl"
file copy -force "$flow_dir/jitter_check_hook.tcl" "$output/jitter_check_hook.tcl"
file copy -force "$flow_dir/spatial_locality_hook.tcl" "$output/spatial_locality_hook.tcl"
file copy -force "$flow_dir/strict_bitstream_gate.tcl" "$output/strict_bitstream_gate.tcl"

update_compile_order -fileset sources_1
