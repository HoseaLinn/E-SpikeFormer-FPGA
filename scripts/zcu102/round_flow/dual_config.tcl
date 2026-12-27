source "[file dirname [file normalize [info script]]]/hp1_tf_port.tcl"
set core [get_bd_cells core]
foreach {k v} [list BUILD_ID $build_id ATTENTION_LANES 8 STATIC_SHARED_ARRAY 1 \
    ENABLE_PAIRED_CONV_BORROW 0 ENABLE_DEDICATED_CONV_REPLAY 0 \
    ENABLE_LOAN_WEIGHT_PREFETCH 0 ENABLE_WINOGRAD_F23 1 ENABLE_CONV_DUAL_POSITION 1 \
    ENABLE_FULL_NATIVE_CONV_PRODUCT 1 ENABLE_R9_DSP_PAIR 1 ENABLE_R8_ZERO_HOLD 1 \
    ENABLE_INTER_IMAGE_PIPELINE 1 ENABLE_EARLY_CONV_PRESTART 1 TF_PRIVATE_SPATIAL_LANES 2] {
    set_property CONFIG.$k $v $core
    set got [get_property CONFIG.$k $core]
    if {[regexp {^"([01]+)"$} $got -> bits]} {set got [expr 0b$bits]}
    if {$got != $v} {error "BD parameter mismatch $k: $got vs $v"}
    puts "DUAL_CONFIG $k=$got"
}
