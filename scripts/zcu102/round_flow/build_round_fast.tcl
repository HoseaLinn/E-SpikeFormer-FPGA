# ZCU102 implementation with optional incremental placement or checkpoint restart.
# Margin, if requested, is additional setup uncertainty only during optimization.
set flow_dir    [file normalize [file dirname [info script]]]
set repo_root   [file normalize [file join $flow_dir ../../..]]
set ::env(SPK_REPO_ROOT) $repo_root
if {![info exists ::env(SPK_TF_BRAM_ROWS)]} { set ::env(SPK_TF_BRAM_ROWS) 1 }
set round_tag   [expr {[info exists ::env(SPK_ROUND_TAG)]   ? $::env(SPK_ROUND_TAG)   : "zcu102_300mhz"}]
set build_id    [expr {[info exists ::env(SPK_BUILD_ID)]    ? $::env(SPK_BUILD_ID)    : "0x26122611"}]
set max_threads [expr {[info exists ::env(SPK_MAX_THREADS)] ? int($::env(SPK_MAX_THREADS)) : 8}]
set impl_thr    [expr {[info exists ::env(SPK_IMPL_THREADS)] ? int($::env(SPK_IMPL_THREADS)) : 4}]
set output      [expr {[info exists ::env(SPK_BUILD_DIR)]   ? $::env(SPK_BUILD_DIR)   : "$repo_root/local_builds/$round_tag"}]
set ref_dcp     [expr {[info exists ::env(SPK_REF_DCP)]     ? $::env(SPK_REF_DCP)     : ""}]
set placed_in   [expr {[info exists ::env(SPK_FROM_PLACED_DCP)] ? $::env(SPK_FROM_PLACED_DCP) : ""}]
set opt_in      [expr {[info exists ::env(SPK_FROM_OPT_DCP)]    ? $::env(SPK_FROM_OPT_DCP)    : ""}]

file mkdir $output
set_param general.maxThreads $max_threads
set use_inc 0

proc assess_place {step limit} {
    set fails [get_timing_paths -max_paths 4096 -setup -nworst 1 -slack_lesser_than 0.0]
    set tns 0.0
    foreach t $fails {set tns [expr {$tns+[get_property SLACK $t]}]}
    puts "SCREEN step=$step TNS=$tns count=[llength $fails]"
    if {[info exists ::env(SPK_SCREEN_$step)]} {set limit [set ::env(SPK_SCREEN_$step)]}
    if {$tns < -$limit} {puts "SCREEN_REJECT $step"; exit 0}
}

if {[info exists ::env(SPK_FROM_PHYSOPT_DCP)]} {
    set_param general.maxThreads $impl_thr
    open_checkpoint $::env(SPK_FROM_PHYSOPT_DCP)
    # A placement-only guard band can be present in the saved checkpoint.
    # Restore the native jitter-derived uncertainty for the reference route.
    if {[info exists ::env(SPK_PLACE_GUARD_IN_DCP)]} {
        set_clock_uncertainty -setup 0.0 [get_clocks clk_out1_zcu102_system_clock_gen_0]
    }
    if {[get_property PART [current_design]] ne "xczu9eg-ffvb1156-2-e"} {error "Wrong part"}
} else {
if {$placed_in ne "" && [file isfile $placed_in]} {
    puts "=== RESUMING DIRECTLY FROM PLACED CHECKPOINT: $placed_in (threads=$impl_thr) ==="
    set_param general.maxThreads $impl_thr
    open_checkpoint $placed_in
    set roots [get_clocks -quiet -filter {IS_GENERATED == 0}]
    foreach c $roots {
        set jit [get_property INPUT_JITTER $c]
        if {$jit eq "" || abs($jit - 0.200) > 0.0001} {
            set_input_jitter $c 0.200
        }
    }
    if {[info exists ::env(SPK_APPLY_DELAYED_CE)]} {
        source "$flow_dir/enable_timing.tcl"
    }
    if {$ref_dcp ne "" && [file isfile $ref_dcp]} {
        report_incremental_reuse -file "$output/incremental_reuse_resumed_${round_tag}.rpt"
        set use_inc 1
    }

} else {
if {$opt_in ne "" && [file isfile $opt_in]} {
    puts "=== RESUMING DIRECTLY FROM POST-OPT CHECKPOINT: $opt_in (threads=$impl_thr) ==="
    set_param general.maxThreads $impl_thr
    open_checkpoint $opt_in
    set roots [get_clocks -quiet -filter {IS_GENERATED == 0}]
    foreach c $roots {
        set jit [get_property INPUT_JITTER $c]
        if {$jit eq "" || abs($jit - 0.200) > 0.0001} {
            set_input_jitter $c 0.200
        }
    }
} else {
if {[info exists ::env(SPK_FROM_SYNTH_DCP)]} {
    set_param general.maxThreads $impl_thr
    open_checkpoint $::env(SPK_FROM_SYNTH_DCP)
    if {[get_property PART [current_design]] ne "xczu9eg-ffvb1156-2-e"} {error "Wrong target part"}
} else {
set proj_path "$output/project/spikformer_zcu102.xpr"

if {![file isfile $proj_path]} {
    source "$flow_dir/create_zcu102_300mhz_project.tcl"
} else {
    set xpr_fp [open $proj_path r]
    set xpr_txt [read $xpr_fp]
    close $xpr_fp
    set xpr_changed 0
    while {[set m0 [string first "<MsgRule>" $xpr_txt]] >= 0} {
        set m1 [string first "</MsgRule>" $xpr_txt $m0]
        if {$m1 < 0} { break }
        set xpr_txt "[string range $xpr_txt 0 [expr {$m0 - 1}]][string range $xpr_txt [expr {$m1 + 10}] end]"
        set xpr_changed 1
    }
    if {$xpr_changed} {
        set xpr_wfp [open $proj_path w]
        puts -nonewline $xpr_wfp $xpr_txt
        close $xpr_wfp
        puts "  \[XPR_SANITIZED\] Removed MsgRule blocks from $proj_path"
    }
    open_project $proj_path
    open_bd_design [get_files zcu102_system.bd]

    source "$flow_dir/dual_config.tcl"
    validate_bd_design -force
    save_bd_design
    generate_target all [get_files zcu102_system.bd]
    close_bd_design [get_bd_designs zcu102_system]
}

set core_run [get_runs zcu102_system_core_0_synth_1]
set_property STEPS.SYNTH_DESIGN.TCL.PRE "$output/core_ooc_pre.tcl" $core_run
set_property STEPS.SYNTH_DESIGN.TCL.POST "$output/core_ooc_post.tcl" $core_run
set_property STEPS.SYNTH_DESIGN.ARGS.FLATTEN_HIERARCHY rebuilt [get_runs synth_1]

set pending_ip_runs {}
foreach r [get_runs *_synth_1] {
    set rname [get_property NAME $r]
    set prog  [get_property PROGRESS $r]
    if {$rname ne "zcu102_system_core_0_synth_1"} {
        if {$prog eq "100%" && [get_property NEEDS_REFRESH $r]} {
            set_property NEEDS_REFRESH false $r
        } elseif {$prog ne "100%"} {
            lappend pending_ip_runs $rname
        }
    }
}
if {[llength $pending_ip_runs] > 0} {
    launch_runs $pending_ip_runs -jobs $max_threads
    foreach ipr $pending_ip_runs {
        wait_on_run $ipr
        if {[get_property PROGRESS [get_runs $ipr]] ne "100%"} {
            error "Non-core BD IP OOC synthesis failed ($ipr)"
        }
    }
}

reset_run zcu102_system_core_0_synth_1
reset_run synth_1
if {[info exists ::env(SPK_SYNTH_INC_REF)]} {
    catch {set_property AUTO_INCREMENTAL_CHECKPOINT 0 [get_runs zcu102_system_core_0_synth_1]}
    if {[catch {set_property INCREMENTAL_CHECKPOINT $::env(SPK_SYNTH_INC_REF) [get_runs zcu102_system_core_0_synth_1]} e]} { puts "INC_REF_SET_FAILED $e" }
    if {[catch {set_property -name {STEPS.SYNTH_DESIGN.ARGS.INCREMENTAL_MODE} -value {default} -objects [get_runs zcu102_system_core_0_synth_1]} e]} { puts "INC_MODE_SET_FAILED $e" }
    puts "SYNTH_INCREMENTAL_REF $::env(SPK_SYNTH_INC_REF)"
} else {
    catch {set_property INCREMENTAL_CHECKPOINT {} [get_runs zcu102_system_core_0_synth_1]}
}
launch_runs zcu102_system_core_0_synth_1 -jobs $max_threads
wait_on_run zcu102_system_core_0_synth_1
if {[get_property PROGRESS [get_runs zcu102_system_core_0_synth_1]] ne "100%"} {
    error "core_0 OOC synthesis failed"
}

launch_runs synth_1 -jobs $max_threads
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
    error "synth_1 failed"
}

set_param general.maxThreads $impl_thr
open_run synth_1
write_checkpoint -force "$output/post_synth_${round_tag}.dcp"
}
report_utilization -file "$output/synth_utilization_${round_tag}.rpt"
report_utilization -hierarchical -hierarchical_depth 8 -file "$output/hier_synth.rpt"
set urpt_fp [open "$output/synth_utilization_${round_tag}.rpt" r]
set urpt_txt [read $urpt_fp]
close $urpt_fp
if {[regexp {\|\s*Block RAM Tile\s*\|\s*([0-9.]+)\s*\|} $urpt_txt -> bram_tiles]} {
    set spk_bram_guard [expr {[info exists ::env(SPK_BRAM_GUARD)] ? $::env(SPK_BRAM_GUARD) : 912.0}]
    if {$bram_tiles > $spk_bram_guard} {
        error "POST_SYNTH_BRAM_GUARD_ABORT: Block RAM Tile = $bram_tiles exceeds $spk_bram_guard!"
    }
}

file copy -force "$flow_dir/jitter_check_hook.tcl" "$output/jitter_check_hook.tcl"
source "$output/jitter_check_hook.tcl"
# The jitter hook also applies the six directed CE setup constraints.
opt_design -directive ExploreWithRemap
file copy -force "$flow_dir/spatial_locality_hook.tcl" "$output/spatial_locality_hook.tcl"
source "$output/spatial_locality_hook.tcl"
write_checkpoint -force "$output/post_opt_${round_tag}.dcp"
if {[info exists ::env(SPK_STOP_AFTER_OPT)]} { puts "STOP_AFTER_OPT"; exit 0 }
}

set use_inc 0
if {$ref_dcp ne "" && [file isfile $ref_dcp]} {
    puts "=== ACTIVATING INCREMENTAL IMPLEMENTATION (-force_incr -directive TimingClosure) FROM GOLDEN CHECKPOINT: $ref_dcp ==="
    catch {read_checkpoint -incremental -force_incr -directive TimingClosure $ref_dcp} ierr
    if {![catch {report_incremental_reuse -file "$output/incremental_reuse_preplace_${round_tag}.rpt"} rerr] && [file isfile "$output/incremental_reuse_preplace_${round_tag}.rpt"]} {
        set use_inc 1
        puts "  \[INCREMENTAL_OK\] Incremental reference active (-force_incr -directive TimingClosure)"
    } else {
        puts "  \[INCREMENTAL_WARN\] Falling back to standard placement: $ierr / $rerr"
    }
}

if {$use_inc} {
    place_design
    catch {report_incremental_reuse -file "$output/incremental_reuse_${round_tag}.rpt"}
} else {
    set spk_pdir [expr {[info exists ::env(SPK_PLACE_DIRECTIVE)] ? $::env(SPK_PLACE_DIRECTIVE) : "Explore"}]
    if {[info exists ::env(SPK_PLACE_EXTRA_SETUP_NS)]} {
        set m $::env(SPK_PLACE_EXTRA_SETUP_NS)
        if {![string is double -strict $m] || $m <= 0 || $m > 0.3} {error "Bad placement margin"}
        set_clock_uncertainty -setup $m [get_clocks clk_out1_zcu102_system_clock_gen_0]
        puts "EXTRA_PLACE_SETUP_NS=$m"
        set ::env(SPK_RESET_UNC) 1
    }
    if {[info exists ::env(SPK_CONV_BANDS)]} {
        source "$flow_dir/conv_placement_bands.tcl"
    }
    puts "PLACE_DIRECTIVE $spk_pdir"
    place_design -directive $spk_pdir
}
write_checkpoint -force "$output/placed_${round_tag}.dcp"
report_utilization -hierarchical -hierarchical_depth 5 -file "$output/placed_hier_util_${round_tag}.rpt"

if {[info exists ::env(SPK_SAMPLE)]} {assess_place placed 110}
if {[info exists ::env(SPK_SCREEN_CONGESTION)] && !$use_inc} {
    set cand_rpt "$output/place_density.rpt"
    report_design_analysis -congestion -min_congestion_level 5 -file $cand_rpt
    set fp [open $cand_rpt r]
    set ctxt [read $fp]
    close $fp
    if {[regexp {\|\s*Global\s*\|\s*([6-9]|[1-9][0-9]+)\s*\|} $ctxt] ||
        [regexp {\|\s*(Short|Long)\s*\|\s*([7-9]|[1-9][0-9]+)\s*\|} $ctxt]} {
        puts "SCREEN_REJECT congestion"
        exit 0
    }
}

# Early Congestion Gate (skip report_design_analysis -congestion in incremental mode:
# Vivado 2025.1 segfaults in C++ when congestion analysis runs on partial RouteStorage).
if {!$use_inc && ![info exists ::env(SPK_SKIP_CONG_GATE)]} {
    set cong_rpt "$output/congestion_${round_tag}.rpt"
    report_design_analysis -congestion -min_congestion_level 5 -file $cong_rpt
    set cfp [open $cong_rpt r]
    set ctxt [read $cfp]
    close $cfp
    if {[regexp {\|\s*Global\s*\|\s*[6-9]\s*\|} $ctxt] || [regexp {\|\s*[7-9]\s*\|} $ctxt]} {
        puts "=== CONGESTION DETECTED -> TRYING ALTERNATE PLACEMENT ==="
        close_design
        if {$opt_in ne "" && [file isfile $opt_in]} { open_checkpoint $opt_in } else { open_checkpoint "$output/post_opt_${round_tag}.dcp" }
        if {$spk_pdir eq "Explore"} { place_design -directive AltSpreadLogic_high } else { place_design -directive Explore }
        write_checkpoint -force "$output/placed_${round_tag}.dcp"
        report_utilization -hierarchical -hierarchical_depth 5 -file "$output/placed_hier_util_${round_tag}.rpt"
        report_design_analysis -congestion -min_congestion_level 5 -file $cong_rpt
        set cfp [open $cong_rpt r]
        set ctxt [read $cfp]
        close $cfp
        if {[regexp {\|\s*Global\s*\|\s*[6-9]\s*\|} $ctxt] || [regexp {\|\s*[7-9]\s*\|} $ctxt]} {
            error "EARLY_CONGESTION_GATE_ABORT: Global Level >= 6 or Level >= 7 congestion detected after both AltSpreadLogic_high and Explore!"
        }
    }
}
}

if {$use_inc} {
    catch {phys_opt_design -fanout_opt -placement_opt -critical_cell_opt}
} else {
    phys_opt_design -fanout_opt -placement_opt -rewire -critical_cell_opt -dsp_register_opt
}
report_timing_summary -max_paths 5 -file "$output/pre_route_timing.rpt"
write_checkpoint -force "$output/post_physopt_${round_tag}.dcp"
if {[info exists ::env(SPK_SAMPLE)]} {assess_place optimized 12}

}
if {[info exists ::env(SPK_ROUTE_EXTRA_SETUP_NS)]} {
    set extra $::env(SPK_ROUTE_EXTRA_SETUP_NS)
    if {![string is double -strict $extra] || $extra <= 0 || $extra > 0.3} {
        error "Invalid routing margin"
    }
    set work_clk [get_clocks clk_out1_zcu102_system_clock_gen_0]
    set_clock_uncertainty -setup $extra $work_clk
    puts "EXTRA_ROUTE_SETUP_NS=$extra"
    phys_opt_design -directive AggressiveExplore
    set ::env(SPK_RESET_UNC) 1
}
# Drop routes fixed by the reference ECO flow (they conflict with the new netlist)
set spk_fixed_nets [get_nets -quiet -hierarchical -filter {IS_ROUTE_FIXED == 1}]
puts "UNFIX_ROUTES count=[llength $spk_fixed_nets]"
if {[llength $spk_fixed_nets] > 0} { set_property IS_ROUTE_FIXED 0 $spk_fixed_nets }
if {[catch {update_clock_routing} ucr]} { puts "UPDATE_CLOCK_ROUTING_SKIPPED $ucr" } else { puts "UPDATE_CLOCK_ROUTING_DONE" }
if {$use_inc} {
    route_design
} else {
    set spk_rdir [expr {[info exists ::env(SPK_ROUTE_DIRECTIVE)] ? $::env(SPK_ROUTE_DIRECTIVE) : "Default"}]
    puts "ROUTE_DIRECTIVE $spk_rdir"
    if {[info exists ::env(SPK_TNS_CLEANUP)] && $::env(SPK_TNS_CLEANUP)} {
        route_design -directive $spk_rdir -tns_cleanup
    } else {
        route_design -directive $spk_rdir
    }
}

if {[info exists ::env(SPK_RESET_UNC)]} { set_clock_uncertainty -setup 0.0 [get_clocks clk_out1_zcu102_system_clock_gen_0]; puts "RESET_UNC_AFTER_ROUTE" }
set_param general.maxThreads $max_threads
set raw_dcp "$output/post_route_raw_${round_tag}.dcp"
write_checkpoint -force $raw_dcp
report_timing_summary -max_paths 10 -file "$output/raw_timing.rpt"
report_route_status -file "$output/raw_route_status.rpt"
report_utilization -file "$output/raw_utilization.rpt"
report_power -file "$output/raw_power.rpt"
set best_pr_dcp "$output/best_postroute_physopt_${round_tag}.dcp"
file copy -force $raw_dcp $best_pr_dcp
set best_pr_wns [get_property SLACK [lindex [get_timing_paths -max_paths 1 -setup] 0]]
set cur_pr_sfail [llength [get_timing_paths -max_paths 250 -nworst 1 -slack_lesser_than 0.0 -setup]]
puts [format "POST_ROUTE_RAW WNS=%.3f SETUP_FAIL=%d" $best_pr_wns $cur_pr_sfail]

foreach {ptag pdir} {
    PHYS_OPT_1 Explore
    PHYS_OPT_2 AggressiveExplore
    PHYS_OPT_3 AlternateReplication
    PHYS_OPT_4 AggressiveFanoutOpt
} {
    if {$best_pr_wns >= 0.0 && $cur_pr_sfail == 0} { break }
    catch {phys_opt_design -directive $pdir}
    set cur_pr_wns [get_property SLACK [lindex [get_timing_paths -max_paths 1 -setup] 0]]
    set cur_pr_whs [get_property SLACK [lindex [get_timing_paths -max_paths 1 -hold] 0]]
    set cur_pr_sfail [llength [get_timing_paths -max_paths 250 -nworst 1 -slack_lesser_than 0.0 -setup]]
    puts [format "POST_ROUTE_%s (%s) WNS=%.3f WHS=%.3f SETUP_FAIL=%d" $ptag $pdir $cur_pr_wns $cur_pr_whs $cur_pr_sfail]
    if {$cur_pr_wns > $best_pr_wns} {
        set best_pr_wns $cur_pr_wns
        write_checkpoint -force $best_pr_dcp
    }
}
close_design

set ::env(SPK_OUT_DIR) $output
set ::env(SPK_SRC_DCP) $best_pr_dcp
source "$flow_dir/fast_postroute_close.tcl"

