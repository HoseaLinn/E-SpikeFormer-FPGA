# Post-route timing optimization. All candidates must pass full timing,
# connectivity, routing and DRC checks before a bitstream is generated.
set flow_dir  [file normalize [file dirname [info script]]]
set repo_root [file normalize [file join $flow_dir ../../..]]
set round_tag [expr {[info exists ::env(SPK_ROUND_TAG)] ? $::env(SPK_ROUND_TAG) : "dual_f23"}]
set output    [expr {[info exists ::env(SPK_OUT_DIR)]   ? $::env(SPK_OUT_DIR)   : "$repo_root/local_builds/$round_tag"}]
set src_dcp   [expr {[info exists ::env(SPK_SRC_DCP)]   ? $::env(SPK_SRC_DCP)   : "$output/best_14eps_${round_tag}.dcp"}]
set best_dcp  "$output/best_fast_closed_${round_tag}.dcp"
set max_thr   [expr {[info exists ::env(SPK_MAX_THREADS)] ? int($::env(SPK_MAX_THREADS)) : 8}]

file mkdir $output
set_param general.maxThreads $max_thr

if {[file isfile $best_dcp]} {
    catch {file delete -force $best_dcp}
}

puts "=== CLOCK-LOCKED BATCH C++ ECO CLOSURE: OPENING $src_dcp (threads=$max_thr) ==="
open_checkpoint $src_dcp

set main_clk [get_clocks clk_out1_zcu102_system_clock_gen_0]
if {[llength $main_clk] != 1} {
    error "Failed to locate main 300MHz clock clk_out1_zcu102_system_clock_gen_0"
}
set_clock_uncertainty -setup 0.0 $main_clk

proc spk_esc {s} {
    regsub -all {([\[\]])} $s {\\\1} out
    return $out
}

proc spk_exact_cell {cname} {
    return [get_cells -quiet [spk_esc $cname]]
}

proc spk_exact_pin {pname} {
    return [get_pins -quiet [spk_esc $pname]]
}

proc spk_exact_net {nname} {
    return [get_nets -quiet [spk_esc $nname]]
}

proc spk_is_protected_name {name} {
    if {[string match "*decoder*" $name] || [string match "*u_bufgce_*" $name] || [string match "*clk_en_neg*" $name]} {
        return 1
    }
    return 0
}

proc spk_site_tile_xy {site_name} {
    set s [get_sites -quiet $site_name]
    if {[llength $s] != 1} { return {} }
    set t [get_tiles -quiet -of_objects $s]
    if {[regexp {_X([0-9]+)Y([0-9]+)$} $t -> tx ty]} {
        return [list [expr {int($tx)}] [expr {int($ty)}]]
    }
    return {}
}

proc spk_rebuild_tile_index {} {
    set ::spk_tile_to_slices [dict create]
    foreach s [get_sites -filter {SITE_TYPE == "SLICEL" || SITE_TYPE == "SLICEM"}] {
        set t [get_tiles -of_objects $s]
        if {[regexp {_X([0-9]+)Y([0-9]+)$} $t -> tx ty]} {
            dict lappend ::spk_tile_to_slices "[expr {int($tx)}],[expr {int($ty)}]" $s
        }
    }
    set ::spk_clone_used_sites [dict create]
    puts "  \[TILE_INDEX\] Indexed [dict size $::spk_tile_to_slices] CLB tiles"
}

proc spk_place_clone_near_midpoint {cell_obj tx ty} {
    set tx [expr {int(round($tx))}]
    set ty [expr {int(round($ty))}]
    foreach {max_r max_occ} {6 6  10 9} {
        for {set r 0} {$r <= $max_r} {incr r} {
            for {set dx [expr {-$r}]} {$dx <= $r} {incr dx} {
                set rem [expr {$r - abs($dx)}]
                foreach dy [expr {$rem == 0 ? [list 0] : [list -$rem $rem]}] {
                    set cx [expr {$tx + $dx}]
                    set cy [expr {$ty + $dy}]
                    if {$cx < 0 || $cy < 0} { continue }
                    set key "${cx},${cy}"
                    if {![dict exists $::spk_tile_to_slices $key]} { continue }
                    foreach site [dict get $::spk_tile_to_slices $key] {
                        set sname [get_property NAME $site]
                        if {[dict exists $::spk_clone_used_sites $sname]} { continue }
                        if {[llength [get_cells -quiet -of_objects $site]] > $max_occ} { continue }
                        foreach L {A B C D E F G H} {
                            set b6 "${sname}/${L}6LUT"
                            set bel6 [get_bels -quiet $b6]
                            set bel5 [get_bels -quiet "${sname}/${L}5LUT"]
                            if {[llength $bel6] != 1 || [llength $bel5] != 1} { continue }
                            if {[llength [get_cells -quiet -of_objects $bel6]] == 0 &&
                                [llength [get_cells -quiet -of_objects $bel5]] == 0} {
                                if {![catch {place_cell $cell_obj $b6}]} {
                                    dict set ::spk_clone_used_sites $sname 1
                                    return $b6
                                }
                                catch {reset_property LOCK_PINS $cell_obj}
                                if {![catch {place_cell $cell_obj $b6}]} {
                                    dict set ::spk_clone_used_sites $sname 1
                                    return $b6
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    return ""
}

proc spk_get_root_net {pin_obj} {
    set segs [get_nets -quiet -segments -of_objects $pin_obj]
    if {[llength $segs] == 0} { return [get_nets -quiet -of_objects $pin_obj] }
    foreach sg $segs {
        if {[get_property -quiet ROUTE_STATUS $sg] ne "HIERPORT"} { return $sg }
    }
    set topn [get_nets -quiet -top_net_of_hierarchical_group -of_objects $pin_obj]
    if {[llength $topn] == 1} { return $topn }
    return [lindex $segs 0]
}

set ::spk_orig_clk_fixed [dict create]
proc spk_set_global_clocks_fixed {fixed_val} {
    set cnt 0
    set clk_nets [get_nets -quiet -hierarchical -filter {TYPE == GLOBAL_CLOCK || TYPE == LOCAL_CLOCK}]
    foreach bc [get_cells -quiet -hierarchical -filter {REF_NAME == BUFGCE || REF_NAME == BUFG_PS || REF_NAME == MMCME4_ADV || REF_NAME == PLLE4_ADV}] {
        foreach op [get_pins -quiet -of_objects $bc -filter {DIRECTION == OUT}] {
            foreach seg [get_nets -quiet -segments -of_objects $op] {
                lappend clk_nets $seg
            }
        }
    }
    set seen [dict create]
    foreach seg $clk_nets {
        set sname [get_property -quiet NAME $seg]
        if {$sname eq "" || [dict exists $seen $sname]} { continue }
        dict set seen $sname 1
        if {[get_property -quiet ROUTE_STATUS $seg] eq "HIERPORT"} { continue }
        if {$fixed_val} {
            if {![dict exists $::spk_orig_clk_fixed $sname]} {
                dict set ::spk_orig_clk_fixed $sname [get_property -quiet IS_ROUTE_FIXED $seg]
            }
            catch {set_property IS_ROUTE_FIXED 1 $seg}
            incr cnt
        } else {
            set orig_v [expr {[dict exists $::spk_orig_clk_fixed $sname] ? [dict get $::spk_orig_clk_fixed $sname] : 0}]
            if {$orig_v eq ""} { set orig_v 0 }
            catch {set_property IS_ROUTE_FIXED $orig_v $seg}
            incr cnt
        }
    }
    puts "  \[CLOCK_LOCK\] Set/restored IS_ROUTE_FIXED (mode=$fixed_val) on $cnt global clock net segments"
}

proc spk_fast_global_metrics {} {
    set sp [lindex [get_timing_paths -max_paths 1 -setup] 0]
    set hp [lindex [get_timing_paths -max_paths 1 -hold] 0]
    set wns [get_property SLACK $sp]
    set whs [get_property SLACK $hp]
    set fail_paths [get_timing_paths -max_paths 4096 -nworst 1 -slack_lesser_than 0.0 -setup]
    set fail_eps [llength $fail_paths]
    set tns 0.0
    set dump [open [file join $::output paths.tsv] w]
    puts $dump "slack_ns\tstart\tend"
    foreach fp $fail_paths {
        puts $dump "[get_property SLACK $fp]\t[get_property STARTPOINT_PIN $fp]\t[get_property ENDPOINT_PIN $fp]"
        set tns [expr {$tns + [get_property SLACK $fp]}]
    }
    close $dump
    set hold_eps [llength [get_timing_paths -max_paths 30 -nworst 1 -slack_lesser_than 0.0 -hold]]
    return [list $wns $whs $fail_eps $hold_eps $tns]
}

proc spk_report_wns_tns {tag} {
    set sp [lindex [get_timing_paths -max_paths 1 -setup] 0]
    set unc [get_property UNCERTAINTY $sp]
    lassign [spk_fast_global_metrics] wns whs fail_eps hold_eps tns
    puts [format "TIMING_CHECK \[%s\] WNS=%.3f TNS=%.3f WHS=%.3f UNC=%.3f SETUP_FAIL=%d HOLD_FAIL=%d" \
        $tag $wns $tns $whs $unc $fail_eps $hold_eps]
    return [list $wns $whs $fail_eps $hold_eps $tns]
}

proc spk_dump_remaining_setup {tag} {
    set paths [get_timing_paths -max_paths 35 -nworst 1 -slack_lesser_than 0.0 -setup]
    puts "=== REMAINING SETUP VIOLATIONS \[$tag\] (count=[llength $paths]) ==="
    set idx 0
    foreach p $paths {
        incr idx
        puts [format "  #%02d slack=%.3f lvls=%d %s -> %s" \
            $idx [get_property SLACK $p] [get_property LOGIC_LEVELS $p] \
            [get_property STARTPOINT_PIN $p] [get_property ENDPOINT_PIN $p]]
    }
}

proc spk_has_route_errors {out_dir} {
    set rpt "$out_dir/tmp_fast_route_chk.rpt"
    report_route_status -file $rpt
    set fp [open $rpt r]
    set txt [read $fp]
    close $fp
    foreach pat {
        {# of nets with routing errors\.+\s*:\s*([0-9]+)\s*:}
        {# of unrouted nets\.+\s*:\s*([0-9]+)\s*:}
        {# of partially routed nets\.+\s*:\s*([0-9]+)\s*:}
    } {
        if {[regexp $pat $txt -> cnt] && $cnt > 0} { return 1 }
    }
    return 0
}

proc spk_update_best {dcp_path out_dir wns whs sfail hfail tns best_wns_var best_tns_var best_sfail_var best_closed_var} {
    upvar 1 $best_wns_var bwns
    upvar 1 $best_tns_var btns
    upvar 1 $best_sfail_var bsfail
    upvar 1 $best_closed_var bclosed
    if {$whs < 0.0 || $hfail > 0} {
        puts "  \[BEST_GUARD\] Skipping save due to hold violation (WHS=$whs HOLD_FAIL=$hfail)."
        return 0
    }
    if {[spk_has_route_errors $out_dir]} {
        puts "  \[BEST_GUARD\] Skipping save due to unrouted/error nets."
        return 0
    }
    set is_closed [expr {$wns >= 0.0 && $sfail == 0 && $whs >= 0.0 && $hfail == 0}]
    set better 0
    if {$is_closed && !$bclosed} {
        set better 1
    } elseif {$is_closed == $bclosed} {
        # While failures are widespread, follow major improvements in both
        # TNS and endpoint count. Bound the WNS penalty and preserve hold.
        if {$bsfail > 80 && $sfail < 0.70*$bsfail && $tns > 0.75*$btns &&
            $wns >= $bwns - 0.040 && $wns >= -0.240} {
            set better 1
        } elseif {$wns > $bwns + 0.0005 && ($bsfail <= 80 || $sfail <= 1.20*$bsfail)} {
            set better 1
        } elseif {abs($wns - $bwns) <= 0.0005 && ($sfail < $bsfail || $tns > $btns + 0.002)} {
            set better 1
        }
    }
    if {$better} {
        set bwns $wns
        set btns $tns
        set bsfail $sfail
        if {$is_closed} { set bclosed 1 }
        spk_set_global_clocks_fixed 0
        write_checkpoint -force $dcp_path
        puts [format "  \[BEST_SAVED\] WNS=%.3f TNS=%.3f WHS=%.3f SETUP_FAIL=%d closed=%d -> %s" \
            $bwns $btns $whs $bsfail $bclosed $dcp_path]
        return 1
    }
    return 0
}

proc spk_clear_dt_hierarchy {cell_obj} {
    set cname [get_property NAME $cell_obj]
    if {[spk_is_protected_name $cname]} { return }
    set h [file dirname $cname]
    while {$h ne "" && $h ne "."} {
        if {![spk_is_protected_name $h]} {
            set hc [spk_exact_cell $h]
            if {[llength $hc] > 0 && [get_property -quiet DONT_TOUCH $hc] == 1} {
                catch {set_property -quiet DONT_TOUCH 0 $hc}
            }
        }
        set nh [file dirname $h]
        if {$nh eq $h} { break }
        set h $nh
    }
    catch {set_property -quiet DONT_TOUCH 0 $cell_obj}
}

proc spk_unlock_critical_cones {slk_thresh clear_lock} {
    set cpaths [get_timing_paths -max_paths 2400 -nworst 4 -slack_lesser_than $slk_thresh -setup]
    set seen_c [dict create]
    foreach cp $cpaths {
        foreach pp [get_pins -quiet -of_objects $cp] {
            set c [get_cells -quiet -of_objects $pp]
            if {[llength $c] == 1} {
                set cn [get_property NAME $c]
                if {![dict exists $seen_c $cn] && ![spk_is_protected_name $cn]} {
                    dict set seen_c $cn 1
                    spk_clear_dt_hierarchy $c
                    if {$clear_lock} { catch {reset_property LOCK_PINS $c} }
                }
            }
            foreach seg [get_nets -quiet -segments -of_objects $pp] {
                if {![spk_is_protected_name [get_property NAME $seg]]} {
                    catch {set_property -quiet DONT_TOUCH 0 $seg}
                }
            }
        }
    }
}

proc spk_resolve_modifiable_in_pin {lp} {
    set c [get_cells -quiet -of_objects $lp]
    if {[llength $c] != 1} { return {} }
    set plev [get_property -quiet PRIMITIVE_LEVEL $c]
    if {$plev eq "LEAF"} {
        set unet [get_nets -quiet -of_objects $lp]
        if {[llength $unet] != 1} { return {} }
        return [list $lp $unet $c]
    } elseif {$plev eq "INTERNAL"} {
        set mc $c
        while {[get_property -quiet PRIMITIVE_LEVEL $mc] eq "INTERNAL"} {
            set pname [file dirname [get_property NAME $mc]]
            if {$pname eq "" || $pname eq "."} { return {} }
            set mc [spk_exact_cell $pname]
            if {[llength $mc] != 1} { return {} }
        }
        if {[get_property -quiet PRIMITIVE_LEVEL $mc] ne "MACRO"} { return {} }
        set inet [get_nets -quiet -of_objects $lp]
        if {[llength $inet] != 1} { return {} }
        set mpin ""
        foreach cmp [get_pins -quiet -of_objects $inet -filter {IS_LEAF == 0}] {
            if {[get_cells -quiet -of_objects $cmp] eq $mc} {
                set mpin $cmp
                break
            }
        }
        if {$mpin eq ""} { return {} }
        set unet [get_nets -quiet -boundary_type upper -of_objects $mpin]
        if {[llength $unet] != 1} {
            set mprefix "[get_property NAME $mc]/"
            set cand_nets {}
            foreach cn [get_nets -quiet -of_objects $mpin] {
                if {![string match "${mprefix}*" [get_property NAME $cn]]} {
                    lappend cand_nets $cn
                }
            }
            if {[llength $cand_nets] != 1} { return {} }
            set unet [lindex $cand_nets 0]
        }
        return [list $mpin $unet $mc]
    }
    return {}
}

proc spk_collect_external_failing_pins {} {
    set fpaths [get_timing_paths -max_paths 2400 -nworst 1 -slack_lesser_than 0.0 -setup]
    set res {}
    foreach fp $fpaths {
        foreach pp [get_pins -quiet -of_objects $fp] {
            if {[get_property DIRECTION $pp] ne "IN"} { continue }
            set info [spk_resolve_modifiable_in_pin $pp]
            if {[llength $info] != 3} { continue }
            lassign $info mpin unet mcell
            if {[spk_is_protected_name [get_property NAME $mcell]]} { continue }
            if {[regexp {^(CARRY8|MUXF)} [get_property REF_NAME $mcell]]} { continue }
            if {[get_property REF_PIN_NAME $mpin] in {CE R S CLR PRE}} { continue }
            if {[get_property -quiet FLAT_PIN_COUNT $unet] > 24} { continue }
            if {[llength [get_site_pins -quiet -of_objects $mpin]] == 0} { continue }
            set dp [get_pins -quiet -leaf -of_objects [get_nets -quiet -segments -of_objects $mpin] -filter {DIRECTION == OUT}]
            if {[llength $dp] == 1} {
                set dc [get_cells -quiet -of_objects $dp]
                while {[llength $dc] == 1 && [get_property -quiet PRIMITIVE_LEVEL $dc] eq "INTERNAL"} {
                    set dc [spk_exact_cell [file dirname [get_property NAME $dc]]]
                }
                if {[llength $dc] == 1 && [get_property LOC $dc] eq [get_property LOC $mcell]} { continue }
            }
            lappend res $mpin
        }
    }
    return [lsort -unique $res]
}

proc spk_reroute {} {
    if {[info exists ::env(SPK_PRESERVE)]} {
        route_design -preserve -directive AggressiveExplore -tns_cleanup
    } else {
        route_design -eco
    }
}
# Avoid reusing clone names after a restart.
set ::spk_clone_uid 0
foreach c [get_cells -quiet -hierarchical -filter {NAME =~ "*/eco_cl_lut_*"}] {
    if {[regexp {eco_cl_lut_([0-9]+)$} $c -> id] && $id > $::spk_clone_uid} {
        set ::spk_clone_uid $id
    }
}
set ::spk_fresh_clones [dict create]

proc spk_score_clone_candidate {orig_lut crit_in_pin raw_target_sink max_sinks} {
    set cname [get_property NAME $orig_lut]
    if {[spk_is_protected_name $cname] || [dict exists $::spk_fresh_clones $cname]} { return -1.0 }
    if {![regexp {^LUT([1-6])$} [get_property REF_NAME $orig_lut]]} { return -1.0 }

    set opin [get_pins -of_objects $orig_lut -filter {DIRECTION == OUT}]
    set out_segs [get_nets -quiet -segments -of_objects $opin]
    if {[llength $out_segs] == 0} { return -1.0 }
    set all_loads [get_pins -quiet -leaf -of_objects $out_segs -filter {DIRECTION == IN}]
    set total_fo [llength $all_loads]

    set info0 [spk_resolve_modifiable_in_pin $raw_target_sink]
    if {[llength $info0] != 3} { return -1.0 }
    lassign $info0 mpin0 unet0 mcell0
    set mref0 [get_property REF_NAME $mcell0]
    if {[regexp {^(CARRY8|MUXF|RAM16|RAM32|RAM64|RAM128|RAM256)} $mref0]} { return -1.0 }

    set sink_items [list $info0]
    set seen_mpin [dict create [get_property NAME $mpin0] 1]
    set group_key ""
    if {[regexp {^FD} $mref0] && ([get_property REF_PIN_NAME $mpin0] in {CE R S CLR PRE})} {
        set group_key "[get_property LOC $mcell0]/[get_property REF_PIN_NAME $mpin0]"
    } elseif {[regexp {^RAMB} $mref0]} {
        set group_key "[get_property LOC $mcell0]/RAMB_ALL"
    }
    if {$group_key ne ""} {
        foreach rlp $all_loads {
            set info [spk_resolve_modifiable_in_pin $rlp]
            if {[llength $info] != 3} { continue }
            lassign $info mpin unet mcell
            set mref [get_property REF_NAME $mcell]
            set k2 [expr {[regexp {^RAMB} $mref] ? "[get_property LOC $mcell]/RAMB_ALL" : "[get_property LOC $mcell]/[get_property REF_PIN_NAME $mpin]"}]
            if {$k2 eq $group_key} {
                set mpname [get_property NAME $mpin]
                if {![dict exists $seen_mpin $mpname]} {
                    dict set seen_mpin $mpname 1
                    lappend sink_items $info
                }
            }
        }
    }
    set nsinks [llength $sink_items]
    if {$nsinks > $max_sinks} { return -1.0 }

    set bel_prop [get_property BEL $orig_lut]
    set lut_gain 0.0
    if {[string match "*5LUT" $bel_prop]} {
        set lut_gain 0.065
    } elseif {$crit_in_pin ne ""} {
        set sp [get_site_pins -quiet -of_objects $crit_in_pin]
        if {[regexp {([1-6])$} $sp -> pidx]} {
            switch -- $pidx {
                1 { set lut_gain 0.105 }
                2 { set lut_gain 0.080 }
                3 { set lut_gain 0.055 }
                4 { set lut_gain 0.035 }
                5 { set lut_gain 0.016 }
                default { set lut_gain 0.0 }
            }
        }
    }

    set oxy [spk_site_tile_xy [get_property LOC $orig_lut]]
    set sxy [spk_site_tile_xy [get_property LOC $mcell0]]
    if {[llength $oxy] != 2 || [llength $sxy] != 2} { return -1.0 }
    lassign $oxy ox oy
    lassign $sxy sx sy
    set dist_os [expr {abs($ox - $sx) + abs($oy - $sy)}]

    set drv_dist_detour 0.0
    if {$crit_in_pin ne ""} {
        set dp [get_pins -quiet -leaf -of_objects [get_nets -quiet -segments -of_objects $crit_in_pin] -filter {DIRECTION == OUT}]
        if {[llength $dp] == 1} {
            set dc [get_cells -quiet -of_objects $dp]
            while {[llength $dc] == 1 && [get_property -quiet PRIMITIVE_LEVEL $dc] eq "INTERNAL"} {
                set dc [spk_exact_cell [file dirname [get_property NAME $dc]]]
            }
            if {[llength $dc] == 1} {
                set dxy [spk_site_tile_xy [get_property LOC $dc]]
                if {[llength $dxy] == 2} {
                    lassign $dxy dx dy
                    set cur_span [expr {abs($dx - $ox) + abs($dy - $oy) + $dist_os}]
                    set opt_span [expr {abs($dx - $sx) + abs($dy - $sy)}]
                    set drv_dist_detour [expr {max(0.0, double($cur_span - $opt_span))}]
                }
            }
        }
    }

    set wire_gain [expr {0.004 * $drv_dist_detour}]
    if {$total_fo > $nsinks && $total_fo >= 12 && $dist_os >= 18} {
        set wire_gain [expr {$wire_gain + 0.050 + 0.0015 * min(80, $dist_os)}]
    } elseif {$total_fo > $nsinks && $dist_os >= 28} {
        set wire_gain [expr {$wire_gain + 0.045}]
    }

    set total_gain [expr {$lut_gain + $wire_gain}]
    if {$total_gain < 0.020} { return -1.0 }

    set bonus [expr {$nsinks == 1 ? 0.030 : ($nsinks <= 4 ? 0.010 : 0.0)}]
    return [expr {$total_gain + $bonus}]
}

proc spk_stage_near_midpoint_clone {orig_lut crit_in_pin raw_target_sink alpha max_sinks touched_mpins_var wave_cells_var} {
    upvar 1 $touched_mpins_var touched_mpins
    upvar 1 $wave_cells_var wave_cells
    set cname [get_property NAME $orig_lut]
    if {[spk_is_protected_name $cname] || [dict exists $wave_cells $cname]} { return 0 }
    set lref [get_property REF_NAME $orig_lut]
    if {![regexp {^LUT([1-6])$} $lref]} { return 0 }
    set linit [get_property INIT $orig_lut]

    set opin [get_pins -of_objects $orig_lut -filter {DIRECTION == OUT}]
    set out_segs [get_nets -quiet -segments -of_objects $opin]
    if {[llength $out_segs] == 0} { return 0 }
    set all_loads [get_pins -quiet -leaf -of_objects $out_segs -filter {DIRECTION == IN}]

    set info0 [spk_resolve_modifiable_in_pin $raw_target_sink]
    if {[llength $info0] != 3} { return 0 }
    lassign $info0 mpin0 unet0 mcell0
    set mc0_name [get_property NAME $mcell0]
    if {[dict exists $wave_cells $mc0_name]} { return 0 }
    set mref0 [get_property REF_NAME $mcell0]
    if {[regexp {^(CARRY8|MUXF|RAM16|RAM32|RAM64|RAM128|RAM256)} $mref0]} { return 0 }

    set sink_items [list $info0]
    set seen_mpin [dict create [get_property NAME $mpin0] 1]
    set group_key ""
    if {[regexp {^FD} $mref0] && ([get_property REF_PIN_NAME $mpin0] in {CE R S CLR PRE})} {
        set group_key "[get_property LOC $mcell0]/[get_property REF_PIN_NAME $mpin0]"
    } elseif {[regexp {^RAMB} $mref0]} {
        set group_key "[get_property LOC $mcell0]/RAMB_ALL"
    }
    if {$group_key ne ""} {
        foreach rlp $all_loads {
            set info [spk_resolve_modifiable_in_pin $rlp]
            if {[llength $info] != 3} { continue }
            lassign $info mpin unet mcell
            set mref [get_property REF_NAME $mcell]
            set k2 [expr {[regexp {^RAMB} $mref] ? "[get_property LOC $mcell]/RAMB_ALL" : "[get_property LOC $mcell]/[get_property REF_PIN_NAME $mpin]"}]
            if {$k2 eq $group_key} {
                set mpname [get_property NAME $mpin]
                if {![dict exists $seen_mpin $mpname]} {
                    dict set seen_mpin $mpname 1
                    lappend sink_items $info
                }
            }
        }
    }
    if {[llength $sink_items] > $max_sinks} { return 0 }
    foreach it $sink_items {
        lassign $it mpin unet mcell
        if {[dict exists $touched_mpins [get_property NAME $mpin]]} { return 0 }
    }

    set sink_mpins {}
    set s_tx 0.0; set s_ty 0.0; set s_n 0
    foreach it $sink_items {
        lassign $it mpin unet mcell
        lappend sink_mpins $mpin
        set xy [spk_site_tile_xy [get_property LOC $mcell]]
        if {[llength $xy] == 2} {
            lassign $xy x y
            set s_tx [expr {$s_tx + $x}]; set s_ty [expr {$s_ty + $y}]; incr s_n
        }
    }
    if {$s_n == 0} { return 0 }
    set sink_cx [expr {$s_tx / double($s_n)}]
    set sink_cy [expr {$s_ty / double($s_n)}]

    set ipins [get_pins -of_objects $orig_lut -filter {DIRECTION == IN}]
    set in_lnets [dict create]
    set seen_rnets [dict create]
    set allow_lock 1
    set pin_slk_list {}
    set d_tx 0.0; set d_ty 0.0; set d_n 0
    set crit_rp [expr {$crit_in_pin ne "" ? [get_property REF_PIN_NAME $crit_in_pin] : ""}]

    foreach ip $ipins {
        set rp [get_property REF_PIN_NAME $ip]
        set ln [get_nets -quiet -of_objects $ip]
        set rn [spk_get_root_net $ip]
        if {[llength $ln] != 1 || [llength $rn] != 1} { return 0 }
        set rname [get_property NAME $rn]
        if {[get_property TYPE $rn] in {POWER GROUND} || [dict exists $seen_rnets $rname]} {
            set allow_lock 0
        }
        dict set seen_rnets $rname 1
        dict set in_lnets $rp $ln
        set p_ip [lindex [get_timing_paths -through $ip -max_paths 1 -setup] 0]
        set pslk [expr {[llength $p_ip] ? [get_property SLACK $p_ip] : 50.0}]
        if {$rp eq $crit_rp} { set pslk [expr {$pslk - 1.0}] }
        set dp [get_pins -quiet -leaf -of_objects [get_nets -quiet -segments -of_objects $ip] -filter {DIRECTION == OUT}]
        if {[llength $dp] == 1} {
            set dc [get_cells -quiet -of_objects $dp]
            while {[llength $dc] == 1 && [get_property -quiet PRIMITIVE_LEVEL $dc] eq "INTERNAL"} {
                set dc [spk_exact_cell [file dirname [get_property NAME $dc]]]
            }
            if {[llength $dc] == 1} {
                set xy [spk_site_tile_xy [get_property LOC $dc]]
                if {[llength $xy] == 2} {
                    lassign $xy x y
                    set w [expr {($rp eq $crit_rp || $pslk < 0.020) ? 3.5 : 1.0}]
                    set d_tx [expr {$d_tx + $w * $x}]; set d_ty [expr {$d_ty + $w * $y}]; set d_n [expr {$d_n + $w}]
                }
            }
        }
        lappend pin_slk_list [list $pslk $rp]
    }
    if {$d_n == 0} {
        set oxy [spk_site_tile_xy [get_property LOC $orig_lut]]
        if {[llength $oxy] != 2} { return 0 }
        lassign $oxy drv_cx drv_cy
    } else {
        set drv_cx [expr {$d_tx / double($d_n)}]
        set drv_cy [expr {$d_ty / double($d_n)}]
    }

    set clone_lock_list {}
    if {$allow_lock} {
        set pin_slk_list [lsort -real -index 0 $pin_slk_list]
        set phys_order {A6 A5 A4 A3 A2 A1}
        set idx 0
        foreach entry $pin_slk_list {
            set rp [lindex $entry 1]
            lappend clone_lock_list "${rp}:[lindex $phys_order $idx]"
            incr idx
        }
    }

    spk_clear_dt_hierarchy $orig_lut
    foreach seg $out_segs { catch {set_property -quiet DONT_TOUCH 0 $seg} }
    dict for {rp ln} $in_lnets {
        foreach seg [get_nets -quiet -segments -of_objects $ln] { catch {set_property -quiet DONT_TOUCH 0 $seg} }
    }
    foreach it $sink_items {
        lassign $it mpin unet mcell
        spk_clear_dt_hierarchy $mcell
        catch {set_property -quiet DONT_TOUCH 0 $unet}
    }

    incr ::spk_clone_uid
    set lparent [file dirname $cname]
    set clone_c "${lparent}/eco_cl_lut_${::spk_clone_uid}"
    set clone_n "${lparent}/eco_cl_net_${::spk_clone_uid}"

    set orig_out_rnet [spk_get_root_net $opin]
    set all_loads_moved [expr {[llength $sink_items] >= [llength $all_loads]}]

    if {[catch {route_design -unroute -pins $sink_mpins} msg]} {
        puts "SKIP_CLONE: cannot unroute target pins $msg"
        return 0
    }

    set cobj [create_cell -reference $lref $clone_c]
    if {[llength $cobj] != 1} { set cobj [spk_exact_cell $clone_c] }
    set_property INIT $linit $cobj
    set nobj [create_net $clone_n]
    if {[llength $nobj] != 1} { set nobj [spk_exact_net $clone_n] }

    dict for {rp ln} $in_lnets {
        connect_net -hierarchical -net $ln -objects [get_pins -of_objects $cobj -filter "REF_PIN_NAME == $rp"]
    }
    connect_net -hierarchical -net $nobj -objects [get_pins -of_objects $cobj -filter {REF_PIN_NAME == O}]
    foreach it $sink_items {
        lassign $it mpin unet mcell
        disconnect_net -net $unet -objects $mpin
    }
    connect_net -hierarchical -net $nobj -objects $sink_mpins

    if {$all_loads_moved && [llength $orig_out_rnet] == 1} {
        catch {route_design -unroute -nets $orig_out_rnet}
    }

    if {[llength $clone_lock_list] > 0} {
        catch {set_property LOCK_PINS $clone_lock_list $cobj}
    }
    set tx [expr {(1.0 - $alpha) * $drv_cx + $alpha * $sink_cx}]
    set ty [expr {(1.0 - $alpha) * $drv_cy + $alpha * $sink_cy}]
    set placed_bel [spk_place_clone_near_midpoint $cobj $tx $ty]
    if {$placed_bel eq ""} {
        foreach it $sink_items {
            lassign $it mpin unet mcell
            catch {disconnect_net -objects $mpin}
            connect_net -hierarchical -net $unet -objects $mpin
        }
        foreach p_del [get_pins -of_objects $cobj] { catch {disconnect_net -objects $p_del} }
        catch {remove_cell $cobj}
        catch {remove_net $nobj}
        return 0
    }

    dict set ::spk_fresh_clones [get_property NAME $cobj] 1
    dict set wave_cells $cname 1
    foreach it $sink_items {
        lassign $it mpin unet mcell
        dict set touched_mpins [get_property NAME $mpin] 1
        dict set wave_cells [get_property NAME $mcell] 1
    }
    puts [format "  \[CLK_LOCKED_CLONE\] %s (%s) -> %s @ %s (sinks=%d target=%.1f,%.1f lock=%s)" \
        $cname [get_property BEL $orig_lut] $clone_c $placed_bel [llength $sink_mpins] $tx $ty $clone_lock_list]
    return 1
}

spk_rebuild_tile_index
lassign [spk_report_wns_tns "INITIAL_LOAD"] wns_true whs_true sfail hfail tns_true
set best_wns $wns_true
set best_tns $tns_true
set best_sfail $sfail
set best_closed [expr {$wns_true >= 0.0 && $sfail == 0 && $whs_true >= 0.0 && $hfail == 0}]
file copy -force $src_dcp $best_dcp

if {!$best_closed && [info exists ::env(SPK_LOCAL_OPT)]} {
    set n 0
    foreach opts {
        {-directive ExploreWithHoldFix}
        {-directive AggressiveExplore}
        {-critical_pin_opt -placement_opt -routing_opt -critical_cell_opt -restruct_opt}
        {-clock_opt}
        {-directive ExploreWithHoldFix}
        {-directive AlternateReplication}
        {-directive AggressiveFanoutOpt}
        {-directive Explore}
        {-directive AggressiveExplore}
    } {
        if {$best_closed} {break}
        incr n
        if {$wns_true < $best_wns - 0.010 || $sfail > $best_sfail + 8 || $whs_true < 0} {
            close_design
            open_checkpoint $best_dcp
            set main_clk [get_clocks clk_out1_zcu102_system_clock_gen_0]
            set_clock_uncertainty -setup 0.0 $main_clk
        }
        if {$n == 3} {spk_unlock_critical_cones 0.000 0}
        if {[catch {phys_opt_design {*}$opts} emsg]} {puts "OPT_SKIP $opts $emsg"}
        lassign [spk_report_wns_tns "LOCAL_${n}"] wns_true whs_true sfail hfail tns_true
        if {[spk_update_best $best_dcp $output $wns_true $whs_true $sfail $hfail $tns_true best_wns best_tns best_sfail best_closed] || $n == 1} {
            file copy -force "$output/paths.tsv" "$output/local_${n}.tsv"
            report_timing -max_paths 200 -nworst 1 -setup -file "$output/local_${n}.rpt"
        }
    }
}

# ===========================================================================
# PASS 1: CLOCK-LOCKED EXTERNAL-PIN RIPUP + BATCH `route_design -eco` (ZERO NETLIST EDITS, ~12 MIN)
# ===========================================================================
if {!$best_closed && $best_wns >= -0.320} {
    foreach espec {
        {CLKLOCK_RIPUP_45PS 0.045}
        {CLKLOCK_RIPUP_75PS 0.075}
    } {
        if {$best_closed} { break }
        lassign $espec etag emargin
        if {[file isfile $best_dcp] && ([spk_has_route_errors $output] || $wns_true < $best_wns - 0.002 || $sfail > $best_sfail + 4)} {
            close_design
            open_checkpoint $best_dcp
            set main_clk [get_clocks clk_out1_zcu102_system_clock_gen_0]
            set_clock_uncertainty -setup 0.0 $main_clk
            lassign [spk_report_wns_tns "RESTORED_PRE_${etag}"] wns_true whs_true sfail hfail tns_true
        }

        if {[info exists ::env(SPK_PRESERVE)]} {
            spk_unlock_critical_cones 0.0 0
        } else {
            spk_unlock_critical_cones 0.012 1
        }
        spk_set_global_clocks_fixed 1
        set ext_pins [spk_collect_external_failing_pins]
        puts "=== PASS 1 ($etag): UNROUTING [llength $ext_pins] EXTERNAL PINS ON $sfail ENDPOINTS (+${emargin}ns, CLOCKS FIXED) ==="
        if {[llength $ext_pins] > 0} {
            catch {route_design -unroute -pins $ext_pins}
            set_param general.maxThreads 4
            set_clock_uncertainty -setup $emargin $main_clk
            catch {spk_reroute}
            set_param general.maxThreads $max_thr
            # OMIT -clock_opt so calibrated global clock skew stays 100% intact!
            catch {phys_opt_design -retime -placement_opt -routing_opt -restruct_opt -critical_cell_opt -critical_pin_opt}
            set_clock_uncertainty -setup 0.0 $main_clk
            if {[get_property SLACK [lindex [get_timing_paths -max_paths 1 -hold] 0]] < 0.0} {
                catch {phys_opt_design -directive ExploreWithHoldFix}
            }
            lassign [spk_report_wns_tns "AFTER_${etag}"] wns_true whs_true sfail hfail tns_true
            spk_dump_remaining_setup "AFTER_${etag}"
            spk_update_best $best_dcp $output $wns_true $whs_true $sfail $hfail $tns_true best_wns best_tns best_sfail best_closed
        }
    }
}

# ===========================================================================
# PASS 2: CLOCK-LOCKED NEAR-MIDPOINT CLONE + BATCH `route_design -eco` (~15 MIN)
# `IS_ROUTE_FIXED 1` locks all global clock nets while `route_design -eco` maps all clone BEL pins cleanly!
# ===========================================================================
set tried_clone_pairs [dict create]
if {!$best_closed && $best_wns >= -0.320} {
    foreach wave_spec {
        {CLKLOCK_CLONE_W1 0.55 8  0.022}
        {CLKLOCK_CLONE_W2 0.48 12 0.038}
        {CLKLOCK_CLONE_W3 0.45 16 0.050}
    } {
        if {$best_closed} { break }
        lassign $wave_spec wtag alpha max_sinks eco_margin

        if {[file isfile $best_dcp] && ([spk_has_route_errors $output] || $wns_true < $best_wns - 0.002 || $sfail > $best_sfail + 4)} {
            close_design
            open_checkpoint $best_dcp
            set main_clk [get_clocks clk_out1_zcu102_system_clock_gen_0]
            set_clock_uncertainty -setup 0.0 $main_clk
            spk_rebuild_tile_index
            lassign [spk_report_wns_tns "RESTORED_PRE_${wtag}"] wns_true whs_true sfail hfail tns_true
        }

        spk_unlock_critical_cones 0.012 0
        spk_set_global_clocks_fixed 1
        set fpaths [get_timing_paths -max_paths 30 -nworst 1 -slack_lesser_than 0.0 -setup]
        set touched_mpins [dict create]
        set wave_cells [dict create]
        set n_staged 0

        foreach fp $fpaths {
            set p_pins [get_pins -quiet -of_objects $fp]
            set np [llength $p_pins]

            set already_covered 0
            foreach pp_chk $p_pins {
                if {[get_property DIRECTION $pp_chk] eq "IN"} {
                    set info_chk [spk_resolve_modifiable_in_pin $pp_chk]
                    if {[llength $info_chk] == 3 && [dict exists $touched_mpins [get_property NAME [lindex $info_chk 0]]]} {
                        set already_covered 1
                        break
                    }
                }
            }
            if {$already_covered} { continue }

            set best_cand {}
            set best_score -1.0

            for {set i 0} {$i < $np - 1} {incr i} {
                set pp [lindex $p_pins $i]
                if {[get_property DIRECTION $pp] ne "OUT"} { continue }
                set lc [get_cells -quiet -of_objects $pp]
                if {[llength $lc] != 1 || ![regexp {^LUT([1-6])$} [get_property REF_NAME $lc]]} { continue }
                if {[dict exists $wave_cells [get_property NAME $lc]]} { continue }

                set next_in [lindex $p_pins [expr {$i + 1}]]
                if {[get_property DIRECTION $next_in] ne "IN"} { continue }

                set crit_in ""
                if {$i > 0} {
                    set prev_p [lindex $p_pins [expr {$i - 1}]]
                    if {[get_cells -quiet -of_objects $prev_p] eq $lc && [get_property DIRECTION $prev_p] eq "IN"} {
                        set crit_in $prev_p
                    }
                }

                set info0 [spk_resolve_modifiable_in_pin $next_in]
                if {[llength $info0] != 3} { continue }
                lassign $info0 mpin0 unet0 mcell0
                if {[dict exists $wave_cells [get_property NAME $mcell0]]} { continue }
                set pair_key "[get_property NAME $lc]->[get_property NAME $mpin0]"
                if {[dict exists $tried_clone_pairs $pair_key]} { continue }

                set sc [spk_score_clone_candidate $lc $crit_in $next_in $max_sinks]
                if {$sc > $best_score} {
                    set best_score $sc
                    set best_cand [list $lc $crit_in $next_in $pair_key]
                }
            }

            if {[llength $best_cand] != 4} { continue }
            lassign $best_cand lc crit_in next_in pair_key
            dict set tried_clone_pairs $pair_key 1
            if {[spk_stage_near_midpoint_clone $lc $crit_in $next_in $alpha $max_sinks touched_mpins wave_cells]} {
                incr n_staged
            }
        }

        puts "=== PASS 2 ($wtag): STAGED $n_staged CLONES ON $sfail ENDPOINTS (+${eco_margin}ns, CLOCKS FIXED) ==="
        if {$n_staged == 0} { continue }

        set_param general.maxThreads 4
        set_clock_uncertainty -setup $eco_margin $main_clk
        if {[catch {spk_reroute} rerr]} {
            puts "  \[ECO_WARN\] $wtag: $rerr"
        }
        set_param general.maxThreads $max_thr
        # OMIT -clock_opt so calibrated global clock skew stays 100% intact!
        catch {phys_opt_design -retime -placement_opt -routing_opt -restruct_opt -critical_cell_opt -critical_pin_opt}
        set_clock_uncertainty -setup 0.0 $main_clk

        if {[get_property SLACK [lindex [get_timing_paths -max_paths 1 -hold] 0]] < 0.0} {
            catch {phys_opt_design -directive ExploreWithHoldFix}
        }

        lassign [spk_report_wns_tns "AFTER_${wtag}"] wns_true whs_true sfail hfail tns_true
        spk_dump_remaining_setup "AFTER_${wtag}"
        spk_update_best $best_dcp $output $wns_true $whs_true $sfail $hfail $tns_true best_wns best_tns best_sfail best_closed
    }
}

# ===========================================================================
# PASS 2B: SURGICAL LEAF-PIN `-delay` + ECO POLISH ON FINAL <= 35 ENDPOINTS
# ===========================================================================
if {!$best_closed && $best_wns >= -0.100 && $best_sfail <= 35} {
    if {[file isfile $best_dcp] && ([spk_has_route_errors $output] || $wns_true < $best_wns - 0.002 || $sfail > $best_sfail + 4)} {
        close_design
        open_checkpoint $best_dcp
        set main_clk [get_clocks clk_out1_zcu102_system_clock_gen_0]
        set_clock_uncertainty -setup 0.0 $main_clk
        lassign [spk_report_wns_tns "RESTORED_PRE_DELAY_PINS"] wns_true whs_true sfail hfail tns_true
    }
    spk_unlock_critical_cones 0.010 1
    spk_set_global_clocks_fixed 1
    set ext_pins [spk_collect_external_failing_pins]
    puts "=== PASS 2B (DELAY_PINS_60PS): TARGETED -delay REROUTE ON [llength $ext_pins] PINS / $sfail ENDPOINTS ==="
    if {[llength $ext_pins] > 0} {
        catch {route_design -unroute -pins $ext_pins}
        set_param general.maxThreads 4
        set_clock_uncertainty -setup 0.060 $main_clk
        catch {route_design -pins $ext_pins -delay}
        catch {spk_reroute}
        set_param general.maxThreads $max_thr
        catch {phys_opt_design -retime -placement_opt -routing_opt -restruct_opt -critical_cell_opt -critical_pin_opt}
        set_clock_uncertainty -setup 0.0 $main_clk
        if {[get_property SLACK [lindex [get_timing_paths -max_paths 1 -hold] 0]] < 0.0} {
            catch {phys_opt_design -directive ExploreWithHoldFix}
        }
        lassign [spk_report_wns_tns "AFTER_DELAY_PINS_60PS"] wns_true whs_true sfail hfail tns_true
        spk_dump_remaining_setup "AFTER_DELAY_PINS_60PS"
        spk_update_best $best_dcp $output $wns_true $whs_true $sfail $hfail $tns_true best_wns best_tns best_sfail best_closed
    }
}

spk_set_global_clocks_fixed 0

if {[file isfile $best_dcp] && ([spk_has_route_errors $output] || $wns_true < $best_wns || ($wns_true == $best_wns && $tns_true < $best_tns - 0.005))} {
    close_design
    open_checkpoint $best_dcp
    set main_clk [get_clocks clk_out1_zcu102_system_clock_gen_0]
    set_clock_uncertainty -setup 0.0 $main_clk
    lassign [spk_report_wns_tns "RESTORED_FINAL_BEST"] wns_true whs_true sfail hfail tns_true
}

spk_set_global_clocks_fixed 0

if {[get_property SLACK [lindex [get_timing_paths -max_paths 1 -hold] 0]] < 0.0} {
    catch {phys_opt_design -directive ExploreWithHoldFix}
    lassign [spk_report_wns_tns "AFTER_FINAL_HOLD_FIX"] wns_true whs_true sfail hfail tns_true
    spk_update_best $best_dcp $output $wns_true $whs_true $sfail $hfail $tns_true best_wns best_tns best_sfail best_closed
}

if {[file isfile $best_dcp] && ($best_closed || $best_wns > -0.016 || $best_sfail < 14)} {
    catch {file copy -force $best_dcp "$output/best_clklock_progress_${round_tag}.dcp"}
}

# MILLISECOND EARLY-ABORT GUARD: Never waste 15 minutes on reports if WNS < 0.000ns!
if {$wns_true < 0.0 || $sfail > 0 || $whs_true < 0.0 || $hfail > 0} {
    spk_dump_remaining_setup "FAST_ABORT_BEFORE_REPORTS"
    report_timing_summary -report_unconstrained -check_timing_verbose -file "$output/failed_timing.rpt"
    report_utilization -file "$output/failed_utilization.rpt"
    report_route_status -file "$output/failed_route.rpt"
    report_power -file "$output/failed_power.rpt"
    error "FAST_ABORT_BEFORE_REPORTS: WNS=$wns_true SETUP_FAIL=$sfail WHS=$whs_true HOLD_FAIL=$hfail (best saved to $best_dcp)"
}

# ===========================================================================
# PASS 3: STRICT 0.000ns USER UNCERTAINTY SIGNOFF + BITSTREAM GENERATION
# ===========================================================================
set_clock_uncertainty -setup 0.0 $main_clk
set roots [get_clocks -quiet -filter {IS_GENERATED == 0}]
foreach c $roots {
    if {abs([get_property INPUT_JITTER $c] - 0.200) > 0.0001} {
        error "Root clock INPUT_JITTER drifted from 0.200ns!"
    }
}
set rr_paths [get_timing_paths -rise_from $main_clk -rise_to $main_clk -max_paths 1 -setup]
set rr_unc [get_property UNCERTAINTY [lindex $rr_paths 0]]
puts "FINAL_RR_CLOCK_UNCERTAINTY_CHECK ns=$rr_unc (expected ~0.061)"
if {$rr_unc < 0.059 || $rr_unc > 0.065} {
    error "Rising-to-rising clock uncertainty ($rr_unc) outside natural 0.061ns jitter window!"
}

set ::zcu102_decoder_audit_define_only 1
source "$repo_root/scripts/zcu102/flow_signoff_250mhz/physical_shared.tcl"
unset ::zcu102_decoder_audit_define_only
zcu102_audit_decoder_replicas $output post_route required 2 "$repo_root"

write_checkpoint -force "$output/post_route_${round_tag}.dcp"
report_utilization -file "$output/route_utilization_${round_tag}.rpt"
report_timing_summary -report_unconstrained -check_timing_verbose -file "$output/route_timing_${round_tag}.rpt"
report_timing -delay_type max -max_paths 50 -file "$output/critical_setup_${round_tag}.rpt"
report_timing -delay_type min -max_paths 20 -file "$output/critical_hold_${round_tag}.rpt"
report_clocks -file "$output/route_clocks_${round_tag}.rpt"
report_clock_utilization -file "$output/clock_utilization_${round_tag}.rpt"
report_route_status -file "$output/route_status_${round_tag}.rpt"
report_drc -file "$output/route_drc_${round_tag}.rpt"
report_power -file "$output/power_${round_tag}.rpt"

set wns_final [get_property SLACK [lindex [get_timing_paths -max_paths 1 -setup] 0]]
set whs_final [get_property SLACK [lindex [get_timing_paths -max_paths 1 -hold] 0]]
set severe [get_drc_violations -quiet -filter {SEVERITY == Error || SEVERITY == "Critical Warning"}]
set sf [open "$output/implementation_summary_${round_tag}.txt" w]
puts $sf "part=xczu9eg-ffvb1156-2-e"
puts $sf "requested_mhz=300"
puts $sf "wns_ns=$wns_final"
puts $sf "whs_ns=$whs_final"
puts $sf "severe_drc_count=[llength $severe]"
close $sf

puts "ROUND_${round_tag}_FINAL_SIGNOFF_TIMING wns=$wns_final whs=$whs_final severe_drc=[llength $severe]"
if {[llength $severe] > 0} {
    error "Severe DRC violations prevent bitstream generation: $severe"
}

set gate_tcl [expr {[file isfile "$output/strict_bitstream_gate.tcl"] ? "$output/strict_bitstream_gate.tcl" : "$flow_dir/strict_bitstream_gate.tcl"}]
source $gate_tcl
set signoff_message [spk_require_bitstream_signoff \
    "$output/route_timing_${round_tag}.rpt" "$output/route_status_${round_tag}.rpt" \
    [llength $severe]]
puts $signoff_message

set sub_bufgs_chk [lsort [get_cells -quiet -hierarchical -filter {REF_NAME == BUFGCE && NAME =~ "zcu102_system_i/core/*u_bufgce_*"}]]
set sub_ce_pins_chk [get_pins -quiet -of_objects $sub_bufgs_chk -filter {REF_PIN_NAME == CE}]
set ce_setup_paths [get_timing_paths -to $sub_ce_pins_chk -max_paths 32 -nworst 8 -setup]
set ce_hold_paths [get_timing_paths -to $sub_ce_pins_chk -max_paths 32 -nworst 8 -hold]
set ce_min_setup [get_property SLACK [lindex $ce_setup_paths 0]]
set ce_min_hold [get_property SLACK [lindex $ce_hold_paths 0]]
puts "BUFGCE_CE_AUDIT setup_paths=[llength $ce_setup_paths] min_setup=$ce_min_setup hold_paths=[llength $ce_hold_paths] min_hold=$ce_min_hold"
if {[llength $sub_ce_pins_chk] != 6} {error "Missing clock-enable paths"}
foreach pin $sub_ce_pins_chk {
    foreach mode {-setup -hold} {
        set path [get_timing_paths -to $pin -max_paths 1 $mode]
        if {[llength $path]!=1 || [get_property SLACK $path]<0} {error "CE violation or uncovered pin $pin"}
    }
}
if {$ce_min_setup < 0.0 || $ce_min_hold < 0.0} {
    error "BUFGCE CE timing violation: setup=$ce_min_setup hold=$ce_min_hold"
}

set dsps [llength [get_cells -hierarchical -filter {REF_NAME == DSP48E2}]]
# Expected total DSP48E2 count for this architecture: 744 Conv + 86 Stem + 11 Conv-aux + 504 TF-linear + 96 FOUR12 attention = 1,441.
set minimum_dsps 1430
set maximum_dsps 1450
if {$dsps > $maximum_dsps || $dsps < $minimum_dsps} {error "Unexpected DSP count: $dsps"}
if {abs([get_property PERIOD $main_clk] - 3.333333333) > 0.002} {error "Wrong core frequency"}
write_bitstream -force "$output/spikformer_300mhz_${round_tag}.bit"
puts "ROUND_${round_tag}_BITSTREAM_READY $output/spikformer_300mhz_${round_tag}.bit"
close_design
exit 0
