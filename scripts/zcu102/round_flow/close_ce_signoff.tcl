# Post-route BUFGCE/CE BEL seed + clock-locked fast_postroute_close.tcl 300.000 MHz signoff flow.
set flow_dir  [file normalize [file dirname [info script]]]
set repo_root [file normalize [file join $flow_dir ../../..]]
set round_tag [expr {[info exists ::env(SPK_ROUND_TAG)] ? $::env(SPK_ROUND_TAG) : "zcu102_300mhz"}]
set output    [expr {[info exists ::env(SPK_BUILD_DIR)] ? $::env(SPK_BUILD_DIR) : "$repo_root/local_builds/${round_tag}_signoff"}]
set src_dcp   [expr {[info exists ::env(SPK_SRC_DCP)]   ? $::env(SPK_SRC_DCP)   : "$output/best_fast_closed_${round_tag}.dcp"}]
set seed_dcp  "$output/ce_seeded_${round_tag}.dcp"

set ::env(SPK_REPO_ROOT)    $repo_root
set ::env(SPK_OUT_DIR)      $output
set ::env(SPK_ROUND_TAG)    $round_tag
set ::env(SPK_BUILD_ID)     [expr {[info exists ::env(SPK_BUILD_ID)] ? $::env(SPK_BUILD_ID) : "0x26122721"}]
set ::env(SPK_TF_BRAM_ROWS) "1"
set ::env(SPK_MAX_THREADS)  "8"

file mkdir $output
set_param general.maxThreads 8

proc spk_clear_dt_upwards {cname} {
    set h $cname
    while {$h ne "" && $h ne "."} {
        if {![string match "*decoder*" $h]} {
            set hc [get_cells -quiet $h]
            if {[llength $hc] > 0} { catch {set_property DONT_TOUCH 0 $hc} }
        }
        set nh [file dirname $h]
        if {$nh eq $h} { break }
        set h $nh
    }
}

proc spk_place_ff_clean_near {cell_obj target_x target_y used_dict_var {allow_share_slice 0} {prefer_ff2 0} {min_x 0}} {
    upvar 1 $used_dict_var used_dict
    for {set r 0} {$r <= 36} {incr r} {
        for {set dx [expr {-$r}]} {$dx <= $r} {incr dx} {
            set cand_x [expr {$target_x + $dx}]
            if {$cand_x < $min_x} { continue }
            set rem [expr {$r - abs($dx)}]
            set dys [expr {$rem == 0 ? [list 0] : [list $rem [expr {-$rem}]]}]
            foreach dy $dys {
                set sname "SLICE_X${cand_x}Y[expr {$target_y + $dy}]"
                if {!$allow_share_slice && [dict exists $used_dict $sname]} { continue }
                set s [get_sites -quiet $sname]
                if {[llength $s] != 1} { continue }

                foreach {hpat letters} {
                    "*/\[ABCD\]*" {C A B D}
                    "*/\[EFGH\]*" {G E F H}
                } {
                    set hcells [get_cells -quiet -of_objects [get_bels -quiet -of_objects $s -filter "NAME =~ $hpat"]]
                    set bad_half 0
                    foreach hc $hcells {
                        set href [get_property REF_NAME $hc]
                        if {[string match "RAM*" $href] || [string match "SRL*" $href]} { set bad_half 1; break }
                    }
                    if {$bad_half} { continue }

                    foreach L $letters {
                        set occ 0
                        foreach b [list "${sname}/${L}6LUT" "${sname}/${L}5LUT" "${sname}/${L}FF" "${sname}/${L}FF2"] {
                            if {[llength [get_cells -quiet -of_objects [get_bels -quiet $b]]] != 0} { set occ 1; break }
                        }
                        if {$occ} { continue }
                        set lpins [get_site_pins -quiet -of_objects $s -filter "NAME =~ ${sname}/${L}*"]
                        set sig_nets [get_nets -quiet -of_objects $lpins -filter {TYPE != POWER && TYPE != GROUND}]
                        if {[llength $sig_nets] > 0} { continue }

                        set try_bels [expr {$prefer_ff2 ? [list "${sname}/${L}FF2" "${sname}/${L}FF"] : [list "${sname}/${L}FF"]}]
                        foreach cand_bel $try_bels {
                            if {![catch {place_cell $cell_obj $cand_bel}]} {
                                dict set used_dict $sname 1
                                return $cand_bel
                            }
                        }
                    }
                }
            }
        }
    }
    error "No legal clean half-slice BEL for [get_property NAME $cell_obj] near ($target_x, $target_y)"
}

proc spk_relocate_ce_chain {src_name neg_name buf_name rep_suffix neg_tx neg_ty mode rep_tx rep_ty use_ff2 used_dict_var} {
    upvar 1 $used_dict_var used_dict
    spk_clear_dt_upwards $src_name
    spk_clear_dt_upwards $neg_name
    spk_clear_dt_upwards $buf_name

    set src [get_cells $src_name]
    set reg [get_cells $neg_name]
    set buf [get_cells $buf_name]
    set ce  [get_pins -of_objects $buf -filter {REF_PIN_NAME == CE}]
    set din [get_pins -of_objects $reg -filter {REF_PIN_NAME == D}]
    set qnet_neg [get_nets -of_objects [get_pins -of_objects $reg -filter {REF_PIN_NAME == Q}]]

    set neg_c_net  [get_nets -of_objects [get_pins "$reg/C"]]
    set neg_ce_net [get_nets -of_objects [get_pins "$reg/CE"]]
    set neg_r_net  [get_nets -of_objects [get_pins "$reg/R"]]
    set neg_c_inv  [get_property -quiet IS_C_INVERTED $reg]

    set prior_loc [get_property LOC $reg]
    set prior_bel_short [lindex [split [get_property BEL $reg] .] end]
    set prior_bel "${prior_loc}/${prior_bel_short}"
    dict set used_dict $prior_loc 1

    foreach pb [get_pblocks -quiet -of_objects $reg] {
        catch {remove_cells_from_pblock $pb $reg}
    }
    catch {set_property DONT_TOUCH 0 $reg}
    catch {set_property IS_LOC_FIXED 0 $reg}
    catch {set_property IS_BEL_FIXED 0 $reg}
    foreach p [list $ce $din] {
        foreach seg [get_nets -quiet -segments -of_objects $p] { catch {set_property DONT_TOUCH 0 $seg} }
    }

    route_design -unroute -nets $qnet_neg
    route_design -unroute -pins [list $din]
    unplace_cell $reg
    set dest [spk_place_ff_clean_near $reg $neg_tx $neg_ty used_dict 0 $use_ff2]
    set_property IS_LOC_FIXED 1 $reg
    set_property IS_BEL_FIXED 1 $reg
    puts "  \[RELOCATE $rep_suffix\] prior_bel=$prior_bel -> dest=$dest (target=SLICE_X${neg_tx}Y${neg_ty} ff2=$use_ff2)"

    set ff [get_property REF_NAME $src]
    set sr [expr {$ff eq "FDSE" ? "S" : "R"}]
    set prefix [file dirname [get_property NAME $src]]
    set rep  [create_cell -reference $ff "${prefix}/${rep_suffix}_enable_replica"]
    set qnet [create_net "${prefix}/${rep_suffix}_enable_replica_q"]
    set oldnet [get_nets -of_objects $din]
    catch {set_property DONT_TOUCH 0 $oldnet}
    catch {set_property DONT_TOUCH 0 $src}

    foreach key {INIT IS_C_INVERTED IS_D_INVERTED IS_S_INVERTED IS_R_INVERTED} {
        if {[lsearch -exact [list_property $src] $key] >= 0} {
            set value [get_property $key $src]
            if {[get_property $key $rep] ne $value} { set_property $key $value $rep }
        }
    }
    foreach name [list C CE D $sr] {
        set orig [get_pins "$src/$name"]
        set copy [get_pins "$rep/$name"]
        set n [get_nets -of_objects $orig]
        catch {set_property DONT_TOUCH 0 $n}
        connect_net -hierarchical -net $n -objects $copy
    }
    disconnect_net -net $oldnet -objects $din
    connect_net -hierarchical -net $qnet -objects [list [get_pins "$rep/Q"] $din]

    if {$mode eq "reuse"} {
        place_cell $rep $prior_bel
        set_property IS_LOC_FIXED 1 $rep
        set_property IS_BEL_FIXED 1 $rep
        puts "  \[PLACED_REP_REUSE $rep_suffix\] [get_property LOC $rep]/[get_property BEL $rep]"
    } else {
        set tap_ff [create_cell -reference FDRE "${prefix}/${rep_suffix}_tap_anchor_ff"]
        set_property INIT 1'b0 $tap_ff
        if {$neg_c_inv ne ""} { set_property IS_C_INVERTED $neg_c_inv $tap_ff }
        connect_net -hierarchical -net $neg_c_net  -objects [get_pins "$tap_ff/C"]
        connect_net -hierarchical -net $neg_ce_net -objects [get_pins "$tap_ff/CE"]
        connect_net -hierarchical -net $neg_r_net  -objects [get_pins "$tap_ff/R"]
        connect_net -hierarchical -net $neg_r_net  -objects [get_pins "$tap_ff/D"]
        set_property DONT_TOUCH 1 $tap_ff
        place_cell $tap_ff $prior_bel
        set_property IS_LOC_FIXED 1 $tap_ff
        set_property IS_BEL_FIXED 1 $tap_ff
        puts "  \[PLACED_TAP_ANCHOR $rep_suffix\] [get_property LOC $tap_ff]/[get_property BEL $tap_ff]"

        # Keep rep east of the X=46..47 DSP/BRAM column (min_x=48 -> SLICE_X48Y216/AFF2), where
        # post_neg/D (+0.106ns) and post_buf/CE (+0.101ns) are simultaneously positive!
        set rep_bel [spk_place_ff_clean_near $rep $rep_tx $rep_ty used_dict 1 $use_ff2 48]
        # Lock LOC/BEL of rep so post_neg/D (+0.106ns) cannot regress, while leaving DONT_TOUCH=0
        # so fast_postroute_close.tcl can pin-lock (A6) and midpoint-clone the post_active_c LUT cone into rep/S!
        set_property IS_LOC_FIXED 1 $rep
        set_property IS_BEL_FIXED 1 $rep
        set_property DONT_TOUCH 0 $rep
        puts "  \[PLACED_REP_NEAR_SRC $rep_suffix\] $rep_bel (target=SLICE_X${rep_tx}Y${rep_ty} min_x=48)"
    }
    return [list [get_property NAME $rep] $neg_name $buf_name]
}

proc spk_pin_setup_slack {pin_name} {
    set p [lindex [get_timing_paths -to [get_pins -quiet $pin_name] -max_paths 1 -setup] 0]
    if {[llength $p] != 1} { return 99.0 }
    return [get_property SLACK $p]
}

open_checkpoint $src_dcp
set main_clk [get_clocks clk_out1_zcu102_system_clock_gen_0]
set_clock_uncertainty -setup 0.0 $main_clk

set n_c1_q     "zcu102_system_i/core/inst/u_top/u_pipeline/u_fullchain/g_shared_compute.u_shared_compute_fabric/c1_op_clk_en_q_reg"
set n_c1_neg   "zcu102_system_i/core/inst/u_top/u_pipeline/u_fullchain/g_shared_compute.u_shared_compute_fabric/c1_op_clk_en_neg_q_reg"
set n_c1_buf   "zcu102_system_i/core/inst/u_top/u_pipeline/u_fullchain/g_shared_compute.u_shared_compute_fabric/u_bufgce_c1_op"
set n_post_q   "zcu102_system_i/core/inst/u_top/u_pipeline/u_fullchain/u_conv_core/u_p24_core/u_result_identity_join/u_postprocess/g_post_bufgce.post_clk_en_q_reg"
set n_post_neg "zcu102_system_i/core/inst/u_top/u_pipeline/u_fullchain/u_conv_core/u_p24_core/u_result_identity_join/u_postprocess/g_post_bufgce.post_clk_en_neg_q_reg"
set n_post_buf "zcu102_system_i/core/inst/u_top/u_pipeline/u_fullchain/u_conv_core/u_p24_core/u_result_identity_join/u_postprocess/g_post_bufgce.u_bufgce_post"

set used_sites [dict create]
lassign [spk_relocate_ce_chain $n_c1_q   $n_c1_neg   $n_c1_buf   "c1_op"     88 126 "reuse"    0  0   0 used_sites] rep1 _ _
lassign [spk_relocate_ce_chain $n_post_q $n_post_neg $n_post_buf "conv_post" 69 132 "near_src" 48 217 1 used_sites] rep2 _ _

set_clock_uncertainty -setup 0.060 $main_clk
route_design -eco
set_clock_uncertainty -setup 0.0 $main_clk

puts "SEEDED_CE_SLACKS rep1/D=[spk_pin_setup_slack $rep1/D] rep1/S=[spk_pin_setup_slack $rep1/S] c1_neg/D=[spk_pin_setup_slack $n_c1_neg/D] c1_buf/CE=[spk_pin_setup_slack $n_c1_buf/CE] rep2/D=[spk_pin_setup_slack $rep2/D] rep2/S=[spk_pin_setup_slack $rep2/S] post_neg/D=[spk_pin_setup_slack $n_post_neg/D] post_buf/CE=[spk_pin_setup_slack $n_post_buf/CE]"
foreach ce_chk [list "$n_c1_neg/D" "$n_c1_buf/CE" "$n_post_neg/D" "$n_post_buf/CE"] {
    if {[spk_pin_setup_slack $ce_chk] < 0.0} {
        route_design -unroute -pins [get_pins $ce_chk]
        route_design -pins [get_pins $ce_chk] -delay
        puts "  \[SEED_PIN_DELAY $ce_chk\] slack=[spk_pin_setup_slack $ce_chk]"
    }
    if {[spk_pin_setup_slack $ce_chk] < 0.0} {
        error "Locked scalar CE/neg pin still negative before handoff: $ce_chk = [spk_pin_setup_slack $ce_chk]"
    }
}

write_checkpoint -force $seed_dcp
close_design

puts "=== HANDING OFF $seed_dcp TO CLOCK-LOCKED fast_postroute_close.tcl ==="
set ::env(SPK_SRC_DCP) $seed_dcp
source "$flow_dir/fast_postroute_close.tcl"
