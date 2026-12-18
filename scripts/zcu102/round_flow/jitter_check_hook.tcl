set roots [get_clocks -quiet -filter {IS_GENERATED == 0}]
if {[llength $roots]==0} {error "Missing root clocks after netlist link"}
set_input_jitter $roots 0.200
foreach c $roots {if {abs([get_property INPUT_JITTER $c]-0.200)>0.0001} {error "Input jitter not applied"}}
puts "ZCU102_INPUT_JITTER_NATIVE_PASS ns=0.200"

# Phase 2 parallel BUFGCE clock-tree rewiring, balanced CLOCK_DELAY_GROUP, and negedge CE MCP:
# Rewire all 6 active sub-engine BUFGCE inputs from cascaded clkout1_buf/O directly to MMCM CLKOUT0 net
# in parallel with clkout1_buf, lock all 7 parallel BUFGCE outputs into CLOCK_DELAY_GROUP
# spk_300mhz_grp at USER_CLOCK_ROOT X1Y3, and apply deterministic 2-cycle setup MCP from
# falling-edge *_clk_en_neg_q_reg FFs to BUFGCE/CE pins.
set mmcm_pin [get_pins -quiet zcu102_system_i/clock_gen/inst/mmcme4_adv_inst/CLKOUT0]
if {[llength $mmcm_pin] != 1} {
    error "Missing MMCM CLKOUT0 pin: $mmcm_pin"
}
set mmcm_net [get_nets -quiet -of_objects $mmcm_pin]
if {[llength $mmcm_net] != 1} {
    error "Missing MMCM CLKOUT0 net: $mmcm_net"
}
set main_bufg [get_cells -quiet zcu102_system_i/clock_gen/inst/clkout1_buf]
if {[llength $main_bufg] != 1} {
    error "Missing primary BUFGCE clkout1_buf: $main_bufg"
}

foreach h {zcu102_system_i zcu102_system_i/clock_gen zcu102_system_i/clock_gen/inst zcu102_system_i/core zcu102_system_i/core/inst} {
    set hc [get_cells -quiet $h]
    if {[llength $hc] > 0 && [get_property -quiet DONT_TOUCH $hc] == 1} {
        set_property DONT_TOUCH 0 $hc
    }
}

set sub_bufgs [lsort [get_cells -quiet -hierarchical -filter {REF_NAME == BUFGCE && NAME =~ "zcu102_system_i/core/*u_bufgce_*"}]]
puts "PHASE2_FOUND_SUB_BUFGCES count=[llength $sub_bufgs] cells=$sub_bufgs"
if {[llength $sub_bufgs] < 6 || [llength $sub_bufgs] > 8} {
    error "Expected 6..8 parallel sub-engine BUFGCEs, found [llength $sub_bufgs]: $sub_bufgs"
}

foreach b $sub_bufgs {
    set_property CE_TYPE SYNC $b
    set ipin [get_pins -quiet "$b/I"]
    if {[llength $ipin] != 1} {
        error "Missing I pin on BUFGCE $b"
    }
    set old_net [get_nets -quiet -of_objects $ipin]
    if {[llength $old_net] > 0} {
        disconnect_net -objects $ipin
    }
    connect_net -hierarchical -net $mmcm_net -objects $ipin
}

set all_bufgs [concat [list $main_bufg] $sub_bufgs]
set all_out_pins [get_pins -quiet -of_objects $all_bufgs -filter {REF_PIN_NAME == O}]
set all_clk_nets [get_nets -quiet -of_objects $all_out_pins]
if {[llength $all_clk_nets] != ([llength $sub_bufgs] + 1)} {
    error "Expected [expr {[llength $sub_bufgs] + 1}] parallel BUFGCE output clock nets, found [llength $all_clk_nets]: $all_clk_nets"
}
set_property CLOCK_DELAY_GROUP spk_300mhz_grp $all_clk_nets
set_property USER_CLOCK_ROOT X1Y3 $all_clk_nets

set ce_neg_ffs [lsort [get_cells -quiet -hierarchical -filter {IS_SEQUENTIAL == 1 && NAME =~ "zcu102_system_i/core/*_clk_en_neg_q_reg*"}]]
puts "PHASE2_FOUND_CE_NEG_FFS count=[llength $ce_neg_ffs] cells=$ce_neg_ffs"
if {[llength $ce_neg_ffs] != [llength $sub_bufgs]} {
    error "Expected [llength $sub_bufgs] falling-edge BUFGCE CE registers, found [llength $ce_neg_ffs]: $ce_neg_ffs"
}
set sub_ce_pins [get_pins -quiet -of_objects $sub_bufgs -filter {REF_PIN_NAME == CE}]
set_multicycle_path 2 -setup -from $ce_neg_ffs -to $sub_ce_pins
puts "PHASE2_PARALLEL_BUFGCE_PASS nets=$all_clk_nets ce_mcp_count=[llength $ce_neg_ffs]"

# Phase 2/6 lossless SDP BRAM write-port enable promotion (including 72-bit RAMB36E2 & 36-bit RAMB18E2 SDP Port B):
set promoted_a 0
set promoted_b 0
set skipped_multi_we 0

foreach cell [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ BLOCKRAM.BRAM.RAMB* && NAME =~ "zcu102_system_i/core/*"}] {
    set casc_a [get_property -quiet CASCADE_ORDER_A $cell]
    set casc_b [get_property -quiet CASCADE_ORDER_B $cell]
    if {$casc_a ne "NONE" && $casc_a ne ""} { continue }
    if {$casc_b ne "NONE" && $casc_b ne ""} { continue }
    if {[get_property -quiet DONT_TOUCH $cell] == 1} { continue }

    set ref_name [get_property -quiet REF_NAME $cell]
    set rw_a [get_property -quiet READ_WIDTH_A $cell]
    set ww_b [get_property -quiet WRITE_WIDTH_B $cell]
    set rw_b [get_property -quiet READ_WIDTH_B $cell]
    set ww_a [get_property -quiet WRITE_WIDTH_A $cell]
    set is_sdp 0
    if {$ref_name eq "RAMB36E2" && ($rw_a == 72 || $ww_b == 72)} {
        set is_sdp 1
    } elseif {$ref_name eq "RAMB18E2" && ($rw_a == 36 || $ww_b == 36)} {
        set is_sdp 1
    }

    foreach {port en_pin_name we_pat} {
        A ENARDEN "WEA*"
        B ENBWREN "WEBWE*"
    } {
        # In Xilinx UltraScale+ SDP mode (RAMB36E2 width 72 / RAMB18E2 width 36),
        # Port A is exclusively the read port (driving both DOUTA and DOUTB) and
        # Port B is exclusively the write port (mem_rd_en_b === 0 in unisim).
        if {$is_sdp && $port eq "A"} { continue }

        set en_pin [get_pins -quiet "$cell/$en_pin_name"]
        if {[llength $en_pin] != 1} { continue }
        set en_net [get_nets -quiet -of_objects $en_pin]
        if {[llength $en_net] != 1} { continue }
        if {[get_property -quiet TYPE $en_net] ne "POWER"} { continue }

        if {!$is_sdp} {
            if {$port eq "A" && $rw_a != 0} {
                set out_pins [get_pins -quiet -of_objects $cell -filter {DIRECTION == OUT && (NAME =~ "*/DOUTADOUT*" || NAME =~ "*/DOUTPADOUTP*" || NAME =~ "*/CASDOUTA*" || NAME =~ "*/CASDOUTPA*")}]
            } elseif {$port eq "B" && $rw_b != 0} {
                set out_pins [get_pins -quiet -of_objects $cell -filter {DIRECTION == OUT && (NAME =~ "*/DOUTBDOUT*" || NAME =~ "*/DOUTPBDOUTP*" || NAME =~ "*/CASDOUTB*" || NAME =~ "*/CASDOUTPB*")}]
            } else {
                set out_pins {}
            }
            set any_out_conn 0
            foreach op $out_pins {
                set onet [get_nets -quiet -of_objects $op]
                if {[llength $onet] > 0} {
                    set loads [get_pins -quiet -leaf -of_objects $onet -filter {DIRECTION == IN}]
                    if {[llength $loads] > 0} {
                        set any_out_conn 1
                        break
                    }
                }
            }
            if {$any_out_conn} { continue }
        }

        set we_pins [get_pins -quiet "$cell/$we_pat"]
        if {[llength $we_pins] == 0} { continue }
        set active_we_pins {}
        set active_we_nets {}
        set bad_we 0
        foreach wp $we_pins {
            set wnet [get_nets -quiet -of_objects $wp]
            if {[llength $wnet] != 1} { continue }
            set wtype [get_property -quiet TYPE $wnet]
            if {$wtype eq "GROUND"} { continue }
            if {$wtype eq "POWER"} {
                set bad_we 1
                break
            }
            lappend active_we_pins $wp
            lappend active_we_nets $wnet
        }
        if {$bad_we || [llength $active_we_pins] == 0} { continue }
        set uniq_nets [lsort -unique $active_we_nets]
        if {[llength $uniq_nets] != 1} {
            incr skipped_multi_we
            continue
        }
        set wr_net [lindex $uniq_nets 0]

        disconnect_net -net $en_net -objects $en_pin
        foreach wp $active_we_pins {
            disconnect_net -net $wr_net -objects $wp
        }
        connect_net -hierarchical -net $wr_net -objects $en_pin
        connect_net -hierarchical -net $en_net -objects $active_we_pins

        if {$port eq "A"} { incr promoted_a } else { incr promoted_b }
    }
}

set rem_ena1 0
set rem_enb1 0
foreach cell [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ BLOCKRAM.BRAM.RAMB*}] {
    set ea [get_nets -quiet -of_objects [get_pins -quiet "$cell/ENARDEN"]]
    set eb [get_nets -quiet -of_objects [get_pins -quiet "$cell/ENBWREN"]]
    if {[llength $ea] == 1 && [get_property -quiet TYPE $ea] eq "POWER"} { incr rem_ena1 }
    if {[llength $eb] == 1 && [get_property -quiet TYPE $eb] eq "POWER"} { incr rem_enb1 }
}

set _out_dir [expr {[info exists ::output] ? $::output : [file dirname [info script]]}]
set audit_fp [open "$_out_dir/clock_gating_audit.txt" w]
puts $audit_fp "sub_bufgce_count=[llength $sub_bufgs]"
puts $audit_fp "sub_bufgce_cells=$sub_bufgs"
puts $audit_fp "parallel_clk_nets=$all_clk_nets"
puts $audit_fp "ce_neg_ffs=$ce_neg_ffs"
puts $audit_fp "promoted_sdp_port_a=$promoted_a"
puts $audit_fp "promoted_sdp_port_b=$promoted_b"
puts $audit_fp "skipped_multi_we=$skipped_multi_we"
puts $audit_fp "remaining_bram_ena_const1=$rem_ena1"
puts $audit_fp "remaining_bram_enb_const1=$rem_enb1"
close $audit_fp
puts "PHASE2_SDP_PROMOTE_PASS promoted_a=$promoted_a promoted_b=$promoted_b rem_ena1=$rem_ena1 rem_enb1=$rem_enb1"
