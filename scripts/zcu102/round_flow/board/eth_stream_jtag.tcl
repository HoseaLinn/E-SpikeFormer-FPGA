# ZCU102 300 MHz JTAG helper for Gigabit Ethernet Zero-Bubble Streaming Flow:
#   Mode "boot_eth":
#     1. Reuses warm 64-bit DDR4 (or trains cold DDR4 via FSBL SPD auto-detection).
#     2. Programs PL bitstream, enforces PL0_REF_CTRL = 0x01010F00 (300.000 MHz),
#        verifies REG_VERSION, REG_BUILD_ID, and probes REG_STREAM_MAGIC (0x240).
#     3. Writes Ethernet configuration mailbox at 0x0EFF0000 (total_images,
#        prefill_images, board_ip_host, udp_port), downloads spikformer_eth_stream.elf,
#        waits for GEM3 + TI DP83867 RGMII RJ45 link up (stage == 2), and disconnects.
#   Mode "measure_power":
#     1. Reconnects after Ethernet 50k run completes, stages steady_v4 payloads
#        if needed, runs steady_diag_v4_r6.elf (3 rounds x 192 campaigns + TI INA226
#        PMBus PL 7-rail power sampling), dumps steady_v4.bin, and parks A53#0 cleanly.

proc hex32 {val} {
    return [format "0x%08x" [expr {wide($val) & wide(0xFFFFFFFF)}]]
}

proc emit {msg} {
    puts $msg
    flush stdout
}

proc rd_u32 {addr} {
    set raw [mrd -force $addr]
    set hex [lindex [split [string trim $raw]] end]
    if {![string match "0x*" $hex]} { set hex "0x$hex" }
    return [expr {wide($hex) & wide(0xFFFFFFFF)}]
}

proc file_u32 {path offset} {
    set fh [open $path rb]
    fconfigure $fh -translation binary
    seek $fh $offset
    binary scan [read $fh 4] iu val
    close $fh
    return [expr {wide($val) & wide(0xFFFFFFFF)}]
}

proc spk_sel_psu {} {
    catch {targets}
    foreach f {{name =~ "PSU*"} {name =~ "DAP*"}} {
        if {![catch {targets -set -nocase -filter $f}]} { return 1 }
    }
    return 0
}

proc spk_dap_ok {} {
    if {![spk_sel_psu]} { return 0 }
    return [expr {![catch {mwr -force 0xFFFF0000 0x14000000}]}]
}

proc wait_dap_ready {max_tries} {
    for {set w 0} {$w < $max_tries} {incr w} {
        after 500
        if {[spk_dap_ok]} { return 1 }
    }
    return 0
}

proc spk_reset_a53_0 {} {
    targets -set -nocase -filter {name =~ "PSU*"}
    mwr -force 0xFFFF0000 0x14000000
    if {[catch {
        targets -set -nocase -filter {name =~ "*A53*0*"}
        catch {stop}
        rst -processor -clear-registers
    }]} {
        targets -set -nocase -filter {name =~ "PSU*"}
        mwr -force 0xFD1A0104 0x0000380E
        after 300
        targets -set -nocase -filter {name =~ "*A53*0*"}
        catch {stop}
        rst -processor -clear-registers
    }
    after 250
    catch {stop}
}

proc check_ddr64_already_live {} {
    targets -set -nocase -filter {name =~ "PSU*"}
    if {[catch {set ss [rd_u32 0xFD1A0108]}]} { return 0 }
    if {($ss & 0xC) != 0} { return 0 }
    if {[catch {
        set stat [rd_u32 0xFD070004]
        set pg   [rd_u32 0xFD080030]
        set mstr [rd_u32 0xFD070000]
    }]} { return 0 }
    if {($stat & 0x7) != 1 || ($pg & wide(0x7FF80000)) != 0 || ($pg & wide(0x0C01)) != wide(0x0C01)} {
        return 0
    }
    if {[catch {mwr -force 0x0EFF1000 0x5A5AA5A5}]} { return 0 }
    if {[catch {set got [rd_u32 0x0EFF1000]}] || $got != wide(0x5A5AA5A5)} { return 0 }
    set ::g_ddr_mstr  $mstr
    set ::g_ddr_pgsr0 $pg
    return 1
}

proc bringup_ddr64_via_fsbl {fsbl_elf} {
    spk_reset_a53_0
    targets -set -nocase -filter {name =~ "*A53*0*"}
    dow $fsbl_elf
    con

    after 1200
    targets -set -nocase -filter {name =~ "PSU*"}

    set trained 0
    set ss 0xF
    set stat 0
    set pg 0
    for {set i 0} {$i < 45} {incr i} {
        if {![catch {set ss [rd_u32 0xFD1A0108]}] && ($ss & 0xC) == 0} {
            if {![catch {
                set stat [rd_u32 0xFD070004]
                set pg   [rd_u32 0xFD080030]
            }]} {
                if {($stat & 0x7) == 1 && ($pg & wide(0x7FF80000)) == 0 && ($pg & wide(0x0C01)) == wide(0x0C01)} {
                    set trained 1
                    break
                }
            }
        }
        after 250
    }

    after 300
    catch {
        targets -set -nocase -filter {name =~ "*A53*0*"}
        stop
    }
    targets -set -nocase -filter {name =~ "PSU*"}

    if {!$trained} {
        set ::g_ddr_diag_err "FSBL_SPD_NOT_READY(ss=[hex32 $ss],stat=[hex32 $stat],pgsr0=[hex32 $pg])"
        return 0
    }

    foreach test_addr {0x0EFF1000 0x0F000000 0x10000000 0x1C3CF000 0x1F040000 0x20000000 0x24000000} {
        set pat [expr {(wide(0x5A5AA5A5) ^ wide($test_addr)) & wide(0xFFFFFFFF)}]
        if {[catch {mwr -force $test_addr $pat}]} {
            set ::g_ddr_diag_err "DDR_WRITE_ERR([hex32 $test_addr])"
            return 0
        }
        if {[catch {set got [rd_u32 $test_addr]}] || $got != $pat} {
            set ::g_ddr_diag_err "DDR_READ_ERR([hex32 $test_addr])"
            return 0
        }
    }

    set ::g_ddr_mstr  [rd_u32 0xFD070000]
    set ::g_ddr_pgsr0 $pg
    set ::g_ddr_diag_err ""
    return 1
}

proc connect_and_ensure_dap {} {
    connect
    after 1200
    configparams force-mem-accesses 1

    set tgt_list [targets]
    if {[string match "*0x30000021*" $tgt_list] || [string match "*transaction error*" $tgt_list] || ![spk_dap_ok]} {
        if {![spk_sel_psu] || [catch {rst -system}]} {
            catch {
                targets -set -nocase -filter {name =~ "PS TAP*"}
                rst -srst
            }
        }
        wait_dap_ready 8
    }
    if {![spk_dap_ok]} {
        error "DAP_NOT_READY_NEEDS_POR"
    }
}

proc run_boot_eth {argv} {
    if {[llength $argv] != 7} {
        error "USAGE_ERROR_BOOT_ETH"
    }
    set bitfile        [file normalize [lindex $argv 1]]
    set raw_exp_build  [string trim [lindex $argv 2]]
    if {[string equal -nocase $raw_exp_build "auto"] || $raw_exp_build eq "0" || $raw_exp_build eq "0x0"} {
        set expected_build 0
    } else {
        set expected_build [expr {wide($raw_exp_build) & wide(0xFFFFFFFF)}]
    }
    set total_images   [expr {int([lindex $argv 3])}]
    set prefill_images [expr {int([lindex $argv 4])}]
    set board_ip_hex   [expr {wide([lindex $argv 5]) & wide(0xFFFFFFFF)}]
    set udp_port       [expr {int([lindex $argv 6])}]

    if {![file isfile $bitfile]} {
        error "MISSING_BITFILE:$bitfile"
    }

    set board_dir [file normalize [file dirname [info script]]]
    set repo_root [file normalize [file join $board_dir ../../../..]]
    set fsbl_elf  "$repo_root/sw/prebuilt/fsbl.elf"
    set psu_tcl   "$repo_root/sw/prebuilt/psu_init.tcl"
    set eth_elf   "$board_dir/fw_eth_stream/spikformer_eth_stream.elf"

    foreach req [list $fsbl_elf $psu_tcl $eth_elf] {
        if {![file isfile $req]} {
            error "MISSING_ASSET:$req"
        }
    }

    connect_and_ensure_dap
    emit "SPK_EVENT phase=CONNECT_OK"

    set ::g_ddr_diag_err ""
    set ::g_ddr_mstr 0
    set ::g_ddr_pgsr0 0

    if {[check_ddr64_already_live]} {
        targets -set -nocase -filter {name =~ "PSU*"}
        mwr -force 0xFF5E0200 0x00000100
        spk_reset_a53_0
        emit "SPK_EVENT phase=DDR_READY mode=warm_reuse bus_bits=64 mstr=[hex32 $::g_ddr_mstr] pgsr0=[hex32 $::g_ddr_pgsr0]"
        emit "SPK_EVENT phase=PROGRAMMING_PL"
        targets -set -nocase -filter {name =~ "PL*"}
        fpga -file $bitfile
        after 500
        spk_reset_a53_0
    } else {
        targets -set -nocase -filter {name =~ "PSU*"}
        mwr -force 0xFF5E0200 0x00000100
        catch {rst -system}
        if {![wait_dap_ready 12]} {
            error "DAP_NOT_READY_AFTER_JTAG_BOOT_RST"
        }
        emit "SPK_EVENT phase=PROGRAMMING_PL"
        targets -set -nocase -filter {name =~ "PL*"}
        fpga -file $bitfile
        after 500

        set ddr_ok 0
        for {set att 1} {$att <= 2 && !$ddr_ok} {incr att} {
            if {$att > 1} {
                targets -set -nocase -filter {name =~ "PSU*"}
                mwr -force 0xFF5E0200 0x00000100
                catch {rst -system}
                wait_dap_ready 12
                targets -set -nocase -filter {name =~ "PL*"}
                fpga -file $bitfile
                after 500
            }
            if {[bringup_ddr64_via_fsbl $fsbl_elf]} {
                set ddr_ok 1
            }
        }
        if {!$ddr_ok} {
            error "DDR_FSBL_INIT_FAILED:$::g_ddr_diag_err"
        }
        emit "SPK_EVENT phase=DDR_READY mode=cold_fsbl bus_bits=64 mstr=[hex32 $::g_ddr_mstr] pgsr0=[hex32 $::g_ddr_pgsr0]"
    }

    targets -set -nocase -filter {name =~ "PSU*"}
    uplevel #0 [list source $psu_tcl]
    uplevel #0 {
        proc mask_poll {addr mask args} {
            for {set i 0} {$i < 3000} {incr i} {
                set raw [string trim [mrd -force $addr]]
                set hex [lindex [split $raw] end]
                if {![string match "0x*" $hex]} { set hex "0x$hex" }
                set v [expr {wide($hex) & wide(0xFFFFFFFF)}]
                if {($v & $mask) != 0} { return }
            }
        }
    }
    psu_ps_pl_isolation_removal
    catch {psu_afi_config}
    psu_ps_pl_reset_config
    after 300
    if {[rd_u32 0xFF5E00C0] != wide(0x01010F00)} {
        mwr -force 0xFF5E00C0 0x01010F00
        after 200
        psu_ps_pl_reset_config
        after 300
    }

    set ver   [rd_u32 0xA0000008]
    set bld   [rd_u32 0xA000000C]
    set pl0   [rd_u32 0xFF5E00C0]
    set iopll [rd_u32 0xFF5E0020]
    set smag  [rd_u32 0xA0000240]
    if {$ver == 0 || $ver == wide(0xFFFFFFFF) || $bld == 0 || $bld == wide(0xFFFFFFFF) || $pl0 != wide(0x01010F00)} {
        error "PL_REG_INVALID:ver=[hex32 $ver],build=[hex32 $bld],pl0=[hex32 $pl0]"
    }
    if {$expected_build != 0 && $bld != $expected_build} {
        error "PL_BUILD_MISMATCH:got=[hex32 $bld],expected=[hex32 $expected_build]"
    }

    mwr -force 0xA0000000 2
    set g 0
    while {([rd_u32 0xA0000004] & 1) == 0 && $g < 100000} { incr g }
    emit "SPK_EVENT phase=PL_VERIFIED version=[hex32 $ver] build=[hex32 $bld] pl0=[hex32 $pl0] iopll=[hex32 $iopll] stream_magic=[hex32 $smag]"


    # Auto-load runtime Conv weight address table & TF stream length if supported (REG_WEIGHT_MAGIC 0x260 == 0x57545231)
    if {[rd_u32 0xA0000260] == wide(0x57545231)} {
        set conv_tbl "$repo_root/weights/conv_table.bin"
        set tf_strm  "$repo_root/weights/tf_stream.bin"
        if {![file isfile $conv_tbl] || ![file isfile $tf_strm]} {
            error "MISSING_RUNTIME_WEIGHT_TABLES:$conv_tbl"
        }
        set wt_before [rd_u32 0xA000027C]
        set wt_fh [open $conv_tbl rb]
        fconfigure $wt_fh -translation binary
        set wt_n 0
        while {[string length [set wt_rec [read $wt_fh 20]]] == 20} {
            binary scan $wt_rec iuiuiuiuiu wt_slot wt_d0 wt_d1 wt_d2 wt_d3
            mwr -force 0xA0000268 [hex32 $wt_d0]
            mwr -force 0xA000026C [hex32 $wt_d1]
            mwr -force 0xA0000270 [hex32 $wt_d2]
            mwr -force 0xA0000274 [hex32 $wt_d3]
            mwr -force 0xA0000278 [hex32 $wt_slot]
            incr wt_n
        }
        close $wt_fh
        set wt_words [expr {[file size $tf_strm] / 16}]
        mwr -force 0xA0000264 [hex32 $wt_words]
        set wt_stored [expr {([rd_u32 0xA000027C] - $wt_before) & 0xFFFF}]
        set wt_act [rd_u32 0xA0000264]
        if {$wt_n != 128 || $wt_stored != $wt_n || $wt_act != $wt_words} {
            error "RUNTIME_WEIGHT_TABLE_FAILED:n=$wt_n,stored=$wt_stored,words=$wt_act/$wt_words"
        }
        emit "SPK_EVENT phase=RUNTIME_WEIGHTS_LOADED records=$wt_stored tf_words=$wt_act"
    }

    # Clear summary & write Ethernet override mailbox at 0x0EFF0000
    spk_reset_a53_0
    targets -set -nocase -filter {name =~ "PSU*"}
    for {set off 0} {$off < 0xF0} {incr off 4} {
        mwr -force [expr {0x0F000000 + $off}] 0
    }
    mwr -force 0x0EFF0000 0x53504B45
    mwr -force 0x0EFF0004 $total_images
    mwr -force 0x0EFF0008 $prefill_images
    mwr -force 0x0EFF000C $board_ip_hex
    mwr -force 0x0EFF0010 $udp_port
    mwr -force 0x0EFF0014 0

    targets -set -nocase -filter {name =~ "*A53*0*"}
    dow $eth_elf
    catch {rwr pc 0x0}
    set t0_ms [clock milliseconds]
    con
    emit "SPK_EVENT phase=ETH_FW_BOOTING board_ip=[hex32 $board_ip_hex] port=$udp_port"

    targets -set -nocase -filter {name =~ "PSU*"}
    set link_ok 0
    while {([clock milliseconds] - $t0_ms) < 35000} {
        after 150
        if {[catch {
            set magic [rd_u32 0x0F000000]
            set st    [rd_u32 0x0F000008]
            set flt   [rd_u32 0x0F00000C]
            set spd   [rd_u32 0x0F0000C0]
            set phy   [rd_u32 0x0F0000C4]
            set hwrm  [rd_u32 0x0F0000D4]
            set psts  [rd_u32 0x0F0000E4]
        }]} {
            continue
        }
        if {$magic != wide(0x53504B38)} { continue }
        if {$st == 0xEE || ($flt & 0xFFFF) != 0} {
            error "ETH_LINK_DOWN:fault=[hex32 $flt],phy=$phy,bmsr_physts=[hex32 $psts]"
        }
        if {$st >= 2 && $spd > 0} {
            emit "SPK_ETH_READY speed_mbps=$spd phy_addr=$phy hw_ring=$hwrm bmsr_physts=[hex32 $psts]"
            set link_ok 1
            break
        }
    }

    if {!$link_ok} {
        set psts [rd_u32 0x0F0000E4]
        set phy  [rd_u32 0x0F0000C4]
        error "ETH_LINK_TIMEOUT:phy=$phy,bmsr_physts=[hex32 $psts]"
    }

    disconnect
}

proc run_measure_power {argv} {
    if {[llength $argv] != 2} {
        error "USAGE_ERROR_MEASURE_POWER"
    }
    set outdir [file normalize [lindex $argv 1]]
    file mkdir $outdir

    set board_dir [file normalize [file dirname [info script]]]
    set repo_root [file normalize [file join $board_dir ../../../..]]
    set payloads  "$repo_root/weights"
    set sample80  "$repo_root/weights/campaign64_plus16.bin"
    set v4_elf    "$board_dir/fw_r6/steady_diag_v4_r6.elf"

    foreach req [list $v4_elf $sample80 "$payloads/campaign10.bin"] {
        if {![file isfile $req]} {
            error "MISSING_POWER_ASSET:$req"
        }
    }

    connect_and_ensure_dap
    emit "SPK_EVENT phase=POWER_PREP"

    spk_reset_a53_0
    targets -set -nocase -filter {name =~ "PSU*"}
    # Clear completed campaign first so runtime_programming_idle == 1 (done_latched_q == 0),
    # then disable streaming ring mode so steady_diag_v4 runs its standard 16-image window!
    mwr -force 0xA0000000 2
    set g 0
    while {([rd_u32 0xA0000004] & 1) == 0 && $g < 100000} { incr g }
    catch {mwr -force 0xA0000244 0}
    catch {mwr -force 0xA0000248 0}
    mwr -force 0xA0000000 2
    set g 0
    while {([rd_u32 0xA0000004] & 1) == 0 && $g < 100000} { incr g }

    set regions [list \
        [list "$payloads/stem_weight.bin" 0x1F040000 "STEM_W"] \
        [list "$payloads/stem_bias.bin"   0x1F041000 "STEM_B"] \
        [list "$payloads/conv_weight.bin" 0x20000000 "CONV_W"] \
        [list "$payloads/conv_bias.bin"   0x201FC000 "CONV_B"] \
        [list "$payloads/tf_weight.bin"   0x20200000 "TF_W"]   \
        [list "$payloads/tf_bias.bin"     0x20800000 "TF_B"]   \
        [list "$payloads/bpc.bin"         0x24000000 "BPC"]    \
        [list "$payloads/tf_stream.bin"   0x25000000 "TF_STRM"] \
        [list "$payloads/campaign10.bin"  0x10000000 "CAMPAIGN10"] \
        [list "$sample80"                 0x11000000 "SAMPLE80"] \
    ]

    targets -set -nocase -filter {name =~ "PSU*"}
    foreach r $regions {
        lassign $r rpath raddr rlabel
        set sz [file size $rpath]
        set mid [expr {($sz / 8) * 4}]
        set need_dl [expr {$rlabel in {"CAMPAIGN10" "SAMPLE80"} ? 1 : 0}]
        if {!$need_dl && (
            [rd_u32 $raddr] != [file_u32 $rpath 0] ||
            [rd_u32 [expr {$raddr + $mid}]] != [file_u32 $rpath $mid] ||
            [rd_u32 [expr {$raddr + $sz - 4}]] != [file_u32 $rpath [expr {$sz - 4}]]
        )} {
            set need_dl 1
        }
        if {$need_dl} {
            targets -set -nocase -filter {name =~ "*A53*0*"}
            dow -data $rpath [format "0x%08x" $raddr]
            targets -set -nocase -filter {name =~ "PSU*"}
        }
    }

    foreach a {0x0F200000 0x0F200004 0x0F200008 0x0F20000C} {
        mwr -force $a 0
    }

    targets -set -nocase -filter {name =~ "*A53*0*"}
    dow $v4_elf
    catch {rwr pc 0x0}
    set tp0_ms [clock milliseconds]
    con
    emit "SPK_EVENT phase=POWER_RUNNING"

    targets -set -nocase -filter {name =~ "PSU*"}
    set prev_pstage -1
    set p_done 0
    while {([clock milliseconds] - $tp0_ms) < 240000} {
        after 500
        if {[catch {
            set pmagic [rd_u32 0x0F200000]
            set pstage [rd_u32 0x0F200004]
            set plen   [rd_u32 0x0F200008]
        }]} {
            continue
        }
        if {$pstage != $prev_pstage && $pstage > 0} {
            emit "SPK_POWER_STAGE stage=$pstage bytes=$plen elapsed_ms=[expr {[clock milliseconds] - $tp0_ms}]"
            set prev_pstage $pstage
        }
        if {$pmagic == wide(0x474F5057)} {
            set p_done 1
            break
        }
    }

    targets -set -nocase -filter {name =~ "*A53*0*"}
    catch {stop}
    targets -set -nocase -filter {name =~ "PSU*"}

    set pmagic [rd_u32 0x0F200000]
    set pstage [rd_u32 0x0F200004]
    set plen   [rd_u32 0x0F200008]
    set perr   [rd_u32 0x0F20000C]
    set p_wall_ms [expr {[clock milliseconds] - $tp0_ms}]

    if {!$p_done || $pmagic != wide(0x474F5057) || $plen <= 0 || $plen >= 122880} {
        error "STEADY_POWER_FAILED:magic=[hex32 $pmagic],stage=$pstage,err=$perr,bytes=$plen"
    }

    set v4_file "$outdir/steady_v4.bin"
    if {[file exists $v4_file]} { file delete -force $v4_file }
    mrd -force -bin -file $v4_file 0x0F200010 [expr {($plen + 3) / 4}]
    emit "SPK_POWER_DONE stage=$pstage err=$perr bytes=$plen wall_ms=$p_wall_ms file=$v4_file"

    catch {spk_reset_a53_0}
    disconnect
}

proc dispatch {argv} {
    if {[llength $argv] < 1} {
        error "USAGE_ERROR"
    }
    set mode [lindex $argv 0]
    if {$mode eq "boot_eth"} {
        run_boot_eth $argv
    } elseif {$mode eq "measure_power"} {
        run_measure_power $argv
    } else {
        error "UNKNOWN_MODE:$mode"
    }
}

if {[catch {dispatch $argv} err]} {
    emit "SPK_ERROR $err"
    catch {disconnect}
    exit 1
}
exit 0
