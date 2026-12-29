# ZCU102 300 MHz JTAG deployment, full-dataset inference & steady-state cycle/PL-power runner.
# Invoked by run_sd.py / deploy_and_run_r6_full50k.py via Xilinx XSCT.
#
# Hardware & iteration invariants:
#   1. Supports arbitrary future circuit versions: pass expected_build_id = "auto" (0) to read & lock onto
#      the live REG_BUILD_ID (0xA000000C) and REG_VERSION (0xA0000008) directly from the programmed PL.
#   2. Warm-DDR reuse on back-to-back runs: if 64-bit DDR4 is ALREADY trained and active (RST_DDR_SS[3:2]==0,
#      DDRC_STAT==1, PGSR0[30:19]==0 & 0x0C01), NEVER issue rst -system (resetting PS/DDRC while PL & CoreSight
#      are active can wedge AXI-AP 0x30000021); instead reset A53#0 cleanly and reprogram PL directly.
#   3. Cold power-on boot: uses fsbl.elf (XFsbl_DdrInit I2C SPD auto-detection) for zero-error 64-bit 4GB DDR4
#      calibration on metal-shielded x16 ZCU102 Rev 1.1 SODIMMs (Xilinx AR# 71961).
#   4. Pure ASCII event/error messages so XSCT on Windows CP936/UTF-8 locales never produces Mojibake.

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

# Non-wedging APB check: returns 1 if 64-bit DDR4 is already trained and responsive (warm re-run).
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

# Bring up PS + full 64-bit 4GB DDR4 dynamically via ZCU102 FSBL I2C SPD auto-detection.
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

    set base 0x10000000
    if {[catch {mwr -force $base 0xCAFE0000}]} {
        set ::g_ddr_diag_err "DDR_BASE_WRITE_ERR"
        return 0
    }
    for {set b 2} {$b <= 28} {incr b} {
        set a [expr {$base ^ (1 << $b)}]
        if {[catch {mwr -force $a [expr {0xCAFE0000 | $b}]}]} {
            set ::g_ddr_diag_err "DDR_ADDR_WRITE_ERR_BIT_$b"
            return 0
        }
    }
    if {[catch {set bgot [rd_u32 $base]}] || $bgot != wide(0xCAFE0000)} {
        set ::g_ddr_diag_err "DDR_BASE_READ_MISMATCH([hex32 $bgot])"
        return 0
    }
    for {set b 2} {$b <= 28} {incr b} {
        set a [expr {$base ^ (1 << $b)}]
        set exp [expr {wide(0xCAFE0000 | $b)}]
        if {[catch {set got [rd_u32 $a]}] || $got != $exp} {
            set ::g_ddr_diag_err "DDR_ADDR_MISMATCH_BIT_$b"
            return 0
        }
    }
    foreach test_addr {0x0EFF1000 0x0F000000 0x10400000 0x1F040000 0x20000000 0x24000000} {
        set pat [expr {(wide(0x5A5AA5A5) ^ wide($test_addr)) & wide(0xFFFFFFFF)}]
        if {[catch {mwr -force $test_addr $pat}]} { return 0 }
        if {[catch {set got [rd_u32 $test_addr]}] || $got != $pat} { return 0 }
    }

    set ::g_ddr_mstr  [rd_u32 0xFD070000]
    set ::g_ddr_pgsr0 $pg
    set ::g_ddr_diag_err ""
    return 1
}

proc run_main {argv} {
    if {[llength $argv] != 7} {
        error "USAGE_ERROR"
    }

    set bitfile        [file normalize [lindex $argv 0]]
    set raw_exp_build  [string trim [lindex $argv 1]]
    if {[string equal -nocase $raw_exp_build "auto"] || $raw_exp_build eq "0" || $raw_exp_build eq "0x0" || $raw_exp_build eq "0x00000000"} {
        set expected_build 0
    } else {
        set expected_build [expr {wide($raw_exp_build) & wide(0xFFFFFFFF)}]
    }
    set outdir         [file normalize [lindex $argv 2]]
    set step_images    [expr {int([lindex $argv 3])}]
    set total_chunks   [expr {int([lindex $argv 4])}]
    set per_chunk      [expr {int([lindex $argv 5])}]
    set run_power      [expr {int([lindex $argv 6])}]
    set total_images   [expr {$total_chunks * $per_chunk}]

    if {![file isfile $bitfile]} {
        error "MISSING_BITFILE:$bitfile"
    }
    file mkdir $outdir

    set board_dir [file normalize [file dirname [info script]]]
    set repo_root [file normalize [file join $board_dir ../../../..]]
    set fsbl_elf  "$repo_root/sw/prebuilt/fsbl.elf"
    set psu_tcl   "$repo_root/sw/prebuilt/psu_init.tcl"
    set sd_elf    "$repo_root/sw/prebuilt/spikformer_sd.elf"
    set payloads  "$repo_root/weights"
    set sample80  "$repo_root/weights/campaign64_plus16.bin"
    set v4_elf    "$board_dir/fw_r6/steady_diag_v4_r6.elf"

    foreach req [list $fsbl_elf $psu_tcl $sd_elf] {
        if {![file isfile $req]} {
            error "MISSING_ASSET:$req"
        }
    }
    if {$run_power} {
        foreach req [list $v4_elf $sample80 "$payloads/campaign10.bin"] {
            if {![file isfile $req]} {
                error "MISSING_POWER_ASSET:$req"
            }
        }
    }

    connect
    after 1500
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
    emit "SPK_EVENT phase=CONNECT_OK"

    set ::g_ddr_diag_err ""
    set ::g_ddr_mstr 0
    set ::g_ddr_pgsr0 0

    # Check if 64-bit DDR4 is already trained & live (warm re-run -> avoid rst -system!)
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
        # Cold power-on path: force JTAG boot mode, rst -system while PS-PL is isolated, program PL, then boot FSBL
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

    # Step 3: Enforce PL0_REF_CTRL = 0x01010F00 (100 MHz -> MMCM 300.000 MHz), remove PS-PL isolation, pulse PL reset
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
    if {$ver == 0 || $ver == wide(0xFFFFFFFF) || $bld == 0 || $bld == wide(0xFFFFFFFF) || $pl0 != wide(0x01010F00)} {
        error "PL_REG_INVALID:ver=[hex32 $ver],build=[hex32 $bld],pl0=[hex32 $pl0]"
    }
    if {$expected_build != 0 && $bld != $expected_build} {
        error "PL_BUILD_MISMATCH:got=[hex32 $bld],expected=[hex32 $expected_build]"
    }
    set active_build $bld

    mwr -force 0xA0000000 2
    set g 0
    while {([rd_u32 0xA0000004] & 1) == 0 && $g < 100000} { incr g }
    # Ensure streaming-ring shell is disabled for SD-card chunked batch campaigns
    catch {mwr -force 0xA0000244 0}
    catch {mwr -force 0xA0000248 0}
    mwr -force 0xA0000000 2
    set g 0
    while {([rd_u32 0xA0000004] & 1) == 0 && $g < 100000} { incr g }
    emit "SPK_EVENT phase=PL_VERIFIED version=[hex32 $ver] build=[hex32 $active_build] pl0=[hex32 $pl0] iopll=[hex32 $iopll]"

    # Stage weights & runtime Conv address table for runtime-weight bitstreams (REG_WEIGHT_MAGIC 0x260 == 0x57545231)
    set sd_ovr_flags 0x00000006
    if {[rd_u32 0xA0000260] == wide(0x57545231)} {
        set sd_regions [list \
            [list "$payloads/stem_weight.bin" 0x1F040000] \
            [list "$payloads/stem_bias.bin"   0x1F041000] \
            [list "$payloads/conv_weight.bin" 0x20000000] \
            [list "$payloads/conv_bias.bin"   0x201FC000] \
            [list "$payloads/tf_weight.bin"   0x20200000] \
            [list "$payloads/tf_bias.bin"     0x20800000] \
            [list "$payloads/bpc.bin"         0x24000000] \
            [list "$payloads/tf_stream.bin"   0x25000000] \
        ]
        foreach r $sd_regions {
            lassign $r rpath raddr
            if {![file isfile $rpath]} { error "MISSING_WEIGHT:$rpath" }
            set sz [file size $rpath]
            set mid [expr {($sz / 8) * 4}]
            targets -set -nocase -filter {name =~ "PSU*"}
            if {[rd_u32 $raddr] != [file_u32 $rpath 0] ||
                [rd_u32 [expr {$raddr + $mid}]] != [file_u32 $rpath $mid] ||
                [rd_u32 [expr {$raddr + $sz - 4}]] != [file_u32 $rpath [expr {$sz - 4}]]} {
                targets -set -nocase -filter {name =~ "*A53*0*"}
                dow -data $rpath [format "0x%08x" $raddr]
                targets -set -nocase -filter {name =~ "PSU*"}
            }
        }
        set conv_tbl "$payloads/conv_table.bin"
        set tf_strm  "$payloads/tf_stream.bin"
        if {![file isfile $conv_tbl]} { error "MISSING_RUNTIME_WEIGHT_TABLE:$conv_tbl" }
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
        set sd_ovr_flags 0x00000007
    } else {
        set tfs_path "$payloads/tf_stream.bin"
        if {[file isfile $tfs_path]} {
            set tfs_sz [file size $tfs_path]
            set tfs_mid [expr {($tfs_sz / 8) * 4}]
            targets -set -nocase -filter {name =~ "PSU*"}
            if {[rd_u32 0x25000000] != [file_u32 $tfs_path 0] ||
                [rd_u32 [expr {0x25000000 + $tfs_mid}]] != [file_u32 $tfs_path $tfs_mid] ||
                [rd_u32 [expr {0x25000000 + $tfs_sz - 4}]] != [file_u32 $tfs_path [expr {$tfs_sz - 4}]]} {
                targets -set -nocase -filter {name =~ "*A53*0*"}
                dow -data $tfs_path 0x25000000
                targets -set -nocase -filter {name =~ "PSU*"}
            }
        }
    }

    # Step 4: Reset Cortex-A53 #0 cleanly, stage JTAG override block, download spikformer_sd.elf, verify & launch
    spk_reset_a53_0

    targets -set -nocase -filter {name =~ "PSU*"}
    for {set off 0} {$off < 0xC0} {incr off 4} {
        mwr -force [expr {0x0F000000 + $off}] 0
    }
    mwr -force 0x0F140000 0

    mwr -force 0x0EFF0000 0x53504B4F
    mwr -force 0x0EFF0004 $total_chunks
    mwr -force 0x0EFF0008 $per_chunk
    mwr -force 0x0EFF000C 1
    mwr -force 0x0EFF0010 0
    mwr -force 0x0EFF0014 $sd_ovr_flags
    mwr -force 0x0EFF0018 0
    mwr -force 0x0EFF001C 0

    targets -set -nocase -filter {name =~ "*A53*0*"}
    dow $sd_elf

    targets -set -nocase -filter {name =~ "PSU*"}
    set vec0 [rd_u32 0x00000000]
    if {$vec0 != wide(0x1400024e)} {
        error "ELF_VEC0_MISMATCH:[hex32 $vec0]"
    }
    for {set k 0} {$k < 16} {incr k} {
        set got_w [rd_u32 [expr {0x00000938 + $k * 4}]]
        set exp_w [expr {wide(0xd2800000) + $k}]
        if {$got_w != $exp_w} {
            error "ELF_BOOT_VERIFY_MISMATCH:k=$k,got=[hex32 $got_w]"
        }
    }

    targets -set -nocase -filter {name =~ "*A53*0*"}
    catch {rwr pc 0x0}
    set t0_ms [clock milliseconds]
    con
    emit "SPK_EVENT phase=ELF_RUNNING chunks=$total_chunks per_chunk=$per_chunk total_images=$total_images step_images=$step_images"

    catch {targets -set -nocase -filter {name =~ "PSU*"}}

    set prev_stage         -1
    set sweep_announced    0
    set next_milestone     $step_images
    if {$next_milestone > $total_images} {
        set next_milestone $total_images
    }
    set last_reported_imgs 0
    set last_seen_chunks   0
    set last_adv_ms        $t0_ms
    set consec_rd_errs     0
    set timeout_ms         2400000

    while {([clock milliseconds] - $t0_ms) < $timeout_ms} {
        after 100
        set now_ms [clock milliseconds]

        if {[catch {
            set magic [rd_u32 0x0F000000]
            set st    [rd_u32 0x0F000008]
            set chks  [rd_u32 0x0F000090]
            set flt   [rd_u32 0x0F00000C]
        } rd_err]} {
            incr consec_rd_errs
            if {$consec_rd_errs >= 20} {
                error "DDR_POLL_TIMEOUT"
            }
            continue
        }
        set consec_rd_errs 0

        if {$magic != wide(0x53504B38)} {
            continue
        }

        if {$st != $prev_stage} {
            emit "SPK_STAGE stage=$st host_ms=[expr {$now_ms - $t0_ms}]"
            set prev_stage $st
            set last_adv_ms $now_ms
        }

        if {!$sweep_announced && $st >= 4 && $st != 0xEE} {
            set lbls [rd_u32 0x0F000098]
            emit "SPK_EVENT phase=SWEEP_STARTED labels_loaded=$lbls host_ms=[expr {$now_ms - $t0_ms}]"
            set sweep_announced 1
            set last_adv_ms $now_ms
        }

        if {$chks != $last_seen_chunks} {
            set last_seen_chunks $chks
            set last_adv_ms $now_ms
        } elseif {$st == 4 && ($now_ms - $last_adv_ms) > 120000} {
            error "INFERENCE_STALLED:chunk=$chks,status=$st,fault=[hex32 $flt]"
        }

        set done_imgs [expr {$chks * $per_chunk}]
        if {$done_imgs >= $next_milestone || ($st == 9 && $done_imgs > $last_reported_imgs)} {
            for {set tr 0} {$tr < 6} {incr tr} {
                set c1    [rd_u32 0x0F000090]
                set hits  [rd_u32 0x0F00009C]
                set lbls  [rd_u32 0x0F000098]
                set lcyc  [rd_u32 0x0F0000A0]
                set minc  [rd_u32 0x0F0000A4]
                set maxc  [rd_u32 0x0F0000A8]
                set chi1  [rd_u32 0x0F0000B4]
                set clo   [rd_u32 0x0F0000B0]
                set chi2  [rd_u32 0x0F0000B4]
                set ems   [rd_u32 0x0F0000B8]
                set flt2  [rd_u32 0x0F00000C]
                set c2    [rd_u32 0x0F000090]
                if {$c1 == $c2 && $chi1 == $chi2} { break }
            }
            set snap_imgs [expr {$c1 * $per_chunk}]
            if {$snap_imgs > $last_reported_imgs} {
                set tot_cyc [expr {(wide($chi2) << 32) | wide($clo)}]
                set h_ms    [expr {$now_ms - $t0_ms}]
                emit "SPK_PROGRESS imgs=$snap_imgs target=$total_images chunks=$c1 hits=$hits labels=$lbls total_cycles=$tot_cyc last_chunk_cycles=$lcyc min_chunk_cycles=$minc max_chunk_cycles=$maxc fw_ms=$ems host_ms=$h_ms fault=[hex32 $flt2]"
                set last_reported_imgs $snap_imgs
                while {$next_milestone <= $snap_imgs} {
                    incr next_milestone $step_images
                }
            }
        }

        if {$st == 9 || $st == 0xEE || ($flt & 0xFFFF) != 0} {
            break
        }
    }

    set wall_ms [expr {[clock milliseconds] - $t0_ms}]

    targets -set -nocase -filter {name =~ "*A53*0*"}
    catch {stop}
    targets -set -nocase -filter {name =~ "PSU*"}

    set st      [rd_u32 0x0F000008]
    set n_imgs  [rd_u32 0x0F000004]
    set n_hits  [rd_u32 0x0F00009C]
    set n_lbls  [rd_u32 0x0F000098]
    set n_chks  [rd_u32 0x0F000090]
    set flt     [rd_u32 0x0F00000C]
    set clo     [rd_u32 0x0F0000B0]
    set chi     [rd_u32 0x0F0000B4]
    set minc    [rd_u32 0x0F0000A4]
    set maxc    [rd_u32 0x0F0000A8]
    set f23m    [rd_u32 0x0F0000AC]
    set fw_ms   [rd_u32 0x0F0000B8]
    set ver2    [rd_u32 0xA0000008]
    set bld2    [rd_u32 0xA000000C]
    set pl02    [rd_u32 0xFF5E00C0]
    set tot_cyc [expr {(wide($chi) << 32) | wide($clo)}]

    emit "SPK_DONE stage=$st imgs=$n_imgs hits=$n_hits labels=$n_lbls chunks=$n_chks total_cycles=$tot_cyc min_chunk_cycles=$minc max_chunk_cycles=$maxc f23_mask=[hex32 $f23m] fault=[hex32 $flt] version=[hex32 $ver2] build=[hex32 $bld2] pl0=[hex32 $pl02] fw_ms=$fw_ms wall_ms=$wall_ms"

    if {$st != 9 || $flt != 0 || $n_imgs != $total_images || $n_chks != $total_chunks || $bld2 != $active_build} {
        error "FULL50K_VERIFICATION_FAILED:stage=$st,imgs=$n_imgs/$total_images,chunks=$n_chks/$total_chunks,fault=[hex32 $flt],build=[hex32 $bld2]"
    }

    set res_file "$outdir/full50k_results.bin"
    set cyc_file "$outdir/full50k_cycles.bin"
    if {[file exists $res_file]} { file delete -force $res_file }
    if {[file exists $cyc_file]} { file delete -force $cyc_file }
    mrd -force -bin -file $res_file 0x0F010000 [expr {$n_imgs * 3}]
    mrd -force -bin -file $cyc_file 0x0F100000 $n_chks
    emit "SPK_DUMPED results=$res_file cycles=$cyc_file"

    # Step 5: Live on-board steady-state single-image cycles & TI INA226 PMBus PL 7-rail power measurement
    if {$run_power} {
        emit "SPK_EVENT phase=POWER_PREP"
        targets -set -nocase -filter {name =~ "PSU*"}
        mwr -force 0xA0000000 2
        set g 0
        while {([rd_u32 0xA0000004] & 1) == 0 && $g < 100000} { incr g }

        spk_reset_a53_0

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
            set need_dl 0
            if {[rd_u32 $raddr] != [file_u32 $rpath 0] ||
                [rd_u32 [expr {$raddr + $mid}]] != [file_u32 $rpath $mid] ||
                [rd_u32 [expr {$raddr + $sz - 4}]] != [file_u32 $rpath [expr {$sz - 4}]]} {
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
    }

    # Park A53#0 cleanly at reset state (MMU/caches OFF) before disconnecting so subsequent runs are 100% clean
    catch {spk_reset_a53_0}
    disconnect
}

if {[catch {run_main $argv} err]} {
    emit "SPK_ERROR $err"
    catch {disconnect}
    exit 1
}
exit 0

