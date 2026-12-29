if {$argc != 2} {
    error "Usage: xsct program_and_stage_r1.tcl <bitfile> <expected_build_id>"
}
set bitfile [file normalize [lindex $argv 0]]
set expected_build [expr {[lindex $argv 1]}]
if {![file isfile $bitfile]} {
    error "Missing bitfile: $bitfile"
}

set repo_root [file normalize [file join [file dirname [info script]] ../../../..]]
set fsbl     "$repo_root/sw/prebuilt/fsbl.elf"
set psu_tcl  "$repo_root/sw/prebuilt/psu_init.tcl"
set payloads "$repo_root/weights"
set sample80 "$repo_root/weights/campaign64_plus16.bin"

proc rd {addr} {
    set raw [mrd -force $addr]
    set hex [lindex [split [string trim $raw]] end]
    if {![string match "0x*" $hex]} { set hex "0x$hex" }
    return [expr {$hex}]
}

proc file_u32 {path offset} {
    set fh [open $path rb]
    fconfigure $fh -translation binary
    seek $fh $offset
    binary scan [read $fh 4] iu val
    close $fh
    return [expr {$val & 0xFFFFFFFF}]
}

connect
configparams force-mem-accesses 1

# When the board sits in SD boot mode (BOOT_MODE_POR=0xE) without a boot image, after POR / rst -system the
# BootROM's failing SD boot eventually wedges the DAP AXI-AP. Recover with rst -system, then immediately force JTAG boot via
# BOOT_MODE_USER (0x100, survives a system reset) and reset again so the PS idles cleanly; DDR is brought up by the FSBL below.
proc spk_sel_psu {} {
    catch {targets}
    foreach f {{name =~ "PSU*"} {name =~ "DAP*"}} { if {![catch {targets -set -nocase -filter $f}]} { return 1 } }
    return 0
}
proc spk_dap_ok {} { if {![spk_sel_psu]} { return 0 }; return [expr {![catch {mwr -force 0xFFFF0000 0x14000000}]}] }
set spk_ok [spk_dap_ok]
if {!$spk_ok} {
    puts "DAP_NOT_READY -> rst -system"
    spk_sel_psu
    catch {rst -system} e; puts "RST1 $e"
    after 2000
    set spk_ok [spk_dap_ok]
}
if {!$spk_ok} { error "DAP still not ready after rst -system" }
set bm_user [rd 0xFF5E0200]
if {($bm_user & 0x100) == 0} {
    puts [format "FORCING_JTAG_BOOT BOOT_MODE_USER 0x%08x -> 0x00000100 ; rst -system" $bm_user]
    mwr -force 0xFF5E0200 0x00000100
    rst -system
    after 2000
    if {![spk_dap_ok]} { error "DAP not ready after JTAG-boot reset" }
}
puts [format "BOOT_MODE_USER 0x%08x" [rd 0xFF5E0200]]
targets -set -nocase -filter {name =~ "PSU*"}
mwr -force 0xFFFF0000 0x14000000
set apu_rst [rd 0xFD1A0104]
if {($apu_rst & 0x0501) != 0} {
    puts [format "RELEASING_RST_FPD_APU 0x%08x -> 0x0000380E" $apu_rst]
    mwr -force 0xFD1A0104 0x0000380E
    after 300
}

# Stop A53#0 cleanly before checking DDR or reprogramming PL
catch {
    targets -set -nocase -filter {name =~ "*A53*0*"}
    stop
}
targets -set -nocase -filter {name =~ "PSU*"}

set ddr_ok 0
# ZCU102 Rev 1.1 uses metal-shielded x16 4GB DDR4 SODIMM (MTA4ATF51264HZ-2G6E1, Xilinx AR# 71961):
# RST_DDR_SS[1:0] are reserved 2'b11 (normal out-of-reset value = 0x3, reset mask = 0xC).
# Static psu_init.tcl is hardcoded for legacy x8 (4 Bank Groups) and fails DX4/DX5; always use fsbl.elf (I2C SPD auto-detect).
set ddr_ss [rd 0xFD1A0108]
puts [format "RST_DDR_SS 0x%08x" $ddr_ss]
set pg0 0
set stat0 0
if {($ddr_ss & 0xC) == 0} {
    catch {set pg0 [rd 0xFD080030]}
    catch {set stat0 [rd 0xFD070004]}
}
puts [format "PGSR0 0x%08x DDRC_STAT 0x%08x" $pg0 $stat0]
if {($ddr_ss & 0xC) == 0 && ($stat0 & 0x7) == 1 && ($pg0 & 0x0C01) == 0x0C01 && ($pg0 & 0x7FF80000) == 0 && ![catch {mwr -force 0x0EFF1000 0x5A5A5A5A}]} {
    if {![catch {set v [mrd -force 0x0EFF1000]}]} {
        if {[string match "*5A5A5A5A*" $v]} { set ddr_ok 1 }
    }
}
if {!$ddr_ok} {
    puts "BOOTING_FSBL_FOR_DDR_SPD_X16..."
    mwr -force 0xFF5E0200 0x00000100
    targets -set -nocase -filter {name =~ "*A53*0*"}
    rst -processor -clear-registers
    after 200
    catch {stop}
    dow $fsbl
    con
    after 1200
    targets -set -nocase -filter {name =~ "PSU*"}
    for {set i 0} {$i < 45} {incr i} {
        if {[catch {set ss [rd 0xFD1A0108]}] || ($ss & 0xC) != 0} { after 250; continue }
        if {[catch {set stat [rd 0xFD070004]}] || ($stat & 0x7) != 1} { after 250; continue }
        if {[catch {set pg [rd 0xFD080030]}] || ($pg & 0x0C01) != 0x0C01 || ($pg & 0x7FF80000) != 0} { after 250; continue }
        after 300
        catch {
            targets -set -nocase -filter {name =~ "*A53*0*"}
            stop
        }
        targets -set -nocase -filter {name =~ "PSU*"}
        if {![catch {mwr -force 0x0EFF1000 0x5A5A5A5A}]} {
            if {![catch {set v [mrd -force 0x0EFF1000]}]} {
                if {[string match "*5A5A5A5A*" $v]} {
                    set ddr_ok 1
                    puts [format "DDR_OK_VIA_FSBL_SPD PGSR0=0x%08x MSTR=0x%08x" $pg [rd 0xFD070000]]
                    break
                }
            }
        }
        after 250
    }
    targets -set -nocase -filter {name =~ "*A53*0*"}
    catch {stop}
}
if {!$ddr_ok} {
    disconnect
    error "DDR4 initialization failed"
}

puts "PROGRAMMING_BITSTREAM $bitfile ..."
targets -set -nocase -filter {name =~ "PL*"}
fpga -file $bitfile
after 500

targets -set -nocase -filter {name =~ "PSU*"}
mwr -force 0xFFFF0000 0x14000000
targets -set -nocase -filter {name =~ "*A53*0*"}
rst -processor -clear-registers
after 200
catch {stop}

targets -set -nocase -filter {name =~ "PSU*"}
source $psu_tcl
psu_ps_pl_isolation_removal
catch {psu_afi_config}
psu_ps_pl_reset_config
after 400

# Ensure canonical 300 MHz PL0_REF_CTRL = 0x01010F00
set pl0 [rd 0xFF5E00C0]
if {$pl0 != 0x01010F00} {
    puts [format "SETTING_PL0_REF_CTRL 0x%08x -> 0x01010F00" $pl0]
    mwr -force 0xFF5E00C0 0x01010F00
    after 200
    psu_ps_pl_reset_config
    after 300
}

set ver [rd 0xA0000008]
set bld [rd 0xA000000C]
set pl0 [rd 0xFF5E00C0]
puts [format "PL_PROGRAMMED VERSION=0x%08x BUILD=0x%08x PL0_REF_CTRL=0x%08x" $ver $bld $pl0]
if {$ver != 0x56355032 || $bld != $expected_build || $pl0 != 0x01010F00} {
    disconnect
    error [format "PL verification failed: ver=0x%08x build=0x%08x (expected 0x%08x) pl0=0x%08x" $ver $bld $expected_build $pl0]
}

# Clear accelerator to clean idle state
mwr -force 0xA0000000 2
set g 0
while {([rd 0xA0000004] & 1) == 0 && $g < 100000} { incr g }

# Verify / stage all 9 DDR payload regions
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

targets -set -nocase -filter {name =~ "*A53*0*"}
foreach r $regions {
    lassign $r path addr label
    set sz [file size $path]
    set mid [expr {($sz / 8) * 4}]
    if {[rd $addr] != [file_u32 $path 0] ||
        [rd [expr {$addr + $mid}]] != [file_u32 $path $mid] ||
        [rd [expr {$addr + $sz - 4}]] != [file_u32 $path [expr {$sz - 4}]]} {
        puts [format "DOWNLOAD %-10s -> 0x%08x (%d bytes)" $label $addr $sz]
        dow -data $path [format 0x%08x $addr]
    } else {
        puts [format "RESIDENT %-10s @ 0x%08x OK" $label $addr]
    }
}


# Auto-load runtime Conv weight address table & TF stream length if supported (REG_WEIGHT_MAGIC 0x260 == 0x57545231)
targets -set -nocase -filter {name =~ "PSU*"}
if {[rd 0xA0000260] == 0x57545231} {
    set conv_tbl "$payloads/conv_table.bin"
    set tf_strm  "$payloads/tf_stream.bin"
    if {![file isfile $conv_tbl] || ![file isfile $tf_strm]} {
        disconnect
        error "Missing runtime weight tables: $conv_tbl"
    }
    set wt_before [rd 0xA000027C]
    set wt_fh [open $conv_tbl rb]
    fconfigure $wt_fh -translation binary
    set wt_n 0
    while {[string length [set wt_rec [read $wt_fh 20]]] == 20} {
        binary scan $wt_rec iuiuiuiuiu wt_slot wt_d0 wt_d1 wt_d2 wt_d3
        mwr -force 0xA0000268 [format "0x%08x" [expr {wide($wt_d0) & wide(0xFFFFFFFF)}]]
        mwr -force 0xA000026C [format "0x%08x" [expr {wide($wt_d1) & wide(0xFFFFFFFF)}]]
        mwr -force 0xA0000270 [format "0x%08x" [expr {wide($wt_d2) & wide(0xFFFFFFFF)}]]
        mwr -force 0xA0000274 [format "0x%08x" [expr {wide($wt_d3) & wide(0xFFFFFFFF)}]]
        mwr -force 0xA0000278 [format "0x%08x" [expr {wide($wt_slot) & wide(0xFFFFFFFF)}]]
        incr wt_n
    }
    close $wt_fh
    set wt_words [expr {[file size $tf_strm] / 16}]
    mwr -force 0xA0000264 [format "0x%08x" $wt_words]
    set wt_stored [expr {([rd 0xA000027C] - $wt_before) & 0xFFFF}]
    set wt_act [rd 0xA0000264]
    if {$wt_n != 128 || $wt_stored != $wt_n || $wt_act != $wt_words} {
        disconnect
        error [format "Runtime weight table load failed: n=%d stored=%d words=%d/%d" $wt_n $wt_stored $wt_act $wt_words]
    }
    puts [format "RUNTIME_WEIGHTS_READY records=%d tf_words=%d" $wt_stored $wt_act]
}

set st [rd 0xA0000004]
set flt [rd 0xA000003C]
puts [format "STAGE_READY status=0x%08x fault=0x%08x" $st $flt]
disconnect
exit 0
