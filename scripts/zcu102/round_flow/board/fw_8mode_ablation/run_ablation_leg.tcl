# Run one parameterized 300 MHz 8-mode ablation leg on ZCU102 without reprogramming FPGA.
# Usage: xsct run_abl300_leg.tcl <expected_build_id> <elf> <report.bin> <payload80.bin>
#                                <mode> <batch_cnt> <f23_mask> <abl_ctrl> <warmup> <meas> <round_param> <flags> <stage_s80>
if {$argc != 13} {
    error "Usage: expected_build elf report.bin sample80.bin mode batch_cnt f23_mask abl_ctrl warmup meas round_param flags stage_s80"
}
set expected_build [expr {[lindex $argv 0]}]
set elf            [file normalize [lindex $argv 1]]
set report         [file normalize [lindex $argv 2]]
set sample_payload [file normalize [lindex $argv 3]]
set cfg_mode       [expr {[lindex $argv 4]}]
set cfg_cnt        [expr {[lindex $argv 5]}]
set cfg_f23        [expr {[lindex $argv 6]}]
set cfg_abl        [expr {[lindex $argv 7]}]
set cfg_warm       [expr {[lindex $argv 8]}]
set cfg_meas       [expr {[lindex $argv 9]}]
set cfg_param      [expr {[lindex $argv 10]}]
set cfg_flags      [expr {[lindex $argv 11]}]
set stage_s80      [expr {[lindex $argv 12]}]

if {[file exists $report]} { error "Report already exists: $report" }

proc rd {addr} {
    set value [lindex [split [string trim [mrd -force $addr]]] end]
    return [expr "0x$value"]
}

connect
configparams force-mem-accesses 1
targets -set -nocase -filter {name =~ "PSU*"}
set ver [rd 0xA0000008]
set bld [rd 0xA000000C]
set pl0 [rd 0xFF5E00C0]
if {$ver != 0x56355032 || $bld != $expected_build} {
    disconnect
    error [format "LIVE_BUILD_ID_MISMATCH ver=0x%08x build=0x%08x expected=0x%08x" $ver $bld $expected_build]
}
if {$pl0 != 0x01010F00} {
    disconnect
    error [format "EXPECTED_CANONICAL_PL0 got=0x%08x" $pl0]
}

targets -set -nocase -filter {name =~ "*A53*0*"}
catch {stop}
rst -processor -clear-registers
after 150
catch {stop}

if {$stage_s80 != 0} {
    puts "STAGING_SAMPLE80 -> 0x11000000"
    dow -data $sample_payload 0x11000000
}

# Write ABL3 runtime mailbox config at 0x0F1FF000
targets -set -nocase -filter {name =~ "PSU*"}
mwr -force 0x0F1FF000 0x41424C33
mwr -force 0x0F1FF004 $cfg_mode
mwr -force 0x0F1FF008 $cfg_cnt
mwr -force 0x0F1FF00C $cfg_f23
mwr -force 0x0F1FF010 $cfg_abl
mwr -force 0x0F1FF014 $cfg_warm
mwr -force 0x0F1FF018 $cfg_meas
mwr -force 0x0F1FF01C $cfg_param
mwr -force 0x0F1FF020 $cfg_flags

foreach a {0x0F200000 0x0F200004 0x0F200008 0x0F20000C} { mwr -force $a 0 }

targets -set -nocase -filter {name =~ "*A53*0*"}
dow $elf
con

targets -set -nocase -filter {name =~ "PSU*"}
set max_sec 600
for {set t 0} {$t < $max_sec} {incr t} {
    after 1000
    if {$t % 20 == 0} {
        puts [format "ABL300_POLL t=%d stage=%d bytes=%d f23_act=0x%x abl_act=0x%x" $t [rd 0x0F200004] [rd 0x0F200008] [rd 0xA0000218] [rd 0xA0000238]]
    }
    if {[rd 0x0F200000] == 0x474F5057} { break }
}

set magic  [rd 0x0F200000]
set stage  [rd 0x0F200004]
set len    [rd 0x0F200008]
set err    [rd 0x0F20000C]
set pl0end [rd 0xFF5E00C0]
set f23act [rd 0xA0000218]
set ablact [expr {[rd 0xA0000238] & 15}]

if {$len > 0 && $len < 524288} {
    mrd -force -bin -file $report 0x0F200010 [expr {($len + 3) / 4}]
    puts [format "SAVED_REPORT bytes=%d f23_act=%d abl_act=%d path=%s" $len $f23act $ablact $report]
}
disconnect

if {$magic != 0x474F5057 || $stage != 99 || $err != 0 || $pl0end != 0x01010F00} {
    error [format "ABL300_LEG_FAILED magic=0x%08x stage=%d err=%d pl0=0x%08x f23_act=%d abl_act=%d" $magic $stage $err $pl0end $f23act $ablact]
}
puts [format "ABL300_LEG_PASS build=0x%08x mode=%d cnt=%d f23=%d f23_act=%d abl=%d abl_act=%d bytes=%d" $bld $cfg_mode $cfg_cnt $cfg_f23 $f23act $cfg_abl $ablact $len]
exit
