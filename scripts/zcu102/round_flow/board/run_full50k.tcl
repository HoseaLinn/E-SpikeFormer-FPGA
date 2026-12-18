if {$argc != 2} {
    error "Usage: xsct run_full50k_r1.tcl <expected_build_id> <outdir>"
}
set expected_build [expr {[lindex $argv 0]}]
set outdir [file normalize [lindex $argv 1]]
file mkdir $outdir

set repo_root [file normalize [file join [file dirname [info script]] ../../../..]]
set psu_tcl  "$repo_root/sw/prebuilt/psu_init.tcl"
set sd_elf   "$repo_root/sw/prebuilt/spikformer_sd.elf"

proc rd {addr} {
    set raw [mrd -force $addr]
    set hex [lindex [split [string trim $raw]] end]
    if {![string match "0x*" $hex]} { set hex "0x$hex" }
    return [expr {$hex}]
}

connect
configparams force-mem-accesses 1

targets -set -nocase -filter {name =~ "PSU*"}
set ver [rd 0xA0000008]
set bld [rd 0xA000000C]
set pl0 [rd 0xFF5E00C0]
if {$ver != 0x56355032 || $bld != $expected_build || $pl0 != 0x01010F00} {
    disconnect
    error [format "LIVE_BUILD_MISMATCH_BEFORE_50K ver=0x%08x build=0x%08x pl0=0x%08x" $ver $bld $pl0]
}
puts [format "FULL50K_PRECHECK_OK BUILD=0x%08x PL0_REF_CTRL=0x%08x" $bld $pl0]

targets -set -nocase -filter {name =~ "*A53*0*"}
catch {stop}
catch {rst -processor -clear-registers}
after 300
catch {stop}

targets -set -nocase -filter {name =~ "PSU*"}
source $psu_tcl
psu_ps_pl_isolation_removal
psu_ps_pl_reset_config
after 200
if {[rd 0xFF5E00C0] != 0x01010F00} {
    mwr -force 0xFF5E00C0 0x01010F00
    after 200
    psu_ps_pl_reset_config
    after 200
}

targets -set -nocase -filter {name =~ "*A53*0*"}
dow $sd_elf
mwr -force 0x0EFF0000 0
mwr -force 0x0F000008 0
set t0_ms [clock milliseconds]
con

catch {targets -set -nocase -filter {name =~ "PSU*"}}
set step 15
set limit 1200
set elapsed 0
while {$elapsed < $limit} {
    after [expr {$step * 1000}]
    incr elapsed $step
    if {[catch {
        set st   [rd 0x0F000008]
        set imgs [rd 0x0F000004]
        set hits [rd 0x0F00009C]
        set lcyc [rd 0x0F0000A0]
        set flt  [rd 0x0F00000C]
    }]} {
        continue
    }
    puts [format "t=%3ds stage=%u imgs=%u hits=%u last_cyc=%u fault=0x%08x" $elapsed $st $imgs $hits $lcyc $flt]
    flush stdout
    if {$st == 9 || $st == 0xEE || $flt != 0} { break }
}
set wall_ms [expr {[clock milliseconds] - $t0_ms}]

targets -set -nocase -filter {name =~ "*A53*0*"}
catch {stop}
set st     [rd 0x0F000008]
set n_imgs [rd 0x0F000004]
set n_hits [rd 0x0F00009C]
set n_chks [rd 0x0F000090]
set flt    [rd 0x0F00000C]
set bld2   [rd 0xA000000C]
set pl02   [rd 0xFF5E00C0]

puts [format "FULL50K_DONE stage=%u imgs=%u hits=%u chunks=%u fault=0x%08x build=0x%08x pl0=0x%08x wall_ms=%d" \
    $st $n_imgs $n_hits $n_chks $flt $bld2 $pl02 $wall_ms]

if {$st != 9 || $flt != 0 || $n_imgs != 50000 || $n_chks != 5000 || $bld2 != $expected_build} {
    disconnect
    error "FULL50K_VERIFICATION_FAILED"
}

mrd -force -bin -file "$outdir/full50k_results.bin" 0x0F010000 [expr {$n_imgs * 3}]
mrd -force -bin -file "$outdir/full50k_cycles.bin"  0x0F100000 $n_chks
puts "DUMPED_50K_ARTIFACTS $outdir/full50k_results.bin $outdir/full50k_cycles.bin"

disconnect
exit 0
