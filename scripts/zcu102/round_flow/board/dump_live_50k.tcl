set outdir [file normalize [lindex $argv 0]]
proc rd {addr} {
    set raw [mrd -force $addr]
    set hex [lindex [split [string trim $raw]] end]
    if {![string match "0x*" $hex]} { set hex "0x$hex" }
    return [expr {$hex}]
}
connect
configparams force-mem-accesses 1
targets -set -nocase -filter {name =~ "PSU*"}
set ver  [rd 0xA0000008]
set bld  [rd 0xA000000C]
set pl0  [rd 0xFF5E00C0]
set st   [rd 0x0F000008]
set imgs [rd 0x0F000004]
set hits [rd 0x0F00009C]
set chks [rd 0x0F000090]
set flt  [rd 0x0F00000C]
puts [format "LIVE_CHECK ver=0x%08x bld=0x%08x pl0=0x%08x st=%u imgs=%u hits=%u chks=%u flt=0x%08x" $ver $bld $pl0 $st $imgs $hits $chks $flt]
if {$ver != 0x56355032 || $bld != 0x26111401 || $pl0 != 0x01010F00 || $st != 9 || $imgs != 50000 || $chks != 5000 || $flt != 0} {
    disconnect
    error "LIVE_50K_STATE_INVALID"
}
mrd -force -bin -file "$outdir/full50k_summary.bin" 0x0F000000 48
mrd -force -bin -file "$outdir/full50k_results.bin" 0x0F010000 150000
mrd -force -bin -file "$outdir/full50k_cycles.bin"  0x0F100000 5000
mrd -force -bin -file "$outdir/full50k_summary_post.bin" 0x0F000000 48
puts "LIVE_50K_DUMP_OK"
disconnect
exit 0
