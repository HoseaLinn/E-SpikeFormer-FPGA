# Rerun a diagnostic only after this audit has programmed and fully verified inputs.
if {$argc != 4} {error "Usage: expected_build_id diagnostic.elf report.bin payload80.bin"}
set expected_build [expr {[lindex $argv 0]}]
set elf [lindex $argv 1]
set report [file normalize [lindex $argv 2]]
set sample_payload [file normalize [lindex $argv 3]]
set sample_readback "[file rootname $report]_readback_sample80.bin"
if {[file exists $report] || [file exists $sample_readback]} {error "Evidence exists; use new output names"}
if {[file size $sample_payload] != 16056320} {error "Invalid representative sample size"}
proc rd {addr} {
    set value [lindex [split [string trim [mrd -force $addr]]] end]
    return [expr "0x$value"]
}
connect -url tcp:127.0.0.1:3121
configparams force-mem-accesses 1
targets -set -nocase -filter {name =~ "PSU*"}
if {[rd 0xA0000008] != 0x56355032 || [rd 0xA000000C] != $expected_build} {
    error "LIVE_BUILD_ID_MISMATCH"
}
if {[rd 0xFF5E00C0] != 0x01010F00} {error "Expected canonical PL0_REF_CTRL"}
puts [format "REUSE_VERIFIED_BIT_BUILD=0x%08x PL0_REF_CTRL=0x%08x IOPLL=0x%08x" [rd 0xA000000C] [rd 0xFF5E00C0] [rd 0xFF5E0020]]
targets -set -nocase -filter {name =~ "*A53*0*"}
catch {stop}
rst -processor -clear-registers
after 200
catch {stop}
puts "DOWNLOAD_AND_VERIFY_REPRESENTATIVE80"
dow -data $sample_payload 0x11000000
mrd -force -bin -file $sample_readback 0x11000000 4014080
set fh [open $sample_payload rb]; set wanted [read $fh]; close $fh
set fh [open $sample_readback rb]; set got [read $fh]; close $fh
if {$wanted ne $got} {error "REPRESENTATIVE_PAYLOAD_MISMATCH"}
puts "REPRESENTATIVE_PAYLOAD_EXACT bytes=[string length $got]"
unset wanted got
dow $elf
targets -set -nocase -filter {name =~ "PSU*"}
foreach a {0x0F200000 0x0F200004 0x0F200008 0x0F20000C} {mwr -force $a 0}
targets -set -nocase -filter {name =~ "*A53*0*"}
con
targets -set -nocase -filter {name =~ "PSU*"}
for {set t 0} {$t < 180} {incr t} {
    after 1000
    if {$t % 10 == 0} {puts "DIAG_POLL t=$t stage=[rd 0x0F200004] bytes=[rd 0x0F200008]"}
    if {[rd 0x0F200000] == 0x474F5057} {break}
}
set len [rd 0x0F200008]
if {$len > 0 && $len < 122880} {
    mrd -force -bin -file $report 0x0F200010 [expr {($len+3)/4}]
    puts "SAVED_REPORT bytes=$len path=$report"
}
set status [rd 0x0F200004]
set err [rd 0x0F20000C]
set magic [rd 0x0F200000]
set clock_ctrl [rd 0xFF5E00C0]
disconnect
if {$status != 99 || $err != 0 || $magic != 0x474F5057 || $clock_ctrl != 0x01010F00} {
    error "DIAGNOSTIC_FAILED stage=$status err=$err magic=$magic clock=$clock_ctrl"
}
puts "AUDIT_DIAGNOSTIC_PASS"
exit
