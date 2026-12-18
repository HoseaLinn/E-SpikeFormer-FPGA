# Future XSCT entry; uses resident DDR only after the firmware hashes ALL nine
# regions. No fpga programming, dow -data, DDR init or clock register writes.
if {$argc!=3} {error "Usage: expected_build_id quick_screen.elf new_report.bin"}
set expected_build [expr {[lindex $argv 0]}]
set elf [file normalize [lindex $argv 1]]
set report [file normalize [lindex $argv 2]]
if {[file exists $report] || ![file isfile $elf]} {error "Report exists or ELF missing"}
proc stamp {phase} {puts "SCREEN_HOST_TIME phase=$phase unix_ms=[clock milliseconds]"}
proc rd {addr} {
 set value [lindex [split [string trim [mrd -force $addr]]] end]
 if {![string match 0x* $value]} {set value "0x$value"}
 return [expr {$value}]
}
stamp connect_begin
connect -url tcp:127.0.0.1:3121
configparams force-mem-accesses 1
targets -set -nocase -filter {name =~ "PSU*"}
if {[rd 0xA0000008]!=0x56355032 || [rd 0xA000000C]!=$expected_build} {error "LIVE_BUILD_ID_MISMATCH"}
if {[rd 0xFF5E00C0]!=0x01010F00} {error "Expected unchanged canonical PL clock"}
puts [format "REUSE_BIT_EXPECTED_BUILD=0x%08x CACHE_IDENTITY=FIRMWARE_FULL_SHA256_REQUIRED" $expected_build]
set idle_status [rd 0xA0000004]
set idle_fault [rd 0xA000003C]
puts [format "SCREEN_READONLY_IDLE status=%08x fault=%08x" $idle_status $idle_fault]
if {($idle_status & 0x00100000)==0 || ($idle_status & 0x0000002a)!=0 || $idle_fault!=0} {
 disconnect
 error "Existing board workload not idle; CPU has not been stopped or reset"
}
stamp connect_verified
targets -set -nocase -filter {name =~ "*A53*0*"}
catch {stop}
rst -processor -clear-registers
after 200
catch {stop}
stamp elf_download_begin
dow $elf
stamp elf_download_end
targets -set -nocase -filter {name =~ "PSU*"}
foreach a {0x0F200000 0x0F200004 0x0F200008 0x0F20000C} {mwr -force $a 0}
targets -set -nocase -filter {name =~ "*A53*0*"}
stamp firmware_begin
con
targets -set -nocase -filter {name =~ "PSU*"}
for {set t 0} {$t<120} {incr t} {
 after 1000
 if {$t%5==0} {puts "SCREEN_POLL t=$t stage=[rd 0x0F200004] bytes=[rd 0x0F200008]"}
 if {[rd 0x0F200000]==0x474F5057} {break}
}
stamp firmware_observed_done
set len [rd 0x0F200008]
if {$len>0 && $len<122880} {
 mrd -force -bin -file $report 0x0F200010 [expr {($len+3)/4}]
 puts "SCREEN_SAVED_REPORT bytes=$len path=$report"
} else {error "Invalid report length $len"}
stamp report_readback_end
set status [rd 0x0F200004];set err [rd 0x0F20000C];set magic [rd 0x0F200000]
set pl0 [rd 0xFF5E00C0];set final_build [rd 0xA000000C]
disconnect
if {$status!=99 || $err!=0 || $magic!=0x474F5057 || $pl0!=0x01010F00 || $final_build!=$expected_build} {
 error "QUICK_SCREEN_FAILED stage=$status err=$err magic=$magic pl0=$pl0 build=$final_build"
}
puts "QUICK_SCREEN_TRANSPORT_PASS_REQUIRES_STRICT_PARSER"
exit
