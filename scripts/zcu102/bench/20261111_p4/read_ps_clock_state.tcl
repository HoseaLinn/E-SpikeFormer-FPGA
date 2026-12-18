# Read-only characterization; does not halt, reset or change any clock.
proc rd {addr} {
    set value [lindex [split [string trim [mrd -force $addr]]] end]
    return [expr "0x$value"]
}
connect -url tcp:127.0.0.1:3121
configparams force-mem-accesses 1
targets -set -nocase -filter {name =~ "PSU*"}
foreach {name address} {
    BUILD_ID 0xA000000C ACPU_CTRL 0xFD1A0060 APLL_CTRL 0xFD1A0020
    APLL_FRAC_CFG 0xFD1A0028 DDR_CTRL 0xFD1A0080
    TOPSW_MAIN_CTRL 0xFD1A00C0 PL0_REF_CTRL 0xFF5E00C0
    CRF_WPROT 0xFD1A0000
} {
    puts [format "CLOCK_READ %s addr=0x%08x value=0x%08x" $name $address [rd $address]]
}
disconnect
exit
