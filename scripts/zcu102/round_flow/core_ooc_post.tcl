set expected_period 3.333333333
set output [file dirname [info script]]
set c [get_clocks -quiet zcu102_core_ooc_clk]
if {[llength $c] == 0} {
    set c [get_clocks -quiet -of_objects [get_ports clk]]
}
if {[llength $c] == 0} {
    create_clock -name zcu102_core_ooc_clk -period 3.333333333 [get_ports clk]
    set_input_jitter [get_clocks zcu102_core_ooc_clk] 0.200
    set c [get_clocks -quiet zcu102_core_ooc_clk]
}
if {[llength $c] != 1 || abs([get_property PERIOD $c] - $expected_period) > 0.002} {
    error "Core OOC target clock missing or incorrect: clocks=[get_clocks] period=[get_property PERIOD $c]"
}
set_input_jitter $c 0.200
report_clocks -file [file join $output core_ooc_clocks.rpt]
check_timing -verbose -file [file join $output core_ooc_check_timing.rpt]
report_timing_summary -report_unconstrained -file [file join $output core_ooc_timing.rpt]
set report [open [file join $output core_ooc_clock.txt] w]
puts $report "clock=[get_property NAME $c]\nperiod_ns=[get_property PERIOD $c]\njitter_ns=[get_property INPUT_JITTER $c]\nclock_count=[llength [get_clocks]]"
close $report
puts "ZCU102_CORE_OOC_TARGET_APPLIED clock=[get_property NAME $c] period_ns=[get_property PERIOD $c]"
