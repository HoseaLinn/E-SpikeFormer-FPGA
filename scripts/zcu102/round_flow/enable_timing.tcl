# Six negedge launch FFs have >1/2 cycle of clock insertion latency
# relative to BUFGCE/I. Constrain sampling on the NEXT rising edge.
# No -hold adjustment: CE must also miss the previous capture edge.
# No exception applies to the enable logic before the FF or gated data.
set ce_regs [get_cells -quiet -hier -filter {IS_SEQUENTIAL == 1 && NAME =~ "zcu102_system_i/core/*_clk_en_neg_q_reg*"}]
set ce_bufs [get_cells -quiet -hier -filter {REF_NAME == BUFGCE && NAME =~ "zcu102_system_i/core/*u_bufgce_*"}]
set ce_pins [get_pins -quiet -of_objects $ce_bufs -filter {REF_PIN_NAME == CE}]
if {[llength $ce_pins] != 6 || [llength $ce_regs] != 6} {error "Unexpected gated-clock configuration"}
foreach pin $ce_pins {
    set driver [get_cells -of_objects [get_pins -leaf -of_objects [get_nets -of_objects $pin] -filter {DIRECTION == OUT}]]
    if {[llength $driver] != 1 || [lsearch -exact $ce_regs $driver] < 0} {error "Unverified CE path $pin from $driver"}
    set_multicycle_path 2 -setup -from $driver -to $pin
    puts "DELAYED_CE $driver -> $pin"
}
