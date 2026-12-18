create_clock -name zcu102_core_ooc_clk -period 3.333333333 [get_ports clk]
set_input_jitter [get_clocks zcu102_core_ooc_clk] 0.200
