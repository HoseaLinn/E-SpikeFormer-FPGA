# Dedicated PS HP1 read-only port for Transformer weights. Sourced by dual_config.tcl on the open BD. Idempotent.
#   core/m_axi_tf (64 bit, read only) -> tf_width (64->128) -> tf_ps_cut (register slice) -> ps/S_AXI_HP1_FPD
# No firmware, FSBL or psu_init change is needed: psu_afi_config already releases AFI_FM0..5 (0xFD1A0100 mask 0x1F80)
# and AFIFM3_RDCTRL.FABRIC_WIDTH resets to 0 = 128 bit. The build stops here if the BD does not end up as described.
if {[llength [get_bd_intf_pins -quiet core/m_axi_tf]] == 0 || ![string match "*m_axi_tf*" [get_property CONFIG.ASSOCIATED_BUSIF [get_bd_pins core/clk]]]} {
    update_compile_order -fileset sources_1
    if {[catch {update_module_reference [get_property CONFIG.Component_Name [get_bd_cells core]]}]} {
        update_module_reference v5_p24_production_bd_wrapper
    }
}
if {![string match "*m_axi_tf*" [get_property CONFIG.ASSOCIATED_BUSIF [get_bd_pins core/clk]]]} {
    catch {set_property CONFIG.ASSOCIATED_BUSIF {s_axi:m_axi:m_axi_tf} [get_bd_pins core/clk]}
}
if {[llength [get_bd_intf_pins -quiet core/m_axi_tf]] != 1} {error "core/m_axi_tf missing: dual-HP RTL module reference was not refreshed"}
if {[llength [get_bd_cells -quiet tf_width]] == 0} {
    set_property -dict [list CONFIG.PSU__USE__S_AXI_GP3 1 CONFIG.PSU__SAXIGP3__DATA_WIDTH 128] [get_bd_cells ps]
    set w [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dwidth_converter:2.1 tf_width]
    set_property -dict [list CONFIG.ADDR_WIDTH 32 CONFIG.PROTOCOL AXI4 CONFIG.READ_WRITE_MODE READ_ONLY \
        CONFIG.SI_DATA_WIDTH 64 CONFIG.MI_DATA_WIDTH 128 CONFIG.SI_ID_WIDTH 6 CONFIG.FIFO_MODE 0 CONFIG.PACKING_LEVEL 1] $w
    set c [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_register_slice:2.1 tf_ps_cut]
    set_property -dict [list CONFIG.PROTOCOL AXI4 CONFIG.READ_WRITE_MODE READ_ONLY CONFIG.REG_AR 1 CONFIG.REG_R 1] $c
    connect_bd_intf_net [get_bd_intf_pins core/m_axi_tf]   [get_bd_intf_pins tf_width/S_AXI]
    connect_bd_intf_net [get_bd_intf_pins tf_width/M_AXI]  [get_bd_intf_pins tf_ps_cut/S_AXI]
    connect_bd_intf_net [get_bd_intf_pins tf_ps_cut/M_AXI] [get_bd_intf_pins ps/S_AXI_HP1_FPD]
    connect_bd_net [get_bd_pins clock_gen/clk_out1] [get_bd_pins tf_width/s_axi_aclk] [get_bd_pins tf_ps_cut/aclk] [get_bd_pins ps/saxihp1_fpd_aclk]
    connect_bd_net [get_bd_pins reset_gen/peripheral_aresetn] [get_bd_pins tf_width/s_axi_aresetn] [get_bd_pins tf_ps_cut/aresetn]
    assign_bd_address -offset 0x00000000 -range 1G -target_address_space [get_bd_addr_spaces core/m_axi_tf] [get_bd_addr_segs ps/SAXIGP3/HP1_DDR_LOW]
}
if {[get_property CONFIG.PSU__USE__S_AXI_GP3 [get_bd_cells ps]] != 1 || [get_property CONFIG.PSU__SAXIGP3__DATA_WIDTH [get_bd_cells ps]] != 128} {error "HP1 not enabled at 128 bit"}
foreach s [get_bd_addr_segs -of_objects [get_bd_addr_spaces core/m_axi_tf]] {puts "HP1_SEG $s offset=[get_property OFFSET $s] range=[get_property RANGE $s]"}
puts "HP1_TF_PORT_READY"
