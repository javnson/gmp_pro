# FINC_KU5P board shell. Source from a project with gmp_hil_axi and its RTL dependencies.
if {[get_property PART [current_project]] ne "xcku5p-ffvb676-1-i"} {
    error "FINC_KU5P requires xcku5p-ffvb676-1-i"
}
set gmp_board [file dirname [file normalize [info script]]]
set_property target_language Verilog [current_project]

# The inverse lane order starts with channel 3 in quad 225.
# Both the HIL AXI-Lite ports are in the 125 MHz XDMA user clock domain.
create_bd_design ku_bus
set dma [create_bd_cell -type ip -vlnv xilinx.com:ip:xdma:4.1 dma]
set_property -dict [list CONFIG.pl_link_cap_max_link_width X8 CONFIG.pl_link_cap_max_link_speed 5.0_GT/s \
    CONFIG.axi_data_width 256_bit CONFIG.axisten_freq 125 CONFIG.axilite_master_en true CONFIG.axilite_master_size 1 \
    CONFIG.en_gt_selection true CONFIG.select_quad GTY_Quad_225 CONFIG.pcie_blk_locn X0Y0 \
    CONFIG.cfg_mgmt_if false CONFIG.xdma_axi_intf_mm AXI_Memory_Mapped] $dma
set mem [create_bd_cell -type ip -vlnv xilinx.com:ip:ddr4:2.2 dram]
set_property -dict [list CONFIG.C0.DDR4_MemoryPart MT40A512M16LY-075 CONFIG.C0.DDR4_DataWidth 64 \
    CONFIG.C0.DDR4_TimePeriod 833 CONFIG.C0.DDR4_InputClockPeriod 4998 CONFIG.C0.DDR4_AxiSelection true \
    CONFIG.C0.DDR4_AxiDataWidth 512 CONFIG.C0.DDR4_AxiAddressWidth 32 CONFIG.C0.DDR4_AxiIDWidth 4] $mem
set sc [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 fabric]
set_property -dict [list CONFIG.NUM_SI 2 CONFIG.NUM_MI 1 CONFIG.NUM_CLKS 2] $sc
set inv [create_bd_cell -type ip -vlnv xilinx.com:ip:util_vector_logic:2.0 ui_reset]
set_property -dict [list CONFIG.C_OPERATION not CONFIG.C_SIZE 1] $inv
set zero [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 irq_off]
set_property CONFIG.CONST_VAL 0 $zero
connect_bd_net [get_bd_pins irq_off/dout] [get_bd_pins dma/usr_irq_req]
connect_bd_net [get_bd_pins dram/c0_ddr4_ui_clk_sync_rst] [get_bd_pins ui_reset/Op1]
connect_bd_net [get_bd_pins ui_reset/Res] [get_bd_pins dram/c0_ddr4_aresetn]
connect_bd_net [get_bd_pins dma/axi_aclk] [get_bd_pins fabric/aclk]
connect_bd_net [get_bd_pins dma/axi_aresetn] [get_bd_pins fabric/aresetn]
connect_bd_net [get_bd_pins dram/c0_ddr4_ui_clk] [get_bd_pins fabric/aclk1]
connect_bd_intf_net [get_bd_intf_pins dma/M_AXI] [get_bd_intf_pins fabric/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins fabric/M00_AXI] [get_bd_intf_pins dram/C0_DDR4_S_AXI]
foreach {name pin} {pcie dma/pcie_mgt ddr dram/C0_DDR4 osc dram/C0_SYS_CLK ctl dma/M_AXI_LITE} {
    make_bd_intf_pins_external [get_bd_intf_pins $pin]
    set_property name $name [get_bd_intf_ports [file tail $pin]_0]
}
set acc [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:aximm_rtl:1.0 acc]
set_property -dict [list CONFIG.PROTOCOL AXI4LITE CONFIG.READ_WRITE_MODE READ_ONLY CONFIG.DATA_WIDTH 32 \
    CONFIG.ADDR_WIDTH 32 CONFIG.HAS_RRESP 1] $acc
connect_bd_intf_net $acc [get_bd_intf_pins fabric/S01_AXI]
foreach {name pin} {sys_clk dma/sys_clk sys_clk_gt dma/sys_clk_gt sys_rst_n dma/sys_rst_n \
                    ddr_rst dram/sys_rst calibrated dram/c0_init_calib_complete} {
    make_bd_pins_external [get_bd_pins $pin]
    set_property name $name [get_bd_ports [file tail $pin]_0]
}
set aclk [create_bd_port -dir O -type clk axi_clk]
set arst [create_bd_port -dir O -type rst axi_reset_n]
set_property CONFIG.POLARITY ACTIVE_LOW $arst
set_property -dict [list CONFIG.ASSOCIATED_RESET axi_reset_n CONFIG.ASSOCIATED_BUSIF {ctl:acc}] $aclk
connect_bd_net $aclk [get_bd_pins dma/axi_aclk]
connect_bd_net $arst [get_bd_pins dma/axi_aresetn]
set_property CONFIG.FREQ_HZ 100000000 [get_bd_ports sys_clk_gt]
set_property CONFIG.FREQ_HZ 100000000 [get_bd_ports sys_clk]
set_property CONFIG.FREQ_HZ 200080032 [get_bd_intf_ports osc]

# Assign both DDR masters the same low 4 GiB. The control aperture is independent.
assign_bd_address -offset 0x00000000 -range 1M -target_address_space [get_bd_addr_spaces dma/M_AXI_LITE] \
    [get_bd_addr_segs ctl/Reg]
assign_bd_address
validate_bd_design
foreach {parameter expected} {axisten_freq 125 select_quad GTY_Quad_225 pf0_device_id 9028} {
    if {[get_property CONFIG.$parameter $dma] ne $expected} {
        error "XDMA configuration changed at $parameter"
    }
}
save_bd_design
generate_target all [get_files ku_bus.bd]

add_files -norecurse [file join $gmp_board finc_ku5p_hil.sv]
add_files -fileset constrs_1 -norecurse [file join $gmp_board finc_ku5p.xdc]
set_property top finc_ku5p_hil [current_fileset]
set_property STEPS.WRITE_BITSTREAM.ARGS.BIN_FILE true [get_runs impl_1]
update_compile_order -fileset sources_1
