# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 SVVP Contributors
set script_dir [file dirname [file normalize [info script]]]
set foundry_root [file normalize "$script_dir/.."]
set design_name svvp_rfsoc4x2
proc siderix_bd_object {command name} {
  set objects [$command -quiet $name]
  if {[llength $objects] != 1} {error "expected one $command endpoint: $name"}
  return $objects
}
create_bd_design $design_name
current_bd_design $design_name
set_msg_config -id {BD 41-1356} -new_severity ERROR
if {[package vcompare [version -short] {2022.1}] < 0} {
  error "board requires Vivado 2022.1 or newer; running [version -short]"
}
set required_ips [list {siderix.io:siderix:svvp_mesh_rfsoc:1.0} {xilinx.com:ip:axi_datamover:5.1} {xilinx.com:ip:axi_dma:7.1} {xilinx.com:ip:axi_fifo_mm_s:4.3} {xilinx.com:ip:axi_gpio:2.0} {xilinx.com:ip:axi_timer:2.0} {xilinx.com:ip:axis_dwidth_converter:1.1} {xilinx.com:ip:proc_sys_reset:5.0} {xilinx.com:ip:smartconnect:1.0} {xilinx.com:ip:xlconstant:1.1} {xilinx.com:ip:zynq_ultra_ps_e:3.5}]
set missing_ips [list]
foreach ip_vlnv $required_ips {
  if {[get_ipdefs -all $ip_vlnv] eq ""} { lappend missing_ips $ip_vlnv }
}
if {[llength $missing_ips] != 0} { error "Missing IP definitions: $missing_ips" }
set cmd_dma_0 [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 cmd_dma_0]
set cmd_dma_1 [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 cmd_dma_1]
set cmd_dma_2 [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 cmd_dma_2]
set cmd_dma_3 [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 cmd_dma_3]
set cmd_widen_0 [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_dwidth_converter:1.1 cmd_widen_0]
set cmd_widen_1 [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_dwidth_converter:1.1 cmd_widen_1]
set cmd_widen_2 [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_dwidth_converter:1.1 cmd_widen_2]
set cmd_widen_3 [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_dwidth_converter:1.1 cmd_widen_3]
set ctrl [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 ctrl]
set ddr_dm [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_datamover:5.1 ddr_dm]
set dma [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 dma]
set hp0 [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 hp0]
set hp1 [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 hp1]
set hp2 [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 hp2]
set hp3 [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 hp3]
set one [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 one]
set ps [create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e:3.5 ps]
set rsp_fifo [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_fifo_mm_s:4.3 rsp_fifo]
set rsp_narrow [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_dwidth_converter:1.1 rsp_narrow]
set rst [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst]
set run_clock [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_timer:2.0 run_clock]
set run_gate [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 run_gate]
set svvp [create_bd_cell -type ip -vlnv siderix.io:siderix:svvp_mesh_rfsoc:1.0 svvp]
apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e -config {apply_board_preset 1} [get_bd_cells ps]
set_property -dict [list \
  CONFIG.c_include_mm2s {1} \
  CONFIG.c_include_s2mm {0} \
  CONFIG.c_include_sg {0} \
  CONFIG.c_m_axi_mm2s_data_width {64} \
  CONFIG.c_m_axis_mm2s_tdata_width {64} \
  CONFIG.c_mm2s_burst_size {32} \
  CONFIG.c_sg_length_width {26} \
] $cmd_dma_0
set_property -dict [list \
  CONFIG.c_include_mm2s {1} \
  CONFIG.c_include_s2mm {0} \
  CONFIG.c_include_sg {0} \
  CONFIG.c_m_axi_mm2s_data_width {64} \
  CONFIG.c_m_axis_mm2s_tdata_width {64} \
  CONFIG.c_mm2s_burst_size {32} \
  CONFIG.c_sg_length_width {26} \
] $cmd_dma_1
set_property -dict [list \
  CONFIG.c_include_mm2s {1} \
  CONFIG.c_include_s2mm {0} \
  CONFIG.c_include_sg {0} \
  CONFIG.c_m_axi_mm2s_data_width {64} \
  CONFIG.c_m_axis_mm2s_tdata_width {64} \
  CONFIG.c_mm2s_burst_size {32} \
  CONFIG.c_sg_length_width {26} \
] $cmd_dma_2
set_property -dict [list \
  CONFIG.c_include_mm2s {1} \
  CONFIG.c_include_s2mm {0} \
  CONFIG.c_include_sg {0} \
  CONFIG.c_m_axi_mm2s_data_width {64} \
  CONFIG.c_m_axis_mm2s_tdata_width {64} \
  CONFIG.c_mm2s_burst_size {32} \
  CONFIG.c_sg_length_width {26} \
] $cmd_dma_3
set_property -dict [list \
  CONFIG.M_TDATA_NUM_BYTES {16} \
] $cmd_widen_0
set_property -dict [list \
  CONFIG.M_TDATA_NUM_BYTES {16} \
] $cmd_widen_1
set_property -dict [list \
  CONFIG.M_TDATA_NUM_BYTES {16} \
] $cmd_widen_2
set_property -dict [list \
  CONFIG.M_TDATA_NUM_BYTES {16} \
] $cmd_widen_3
set_property -dict [list \
  CONFIG.NUM_MI {8} \
  CONFIG.NUM_SI {1} \
] $ctrl
set_property -dict [list \
  CONFIG.c_enable_mm2s_adv_sig {0} \
  CONFIG.c_enable_s2mm_adv_sig {0} \
  CONFIG.c_include_mm2s {Basic} \
  CONFIG.c_include_mm2s_dre {false} \
  CONFIG.c_include_mm2s_stsfifo {true} \
  CONFIG.c_include_s2mm {Full} \
  CONFIG.c_include_s2mm_dre {false} \
  CONFIG.c_include_s2mm_stsfifo {true} \
  CONFIG.c_m_axi_mm2s_data_width {32} \
  CONFIG.c_m_axi_s2mm_data_width {32} \
  CONFIG.c_m_axis_mm2s_tdata_width {32} \
  CONFIG.c_mm2s_btt_used {23} \
  CONFIG.c_mm2s_burst_size {16} \
  CONFIG.c_mm2s_include_sf {false} \
  CONFIG.c_s2mm_btt_used {23} \
  CONFIG.c_s2mm_burst_size {16} \
  CONFIG.c_s2mm_include_sf {true} \
  CONFIG.c_s_axis_s2mm_tdata_width {32} \
] $ddr_dm
set_property -dict [list \
  CONFIG.c_include_mm2s {1} \
  CONFIG.c_include_s2mm {1} \
  CONFIG.c_include_s2mm_sf {1} \
  CONFIG.c_include_sg {0} \
  CONFIG.c_m_axi_mm2s_data_width {32} \
  CONFIG.c_m_axi_s2mm_data_width {32} \
  CONFIG.c_m_axis_mm2s_tdata_width {32} \
  CONFIG.c_mm2s_burst_size {16} \
  CONFIG.c_s2mm_burst_size {16} \
  CONFIG.c_s_axis_s2mm_tdata_width {32} \
  CONFIG.c_sg_length_width {26} \
] $dma
set_property -dict [list \
  CONFIG.NUM_MI {1} \
  CONFIG.NUM_SI {3} \
] $hp0
set_property -dict [list \
  CONFIG.NUM_MI {1} \
  CONFIG.NUM_SI {1} \
] $hp1
set_property -dict [list \
  CONFIG.NUM_MI {1} \
  CONFIG.NUM_SI {1} \
] $hp2
set_property -dict [list \
  CONFIG.NUM_MI {1} \
  CONFIG.NUM_SI {3} \
] $hp3
set_property -dict [list \
  CONFIG.CONST_VAL {1} \
  CONFIG.CONST_WIDTH {1} \
] $one
set_property -dict [list \
  CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ {249.999954} \
  CONFIG.PSU__CRL_APB__PL0_REF_CTRL__SRCSEL {IOPLL} \
  CONFIG.PSU__FPGA_PL0_ENABLE {1} \
  CONFIG.PSU__PL_CLK0_BUF {TRUE} \
  CONFIG.PSU__SAXIGP2__DATA_WIDTH {128} \
  CONFIG.PSU__SAXIGP3__DATA_WIDTH {128} \
  CONFIG.PSU__SAXIGP4__DATA_WIDTH {128} \
  CONFIG.PSU__SAXIGP5__DATA_WIDTH {128} \
  CONFIG.PSU__USE__M_AXI_GP0 {1} \
  CONFIG.PSU__USE__M_AXI_GP1 {0} \
  CONFIG.PSU__USE__M_AXI_GP2 {0} \
  CONFIG.PSU__USE__S_AXI_GP2 {1} \
  CONFIG.PSU__USE__S_AXI_GP3 {1} \
  CONFIG.PSU__USE__S_AXI_GP4 {1} \
  CONFIG.PSU__USE__S_AXI_GP5 {1} \
] $ps
set_property -dict [list \
  CONFIG.C_DATA_INTERFACE_TYPE {0} \
  CONFIG.C_RX_FIFO_DEPTH {512} \
  CONFIG.C_RX_FIFO_PE_THRESHOLD {5} \
  CONFIG.C_RX_FIFO_PF_THRESHOLD {507} \
  CONFIG.C_USE_RX_DATA {1} \
  CONFIG.C_USE_TX_CTRL {0} \
  CONFIG.C_USE_TX_DATA {0} \
] $rsp_fifo
set_property -dict [list \
  CONFIG.M_TDATA_NUM_BYTES {4} \
] $rsp_narrow
set_property -dict [list \
  CONFIG.C_ALL_OUTPUTS {1} \
  CONFIG.C_DOUT_DEFAULT {0x00000000} \
  CONFIG.C_GPIO_WIDTH {1} \
] $run_gate
connect_bd_intf_net -intf_net cmd_widen_0_M_AXIS_to_svvp_cmd0 [siderix_bd_object get_bd_intf_pins cmd_widen_0/M_AXIS] [siderix_bd_object get_bd_intf_pins svvp/cmd0]
connect_bd_intf_net -intf_net cmd_widen_1_M_AXIS_to_svvp_cmd1 [siderix_bd_object get_bd_intf_pins cmd_widen_1/M_AXIS] [siderix_bd_object get_bd_intf_pins svvp/cmd1]
connect_bd_intf_net -intf_net cmd_widen_2_M_AXIS_to_svvp_cmd2 [siderix_bd_object get_bd_intf_pins cmd_widen_2/M_AXIS] [siderix_bd_object get_bd_intf_pins svvp/cmd2]
connect_bd_intf_net -intf_net cmd_widen_3_M_AXIS_to_svvp_cmd3 [siderix_bd_object get_bd_intf_pins cmd_widen_3/M_AXIS] [siderix_bd_object get_bd_intf_pins svvp/cmd3]
connect_bd_intf_net -intf_net svvp_rsp_to_rsp_narrow_S_AXIS [siderix_bd_object get_bd_intf_pins svvp/rsp] [siderix_bd_object get_bd_intf_pins rsp_narrow/S_AXIS]
connect_bd_intf_net -intf_net rsp_narrow_M_AXIS_to_rsp_fifo_AXI_STR_RXD [siderix_bd_object get_bd_intf_pins rsp_narrow/M_AXIS] [siderix_bd_object get_bd_intf_pins rsp_fifo/AXI_STR_RXD]
connect_bd_intf_net -intf_net dma_M_AXIS_MM2S_to_svvp_stim [siderix_bd_object get_bd_intf_pins dma/M_AXIS_MM2S] [siderix_bd_object get_bd_intf_pins svvp/stim]
connect_bd_intf_net -intf_net svvp_trace_to_dma_S_AXIS_S2MM [siderix_bd_object get_bd_intf_pins svvp/trace] [siderix_bd_object get_bd_intf_pins dma/S_AXIS_S2MM]
connect_bd_intf_net -intf_net svvp_mm2s_cmd_to_ddr_dm_S_AXIS_MM2S_CMD [siderix_bd_object get_bd_intf_pins svvp/mm2s_cmd] [siderix_bd_object get_bd_intf_pins ddr_dm/S_AXIS_MM2S_CMD]
connect_bd_intf_net -intf_net ddr_dm_M_AXIS_MM2S_to_svvp_mm2s_data [siderix_bd_object get_bd_intf_pins ddr_dm/M_AXIS_MM2S] [siderix_bd_object get_bd_intf_pins svvp/mm2s_data]
connect_bd_intf_net -intf_net ddr_dm_M_AXIS_MM2S_STS_to_svvp_mm2s_sts [siderix_bd_object get_bd_intf_pins ddr_dm/M_AXIS_MM2S_STS] [siderix_bd_object get_bd_intf_pins svvp/mm2s_sts]
connect_bd_intf_net -intf_net svvp_s2mm_cmd_to_ddr_dm_S_AXIS_S2MM_CMD [siderix_bd_object get_bd_intf_pins svvp/s2mm_cmd] [siderix_bd_object get_bd_intf_pins ddr_dm/S_AXIS_S2MM_CMD]
connect_bd_intf_net -intf_net svvp_s2mm_data_to_ddr_dm_S_AXIS_S2MM [siderix_bd_object get_bd_intf_pins svvp/s2mm_data] [siderix_bd_object get_bd_intf_pins ddr_dm/S_AXIS_S2MM]
connect_bd_intf_net -intf_net ddr_dm_M_AXIS_S2MM_STS_to_svvp_s2mm_sts [siderix_bd_object get_bd_intf_pins ddr_dm/M_AXIS_S2MM_STS] [siderix_bd_object get_bd_intf_pins svvp/s2mm_sts]
connect_bd_intf_net -intf_net cmd_dma_0_M_AXIS_MM2S_to_cmd_widen_0_S_AXIS [siderix_bd_object get_bd_intf_pins cmd_dma_0/M_AXIS_MM2S] [siderix_bd_object get_bd_intf_pins cmd_widen_0/S_AXIS]
connect_bd_intf_net -intf_net cmd_dma_1_M_AXIS_MM2S_to_cmd_widen_1_S_AXIS [siderix_bd_object get_bd_intf_pins cmd_dma_1/M_AXIS_MM2S] [siderix_bd_object get_bd_intf_pins cmd_widen_1/S_AXIS]
connect_bd_intf_net -intf_net cmd_dma_2_M_AXIS_MM2S_to_cmd_widen_2_S_AXIS [siderix_bd_object get_bd_intf_pins cmd_dma_2/M_AXIS_MM2S] [siderix_bd_object get_bd_intf_pins cmd_widen_2/S_AXIS]
connect_bd_intf_net -intf_net cmd_dma_3_M_AXIS_MM2S_to_cmd_widen_3_S_AXIS [siderix_bd_object get_bd_intf_pins cmd_dma_3/M_AXIS_MM2S] [siderix_bd_object get_bd_intf_pins cmd_widen_3/S_AXIS]
connect_bd_intf_net -intf_net ps_M_AXI_HPM0_FPD_to_ctrl_S00_AXI [siderix_bd_object get_bd_intf_pins ps/M_AXI_HPM0_FPD] [siderix_bd_object get_bd_intf_pins ctrl/S00_AXI]
connect_bd_intf_net -intf_net ctrl_M00_AXI_to_rsp_fifo_S_AXI [siderix_bd_object get_bd_intf_pins ctrl/M00_AXI] [siderix_bd_object get_bd_intf_pins rsp_fifo/S_AXI]
connect_bd_intf_net -intf_net ctrl_M01_AXI_to_dma_S_AXI_LITE [siderix_bd_object get_bd_intf_pins ctrl/M01_AXI] [siderix_bd_object get_bd_intf_pins dma/S_AXI_LITE]
connect_bd_intf_net -intf_net ctrl_M02_AXI_to_cmd_dma_0_S_AXI_LITE [siderix_bd_object get_bd_intf_pins ctrl/M02_AXI] [siderix_bd_object get_bd_intf_pins cmd_dma_0/S_AXI_LITE]
connect_bd_intf_net -intf_net ctrl_M03_AXI_to_cmd_dma_1_S_AXI_LITE [siderix_bd_object get_bd_intf_pins ctrl/M03_AXI] [siderix_bd_object get_bd_intf_pins cmd_dma_1/S_AXI_LITE]
connect_bd_intf_net -intf_net ctrl_M04_AXI_to_cmd_dma_2_S_AXI_LITE [siderix_bd_object get_bd_intf_pins ctrl/M04_AXI] [siderix_bd_object get_bd_intf_pins cmd_dma_2/S_AXI_LITE]
connect_bd_intf_net -intf_net ctrl_M05_AXI_to_cmd_dma_3_S_AXI_LITE [siderix_bd_object get_bd_intf_pins ctrl/M05_AXI] [siderix_bd_object get_bd_intf_pins cmd_dma_3/S_AXI_LITE]
connect_bd_intf_net -intf_net ctrl_M06_AXI_to_run_gate_S_AXI [siderix_bd_object get_bd_intf_pins ctrl/M06_AXI] [siderix_bd_object get_bd_intf_pins run_gate/S_AXI]
connect_bd_intf_net -intf_net ctrl_M07_AXI_to_run_clock_S_AXI [siderix_bd_object get_bd_intf_pins ctrl/M07_AXI] [siderix_bd_object get_bd_intf_pins run_clock/S_AXI]
connect_bd_intf_net -intf_net dma_M_AXI_MM2S_to_hp0_S00_AXI [siderix_bd_object get_bd_intf_pins dma/M_AXI_MM2S] [siderix_bd_object get_bd_intf_pins hp0/S00_AXI]
connect_bd_intf_net -intf_net dma_M_AXI_S2MM_to_hp0_S01_AXI [siderix_bd_object get_bd_intf_pins dma/M_AXI_S2MM] [siderix_bd_object get_bd_intf_pins hp0/S01_AXI]
connect_bd_intf_net -intf_net cmd_dma_0_M_AXI_MM2S_to_hp0_S02_AXI [siderix_bd_object get_bd_intf_pins cmd_dma_0/M_AXI_MM2S] [siderix_bd_object get_bd_intf_pins hp0/S02_AXI]
connect_bd_intf_net -intf_net hp0_M00_AXI_to_ps_S_AXI_HP0_FPD [siderix_bd_object get_bd_intf_pins hp0/M00_AXI] [siderix_bd_object get_bd_intf_pins ps/S_AXI_HP0_FPD]
connect_bd_intf_net -intf_net cmd_dma_1_M_AXI_MM2S_to_hp1_S00_AXI [siderix_bd_object get_bd_intf_pins cmd_dma_1/M_AXI_MM2S] [siderix_bd_object get_bd_intf_pins hp1/S00_AXI]
connect_bd_intf_net -intf_net hp1_M00_AXI_to_ps_S_AXI_HP1_FPD [siderix_bd_object get_bd_intf_pins hp1/M00_AXI] [siderix_bd_object get_bd_intf_pins ps/S_AXI_HP1_FPD]
connect_bd_intf_net -intf_net cmd_dma_2_M_AXI_MM2S_to_hp2_S00_AXI [siderix_bd_object get_bd_intf_pins cmd_dma_2/M_AXI_MM2S] [siderix_bd_object get_bd_intf_pins hp2/S00_AXI]
connect_bd_intf_net -intf_net hp2_M00_AXI_to_ps_S_AXI_HP2_FPD [siderix_bd_object get_bd_intf_pins hp2/M00_AXI] [siderix_bd_object get_bd_intf_pins ps/S_AXI_HP2_FPD]
connect_bd_intf_net -intf_net cmd_dma_3_M_AXI_MM2S_to_hp3_S00_AXI [siderix_bd_object get_bd_intf_pins cmd_dma_3/M_AXI_MM2S] [siderix_bd_object get_bd_intf_pins hp3/S00_AXI]
connect_bd_intf_net -intf_net ddr_dm_M_AXI_MM2S_to_hp3_S01_AXI [siderix_bd_object get_bd_intf_pins ddr_dm/M_AXI_MM2S] [siderix_bd_object get_bd_intf_pins hp3/S01_AXI]
connect_bd_intf_net -intf_net ddr_dm_M_AXI_S2MM_to_hp3_S02_AXI [siderix_bd_object get_bd_intf_pins ddr_dm/M_AXI_S2MM] [siderix_bd_object get_bd_intf_pins hp3/S02_AXI]
connect_bd_intf_net -intf_net hp3_M00_AXI_to_ps_S_AXI_HP3_FPD [siderix_bd_object get_bd_intf_pins hp3/M00_AXI] [siderix_bd_object get_bd_intf_pins ps/S_AXI_HP3_FPD]
connect_bd_net -net fclk [siderix_bd_object get_bd_pins ps/pl_clk0] [siderix_bd_object get_bd_pins svvp/clk] [siderix_bd_object get_bd_pins rst/slowest_sync_clk] [siderix_bd_object get_bd_pins ps/maxihpm0_fpd_aclk] [siderix_bd_object get_bd_pins ps/saxihp0_fpd_aclk] [siderix_bd_object get_bd_pins ps/saxihp1_fpd_aclk] [siderix_bd_object get_bd_pins ps/saxihp2_fpd_aclk] [siderix_bd_object get_bd_pins ps/saxihp3_fpd_aclk] [siderix_bd_object get_bd_pins ctrl/aclk] [siderix_bd_object get_bd_pins hp0/aclk] [siderix_bd_object get_bd_pins hp1/aclk] [siderix_bd_object get_bd_pins hp2/aclk] [siderix_bd_object get_bd_pins hp3/aclk] [siderix_bd_object get_bd_pins cmd_dma_0/s_axi_lite_aclk] [siderix_bd_object get_bd_pins cmd_dma_0/m_axi_mm2s_aclk] [siderix_bd_object get_bd_pins cmd_widen_0/aclk] [siderix_bd_object get_bd_pins cmd_dma_1/s_axi_lite_aclk] [siderix_bd_object get_bd_pins cmd_dma_1/m_axi_mm2s_aclk] [siderix_bd_object get_bd_pins cmd_widen_1/aclk] [siderix_bd_object get_bd_pins cmd_dma_2/s_axi_lite_aclk] [siderix_bd_object get_bd_pins cmd_dma_2/m_axi_mm2s_aclk] [siderix_bd_object get_bd_pins cmd_widen_2/aclk] [siderix_bd_object get_bd_pins cmd_dma_3/s_axi_lite_aclk] [siderix_bd_object get_bd_pins cmd_dma_3/m_axi_mm2s_aclk] [siderix_bd_object get_bd_pins cmd_widen_3/aclk] [siderix_bd_object get_bd_pins rsp_fifo/s_axi_aclk] [siderix_bd_object get_bd_pins rsp_narrow/aclk] [siderix_bd_object get_bd_pins run_gate/s_axi_aclk] [siderix_bd_object get_bd_pins run_clock/s_axi_aclk] [siderix_bd_object get_bd_pins dma/s_axi_lite_aclk] [siderix_bd_object get_bd_pins dma/m_axi_mm2s_aclk] [siderix_bd_object get_bd_pins dma/m_axi_s2mm_aclk] [siderix_bd_object get_bd_pins ddr_dm/m_axi_mm2s_aclk] [siderix_bd_object get_bd_pins ddr_dm/m_axis_mm2s_cmdsts_aclk] [siderix_bd_object get_bd_pins ddr_dm/m_axi_s2mm_aclk] [siderix_bd_object get_bd_pins ddr_dm/m_axis_s2mm_cmdsts_awclk]
connect_bd_net -net fresetn [siderix_bd_object get_bd_pins ps/pl_resetn0] [siderix_bd_object get_bd_pins rst/ext_reset_in]
connect_bd_net -net const_one [siderix_bd_object get_bd_pins one/dout] [siderix_bd_object get_bd_pins rst/dcm_locked]
connect_bd_net -net run_start [siderix_bd_object get_bd_pins run_gate/gpio_io_o] [siderix_bd_object get_bd_pins run_clock/capturetrig1]
connect_bd_net -net rsp_done [siderix_bd_object get_bd_pins rsp_fifo/interrupt] [siderix_bd_object get_bd_pins run_clock/capturetrig0]
connect_bd_net -net presetn [siderix_bd_object get_bd_pins rst/peripheral_aresetn] [siderix_bd_object get_bd_pins svvp/rst_n] [siderix_bd_object get_bd_pins ctrl/aresetn] [siderix_bd_object get_bd_pins hp0/aresetn] [siderix_bd_object get_bd_pins hp1/aresetn] [siderix_bd_object get_bd_pins hp2/aresetn] [siderix_bd_object get_bd_pins hp3/aresetn] [siderix_bd_object get_bd_pins cmd_dma_0/axi_resetn] [siderix_bd_object get_bd_pins cmd_widen_0/aresetn] [siderix_bd_object get_bd_pins cmd_dma_1/axi_resetn] [siderix_bd_object get_bd_pins cmd_widen_1/aresetn] [siderix_bd_object get_bd_pins cmd_dma_2/axi_resetn] [siderix_bd_object get_bd_pins cmd_widen_2/aresetn] [siderix_bd_object get_bd_pins cmd_dma_3/axi_resetn] [siderix_bd_object get_bd_pins cmd_widen_3/aresetn] [siderix_bd_object get_bd_pins rsp_fifo/s_axi_aresetn] [siderix_bd_object get_bd_pins rsp_narrow/aresetn] [siderix_bd_object get_bd_pins dma/axi_resetn] [siderix_bd_object get_bd_pins run_gate/s_axi_aresetn] [siderix_bd_object get_bd_pins run_clock/s_axi_aresetn] [siderix_bd_object get_bd_pins ddr_dm/m_axi_mm2s_aresetn] [siderix_bd_object get_bd_pins ddr_dm/m_axis_mm2s_cmdsts_aresetn] [siderix_bd_object get_bd_pins ddr_dm/m_axi_s2mm_aresetn] [siderix_bd_object get_bd_pins ddr_dm/m_axis_s2mm_cmdsts_aresetn]
assign_bd_address -offset 0xA0000000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs rsp_fifo/S_AXI/Mem0] -force
assign_bd_address -offset 0xA0400000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs dma/S_AXI_LITE/Reg] -force
assign_bd_address -offset 0xA0410000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs cmd_dma_0/S_AXI_LITE/Reg] -force
assign_bd_address -offset 0xA0420000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs cmd_dma_1/S_AXI_LITE/Reg] -force
assign_bd_address -offset 0xA0430000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs cmd_dma_2/S_AXI_LITE/Reg] -force
assign_bd_address -offset 0xA0440000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs cmd_dma_3/S_AXI_LITE/Reg] -force
assign_bd_address -offset 0xA0450000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs run_gate/S_AXI/Reg] -force
assign_bd_address -offset 0xA0460000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs run_clock/S_AXI/Reg] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces cmd_dma_0/Data_MM2S] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_LOW] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces cmd_dma_1/Data_MM2S] [get_bd_addr_segs ps/SAXIGP3/HP1_DDR_LOW] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces cmd_dma_2/Data_MM2S] [get_bd_addr_segs ps/SAXIGP4/HP2_DDR_LOW] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces cmd_dma_3/Data_MM2S] [get_bd_addr_segs ps/SAXIGP5/HP3_DDR_LOW] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces dma/Data_MM2S] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_LOW] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_LOW] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces ddr_dm/Data_MM2S] [get_bd_addr_segs ps/SAXIGP5/HP3_DDR_LOW] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces ddr_dm/Data_S2MM] [get_bd_addr_segs ps/SAXIGP5/HP3_DDR_LOW] -force
validate_bd_design
save_bd_design
