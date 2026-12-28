# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 SVVP Contributors
set script_dir [file dirname [file normalize [info script]]]
set repo_root [file normalize "$script_dir/../.."]
set foundry_root [file normalize "$repo_root/build/vivado/rfsoc4x2"]
file mkdir $foundry_root
set ip_root [file normalize "$foundry_root/ip_repo/svvp_mesh_rfsoc"]
if {[file exists $ip_root]} { file delete -force $ip_root }
set ip_proj [file join $foundry_root ip_packager_project svvp_mesh_rfsoc]
if {[file exists $ip_proj]} { file delete -force $ip_proj }
create_project package_svvp_mesh_rfsoc $ip_proj -part xczu48dr-ffvg1517-2-e -force
set_property target_language Verilog [current_project]
set ooc_xdc "$ip_proj/kernel_ooc.xdc"
set fd [open $ooc_xdc w]
puts $fd {create_clock -name clk -period 4.000000736 [get_ports clk]}
close $fd
add_files -fileset constrs_1 -norecurse $ooc_xdc
set_property USED_IN {synthesis implementation out_of_context} [get_files $ooc_xdc]
set kernel_rtl [file normalize "$repo_root/rtl/rfsoc4x2/svvp_rfsoc4x2.v"]
add_files -norecurse $kernel_rtl
set_property file_type SystemVerilog [get_files $kernel_rtl]
set_property top siderix_kernel [current_fileset]
update_compile_order -fileset sources_1
ipx::package_project -root_dir $ip_root -vendor siderix.io -library siderix -taxonomy /Siderix -import_files -force
set core [ipx::current_core]
set_property name svvp_mesh_rfsoc $core
set_property version 1.0 $core
set_property display_name {Siderix svvp_mesh_rfsoc} $core
proc siderix_add_port_map {bus logical physical} {
  set map [ipx::add_port_map $logical $bus]
  set_property physical_name $physical $map
}
proc siderix_add_bus_parameter {bus name value} {
  set param [ipx::add_bus_parameter $name $bus]
  set_property value $value $param
}
set clk_bus [ipx::add_bus_interface clk $core]
set_property abstraction_type_vlnv xilinx.com:signal:clock_rtl:1.0 $clk_bus
set_property bus_type_vlnv xilinx.com:signal:clock:1.0 $clk_bus
set_property interface_mode slave $clk_bus
siderix_add_port_map $clk_bus CLK clk
siderix_add_bus_parameter $clk_bus FREQ_HZ 249999954
siderix_add_bus_parameter $clk_bus ASSOCIATED_BUSIF {rsp:trace:mm2s_cmd:s2mm_cmd:s2mm_data:cmd0:cmd1:cmd2:cmd3:stim:mm2s_data:mm2s_sts:s2mm_sts}
siderix_add_bus_parameter $clk_bus ASSOCIATED_RESET rst_n
set rst_bus [ipx::add_bus_interface rst_n $core]
set_property abstraction_type_vlnv xilinx.com:signal:reset_rtl:1.0 $rst_bus
set_property bus_type_vlnv xilinx.com:signal:reset:1.0 $rst_bus
set_property interface_mode slave $rst_bus
siderix_add_port_map $rst_bus RST rst_n
siderix_add_bus_parameter $rst_bus POLARITY ACTIVE_LOW
set axis_bus [ipx::add_bus_interface rsp $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode master $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 16
siderix_add_port_map $axis_bus TDATA rsp_tdata
siderix_add_port_map $axis_bus TVALID rsp_tvalid
siderix_add_port_map $axis_bus TREADY rsp_tready
siderix_add_port_map $axis_bus TLAST rsp_tlast
set axis_bus [ipx::add_bus_interface trace $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode master $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 4
siderix_add_port_map $axis_bus TDATA trace_tdata
siderix_add_port_map $axis_bus TVALID trace_tvalid
siderix_add_port_map $axis_bus TREADY trace_tready
siderix_add_port_map $axis_bus TLAST trace_tlast
set axis_bus [ipx::add_bus_interface mm2s_cmd $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode master $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 9
siderix_add_port_map $axis_bus TDATA mm2s_cmd_tdata
siderix_add_port_map $axis_bus TVALID mm2s_cmd_tvalid
siderix_add_port_map $axis_bus TREADY mm2s_cmd_tready
set axis_bus [ipx::add_bus_interface s2mm_cmd $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode master $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 9
siderix_add_port_map $axis_bus TDATA s2mm_cmd_tdata
siderix_add_port_map $axis_bus TVALID s2mm_cmd_tvalid
siderix_add_port_map $axis_bus TREADY s2mm_cmd_tready
set axis_bus [ipx::add_bus_interface s2mm_data $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode master $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 4
siderix_add_port_map $axis_bus TDATA s2mm_data_tdata
siderix_add_port_map $axis_bus TVALID s2mm_data_tvalid
siderix_add_port_map $axis_bus TREADY s2mm_data_tready
siderix_add_port_map $axis_bus TLAST s2mm_data_tlast
set axis_bus [ipx::add_bus_interface cmd0 $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode slave $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 16
siderix_add_port_map $axis_bus TDATA cmd0_tdata
siderix_add_port_map $axis_bus TVALID cmd0_tvalid
siderix_add_port_map $axis_bus TREADY cmd0_tready
set axis_bus [ipx::add_bus_interface cmd1 $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode slave $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 16
siderix_add_port_map $axis_bus TDATA cmd1_tdata
siderix_add_port_map $axis_bus TVALID cmd1_tvalid
siderix_add_port_map $axis_bus TREADY cmd1_tready
set axis_bus [ipx::add_bus_interface cmd2 $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode slave $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 16
siderix_add_port_map $axis_bus TDATA cmd2_tdata
siderix_add_port_map $axis_bus TVALID cmd2_tvalid
siderix_add_port_map $axis_bus TREADY cmd2_tready
set axis_bus [ipx::add_bus_interface cmd3 $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode slave $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 16
siderix_add_port_map $axis_bus TDATA cmd3_tdata
siderix_add_port_map $axis_bus TVALID cmd3_tvalid
siderix_add_port_map $axis_bus TREADY cmd3_tready
set axis_bus [ipx::add_bus_interface stim $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode slave $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 4
siderix_add_port_map $axis_bus TDATA stim_tdata
siderix_add_port_map $axis_bus TVALID stim_tvalid
siderix_add_port_map $axis_bus TREADY stim_tready
set axis_bus [ipx::add_bus_interface mm2s_data $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode slave $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 4
siderix_add_port_map $axis_bus TDATA mm2s_data_tdata
siderix_add_port_map $axis_bus TVALID mm2s_data_tvalid
siderix_add_port_map $axis_bus TREADY mm2s_data_tready
siderix_add_port_map $axis_bus TLAST mm2s_data_tlast
set axis_bus [ipx::add_bus_interface mm2s_sts $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode slave $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 1
siderix_add_port_map $axis_bus TDATA mm2s_sts_tdata
siderix_add_port_map $axis_bus TVALID mm2s_sts_tvalid
siderix_add_port_map $axis_bus TREADY mm2s_sts_tready
set axis_bus [ipx::add_bus_interface s2mm_sts $core]
set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
set_property interface_mode slave $axis_bus
siderix_add_bus_parameter $axis_bus TDATA_NUM_BYTES 1
siderix_add_port_map $axis_bus TDATA s2mm_sts_tdata
siderix_add_port_map $axis_bus TVALID s2mm_sts_tvalid
siderix_add_port_map $axis_bus TREADY s2mm_sts_tready
ipx::update_checksums $core
ipx::check_integrity $core
ipx::save_core $core
close_project
puts "Siderix IP packaged: $ip_root/component.xml"
