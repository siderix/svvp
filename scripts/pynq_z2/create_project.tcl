# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 SVVP Contributors
set script_dir [file dirname [file normalize [info script]]]
set repo_root [file normalize "$script_dir/../.."]
set foundry_root [file normalize "$repo_root/build/vivado/pynq_z2"]
set project_name svvp_pynq_z2
if {[info exists ::env(VIVADO_BOARD_REPO)] && $::env(VIVADO_BOARD_REPO) ne ""} {
  set_param board.repoPaths [concat [get_param board.repoPaths] [list $::env(VIVADO_BOARD_REPO)]]
} elseif {[file isdirectory "$foundry_root/board_repo"]} {
  set_param board.repoPaths [list $foundry_root/board_repo]
}
set project_dir [file normalize "$foundry_root/vivado_project/$project_name"]
if {[file exists $project_dir]} { file delete -force $project_dir }
create_project $project_name $project_dir -part xc7z020clg400-1 -force
set_property BOARD_PART tul.com.tw:pynq-z2:part0:1.0 [current_project]
set_property target_language Verilog [current_project]
set_property XPM_LIBRARIES {XPM_CDC XPM_FIFO XPM_MEMORY} [current_project]
set_property ip_repo_paths [list $foundry_root/ip_repo] [current_project]
update_ip_catalog
foreach xdc_file [glob -nocomplain "$foundry_root/constraints/*.xdc" "$foundry_root/constraints/*.tcl"] {
  add_files -fileset constrs_1 -norecurse $xdc_file
}
set loose_rtl [glob -nocomplain "$foundry_root/rtl/*.v" "$foundry_root/rtl/*.sv"]
if {[llength $loose_rtl] != 0} {
  add_files -norecurse $loose_rtl
}
update_compile_order -fileset sources_1
