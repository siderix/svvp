# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 SVVP Contributors
set script_dir [file dirname [file normalize [info script]]]
source "$script_dir/package_ip.tcl"
source "$script_dir/create_project.tcl"
source "$script_dir/create_bd.tcl"
puts "BD validation complete"
