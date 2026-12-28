# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 SVVP Contributors
set stage [lindex $argv 0]
if {$stage eq ""} { set stage bitstream }
if {$stage ni {synth route bitstream}} { error "Unsupported Vivado build stage: $stage" }
set script_dir [file dirname [file normalize [info script]]]
set repo_root [file normalize "$script_dir/../.."]
set foundry_root [file normalize "$repo_root/build/vivado/rfsoc4x2"]
set artifacts_dir [file normalize "$foundry_root/artifacts"]
file mkdir $artifacts_dir
set bd_name svvp_rfsoc4x2
foreach extension {bit hwh xsa} { file delete -force "$artifacts_dir/${bd_name}.$extension" }
set vivado_jobs 16
if {[info exists ::env(VIVADO_JOBS)] && $::env(VIVADO_JOBS) ne ""} { set vivado_jobs $::env(VIVADO_JOBS) }
set_param general.maxThreads $vivado_jobs
source "$script_dir/package_ip.tcl"
source "$script_dir/create_project.tcl"
source "$script_dir/create_bd.tcl"
set bd_file [get_files -quiet "*${bd_name}.bd"]
if {$bd_file eq ""} { error "Block design file for ${bd_name} was not created." }
generate_target all $bd_file
set wrapper_file [make_wrapper -files $bd_file -top]
add_files -norecurse $wrapper_file
set wrapper_top "${bd_name}_wrapper"
set_property top $wrapper_top [current_fileset]
update_compile_order -fileset sources_1
set_property strategy Performance_ExplorePostRoutePhysOpt [get_runs impl_1]
set_property STEPS.PHYS_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]
puts "IMPL_STRATEGY=[get_property strategy [get_runs impl_1]]"
launch_runs synth_1 -jobs $vivado_jobs
wait_on_run synth_1
set synth_status [get_property STATUS [get_runs synth_1]]
if {[string first "synth_design Complete" $synth_status] == -1} { error "synth_1 failed: $synth_status" }
proc report_stage {stage} {
  global artifacts_dir
  set dir "$artifacts_dir/$stage"
  file mkdir $dir
  write_checkpoint -force "$dir/design.dcp"
  report_utilization -hierarchical -file "$dir/utilization.rpt"
  report_timing_summary -report_unconstrained -check_timing_verbose -file "$dir/timing_summary.rpt"
  report_cdc -details -file "$dir/cdc.rpt"
  report_drc -file "$dir/drc.rpt"
  report_clocks -file "$dir/clocks.rpt"
  report_clock_interaction -file "$dir/clock_interaction.rpt"
  set boxes [get_cells -hier -quiet -filter {IS_BLACKBOX == 1}]
  set f [open "$dir/blackboxes.txt" w]
  puts $f $boxes
  close $f
  if {[llength $boxes]} { error "Unresolved black boxes after $stage" }
}
open_run synth_1
report_stage synth
if {$stage eq "synth"} { return }
close_design

launch_runs impl_1 -jobs $vivado_jobs
wait_on_run impl_1
set impl_status [get_property STATUS [get_runs impl_1]]
puts "IMPL_STATUS=$impl_status"
if {[string first "Complete" $impl_status] == -1} { error "impl_1 failed: $impl_status" }
open_run impl_1
source "$script_dir/memory_timing.tcl"

proc get_wns {} {
  set p [get_timing_paths -delay_type max -max_paths 1]
  if {[llength $p] == 0} { return -999.0 }
  return [get_property SLACK [lindex $p 0]]
}
proc get_whs {} {
  set p [get_timing_paths -delay_type min -max_paths 1]
  if {[llength $p] == 0} { return -999.0 }
  return [get_property SLACK [lindex $p 0]]
}
puts "POST_IMPL_TIMING WNS=[get_wns] WHS=[get_whs]"
if {[get_wns] < 0.0 && [get_wns] > -0.35} {
  phys_opt_design -directive AggressiveExplore
  puts "POST_EXTRA_PHYSOPT WNS=[get_wns] WHS=[get_whs]"
}

report_stage route
report_timing -delay_type max -max_paths 20 -file "$artifacts_dir/route/top20_setup.rpt"
siderix_memory_paths "$artifacts_dir/route/memory_routing.tsv"

set wns [get_wns]
set whs [get_whs]
puts "POST_ROUTE_TIMING WNS=$wns WHS=$whs"
if {$stage eq "route"} { return }
if {![string is double -strict $wns] || $wns < 0.0 || ![string is double -strict $whs] || $whs < 0.0} {
  error "TIMING_NOT_CLOSED WNS=$wns WHS=$whs"
}
write_bitstream -force "$artifacts_dir/${bd_name}.bit"
set hwh_file "$project_dir/${project_name}.gen/sources_1/bd/${bd_name}/hw_handoff/${bd_name}.hwh"
if {![file isfile $hwh_file] || [file size $hwh_file] == 0} { error "Hardware handoff file missing." }
file copy -force $hwh_file "$artifacts_dir/${bd_name}.hwh"
puts "SVVP Vivado build complete"
puts "  Bitstream: $artifacts_dir/${bd_name}.bit"
puts "  HWH:       $artifacts_dir/${bd_name}.hwh"
