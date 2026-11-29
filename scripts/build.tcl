# ==============================================================================
# scripts/build.tcl - Create XCKU5PMini-GRAPE-v4.0 project and build bitstream
#
# Usage:
#   vivado -mode batch -source scripts/build.tcl
#   vivado -mode batch -source scripts/build.tcl -tclargs V4_FAST
# ==============================================================================

set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize [file join $script_dir ..]]
set prj_dir    [file join $root_dir project grape]
set rpt_dir    [file join $root_dir reports]
file mkdir $rpt_dir

source [file join $script_dir create_project.tcl]

puts "BUILD: starting synthesis at [clock format [clock seconds]]"
launch_runs synth_1 -jobs 1
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
    error "BUILD: synthesis failed - see project/grape/grape.runs/synth_1/runme.log"
}
puts "BUILD: synthesis done at [clock format [clock seconds]]"

launch_runs impl_1 -to_step write_bitstream -jobs 1
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    error "BUILD: implementation failed - see project/grape/grape.runs/impl_1/runme.log"
}
puts "BUILD: implementation done at [clock format [clock seconds]]"

open_run impl_1
report_utilization     -file [file join $rpt_dir utilization.rpt]
report_timing_summary  -file [file join $rpt_dir timing_summary.rpt]
report_route_status    -file [file join $rpt_dir route_status.rpt]
report_design_analysis -congestion -logic_level_distribution -file [file join $rpt_dir design_analysis.rpt]

set bitfile [file join $prj_dir grape.runs impl_1 grape_pcie_top.bit]
if {![file exists $bitfile]} {
    error "BUILD: bitstream file not found: $bitfile"
}

set bdir [file join $root_dir bitstreams]
file mkdir $bdir
file copy -force $bitfile [file join $bdir grape_pcie_top.bit]
set binfile [file join $prj_dir grape.runs impl_1 grape_pcie_top.bin]
if {[file exists $binfile]} {
    file copy -force $binfile [file join $bdir grape_pcie_top.bin]
}

puts "BUILD: SUCCESS (XCKU5PMini-GRAPE-v4.0, profile=$grape_profile)"
puts "BUILD: WNS = [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]"
exit
