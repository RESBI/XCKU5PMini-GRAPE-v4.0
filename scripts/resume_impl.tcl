# ==============================================================================
# scripts/resume_impl.tcl - Resume implementation after transient MIG PHY error
# ==============================================================================

set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize [file join $script_dir ..]]
set prj_dir    [file join $root_dir project grape]
set rpt_dir    [file join $root_dir reports]

open_project [file join $prj_dir grape.xpr]

if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
    launch_runs synth_1 -jobs 2
    wait_on_run synth_1
    if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
        error "RESUME: synthesis failed"
    }
}

set_property -name {STEPS.OPT_DESIGN.ARGS.MORE OPTIONS} -value {} -objects [get_runs impl_1]
reset_run impl_1
launch_runs impl_1 -to_step write_bitstream -jobs 1
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    error "RESUME: implementation failed"
}

open_run impl_1
file mkdir $rpt_dir
report_utilization     -file [file join $rpt_dir utilization.rpt]
report_timing_summary  -file [file join $rpt_dir timing_summary.rpt]
report_route_status    -file [file join $rpt_dir route_status.rpt]
report_design_analysis -congestion -logic_level_distribution -file [file join $rpt_dir design_analysis.rpt]

set bitfile [file join $prj_dir grape.runs impl_1 grape_pcie_top.bit]
set bdir [file join $root_dir bitstreams]
file mkdir $bdir
file copy -force $bitfile [file join $bdir grape_pcie_top.bit]
set binfile [file join $prj_dir grape.runs impl_1 grape_pcie_top.bin]
if {[file exists $binfile]} { file copy -force $binfile [file join $bdir grape_pcie_top.bin] }

puts "RESUME: SUCCESS, WNS = [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]"
exit
