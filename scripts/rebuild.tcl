# ==============================================================================
# scripts/rebuild.tcl - Rebuild XCKU5PMini-GRAPE-v4.0 (default V4_SAFE 64p@300M)
# without regenerating XDMA & DDR4 MIG OOC caches! Automatically adds any new
# rtl/*.v files (e.g., rtl/grape_add64_dsp.v) to the existing project.
#
# Usage:
#   vivado -mode batch -source scripts/rebuild.tcl
#   vivado -mode batch -source scripts/rebuild.tcl -tclargs V4_FAST
# ==============================================================================

set grape_profile "V4_SAFE"
if {[info exists argc] && $argc >= 1} {
    set grape_profile [lindex $argv 0]
}

if {$grape_profile eq "V4_FAST"} {
    set num_pipes 64; set freq_mhz 333; set profile_id 42; set vdef "GRAPE_PROFILE_V4_FAST"
    set impl_strat "Performance_ExplorePostRoutePhysOpt"
} elseif {$grape_profile eq "V4_OPT"} {
    set num_pipes 72; set freq_mhz 300; set profile_id 40; set vdef "GRAPE_PROFILE_V4_OPT"
    set impl_strat "Performance_ExplorePostRoutePhysOpt"
} else {
    set grape_profile "V4_SAFE"
    set num_pipes 64; set freq_mhz 300; set profile_id 41; set vdef "GRAPE_PROFILE_V4_SAFE"
    set impl_strat "Performance_ExplorePostRoutePhysOpt"
}

set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize [file join $script_dir ..]]
set prj_dir    [file join $root_dir project grape]
set rpt_dir    [file join $root_dir reports]

open_project [file join $prj_dir grape.xpr]

# Auto-add any newly added RTL files (e.g. rtl/grape_add64_dsp.v) without wiping MIG!
foreach f [glob -nocomplain [file join $root_dir rtl *.v]] {
    if {[llength [get_files -quiet $f]] == 0} {
        puts "REBUILD: adding new RTL file $f"
        add_files -fileset sources_1 $f
    }
}
update_compile_order -fileset sources_1

set_property verilog_define [list $vdef] [current_fileset]

open_bd_design [get_files grape_bd.bd]
set_property -dict [list \
    CONFIG.NUM_PIPES  $num_pipes \
    CONFIG.VMP_WAYS   {1} \
    CONFIG.VMP_LOG2   {1} \
    CONFIG.FREQ_MHZ   $freq_mhz \
    CONFIG.PROFILE_ID $profile_id \
] [get_bd_cells grape_0]
set_property CONFIG.CLKOUT1_REQUESTED_OUT_FREQ [expr {$freq_mhz == 333 ? 333.333 : 300.000}] [get_bd_cells clk_wiz_0]
validate_bd_design
save_bd_design
close_bd_design [current_bd_design]

reset_run impl_1
reset_run synth_1
foreach ooc [get_runs -quiet *_synth_1 -filter {IS_SYNTHESIS}] {
    if {[string match "grape_bd_grape_0_0*" $ooc] ||
        [string match "grape_bd_rst_sync_0_0*" $ooc] ||
        [string match "grape_bd_clk_wiz_0_0*" $ooc]} {
        puts "REBUILD: resetting OOC run $ooc"
        reset_run $ooc
    }
}

set_property STEPS.SYNTH_DESIGN.ARGS.CONTROL_SET_OPT_THRESHOLD 16 [get_runs synth_1]
launch_runs synth_1 -jobs 2
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
    error "REBUILD: synthesis failed"
}

set_property strategy $impl_strat [get_runs impl_1]
set_property STEPS.PLACE_DESIGN.ARGS.DIRECTIVE AltSpreadLogic_high [get_runs impl_1]
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]
launch_runs impl_1 -to_step write_bitstream -jobs 1
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    error "REBUILD: implementation failed"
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

puts "REBUILD: SUCCESS ($grape_profile: $num_pipes pipes @ $freq_mhz MHz)"
puts "REBUILD: WNS = [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]"
exit
