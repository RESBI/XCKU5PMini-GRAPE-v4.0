# ==============================================================================
# scripts/create_project.tcl - Create XCKU5PMini-GRAPE-v4.0 Vivado 2024.2 project
# (Patch 3: 64p Default V4_SAFE, LUT Combining Enabled)
#
# Usage:
#   vivado -mode batch -source scripts/create_project.tcl
#   vivado -mode batch -source scripts/create_project.tcl -tclargs V4_FAST
#
# Profiles (override via -tclargs V4_SAFE|V4_FAST|V4_OPT):
#   V4_SAFE : 64 pipes @ 300.000 MHz -> 38.40 Gpps eff peak (~75% LUT, 67% DSP) [Default]
#   V4_FAST : 64 pipes @ 333.333 MHz -> 42.67 Gpps eff peak (~75% LUT, 67% DSP)
#   V4_OPT  : 72 pipes @ 300.000 MHz -> 43.20 Gpps eff peak (~84% LUT, 75% DSP)
# ==============================================================================
set grape_profile "V4_SAFE"
if {[info exists argc] && $argc >= 1} {
    set grape_profile [lindex $argv 0]
}

if {$grape_profile eq "V4_OPT"} {
    set compute_freq_mhz 300.000
    set num_pipes 72
    set profile_id 40
    set vdef "GRAPE_PROFILE_V4_OPT"
} elseif {$grape_profile eq "V4_FAST"} {
    set compute_freq_mhz 333.333
    set num_pipes 64
    set profile_id 42
    set vdef "GRAPE_PROFILE_V4_FAST"
} else {
    set grape_profile "V4_SAFE"
    set compute_freq_mhz 300.000
    set num_pipes 64
    set profile_id 41
    set vdef "GRAPE_PROFILE_V4_SAFE"
}

puts "CREATE_PROJECT: XCKU5PMini-GRAPE-v4.0 profile=$grape_profile ($num_pipes pipes @ $compute_freq_mhz MHz, define=$vdef)"

set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize [file join $script_dir ..]]
set prj_dir    [file join $root_dir project grape]
set part_name  xcku5p-ffvb676-1-e

if {[file exists $prj_dir]} {
    file delete -force $prj_dir
}
create_project -force grape $prj_dir -part $part_name
set_property target_language Verilog [current_project]

add_files -fileset sources_1 [glob -nocomplain [file join $root_dir rtl *.v]]
add_files -fileset sources_1 [glob -nocomplain [file join $root_dir rtl *.vh]]
set_property file_type {Verilog Header} [get_files -quiet *.vh]
set_property include_dirs [list [file join $root_dir rtl]] [current_fileset]
set_property verilog_define [list $vdef] [current_fileset]

add_files -fileset constrs_1 [file join $root_dir constrs grape.xdc]
if {[file exists [file join $root_dir constrs grape_v3_floorplan.xdc]]} {
    add_files -fileset constrs_1 [file join $root_dir constrs grape_v3_floorplan.xdc]
}

set sim_files [glob -nocomplain [file join $root_dir sim *.v]]
if {[llength $sim_files] > 0} {
    add_files -fileset sim_1 $sim_files
    set_property include_dirs [list [file join $root_dir rtl]] [get_filesets sim_1]
    set_property verilog_define [list $vdef] [get_filesets sim_1]
}

update_compile_order -fileset sources_1

# Build Block Design & generate grape_bd_wrapper
source [file join $root_dir bd grape_bd.tcl]
create_grape_bd $compute_freq_mhz $num_pipes $profile_id

make_wrapper -files [get_files grape_bd.bd] -top -import
set_property top grape_pcie_top [current_fileset]
update_compile_order -fileset sources_1

# UG949 Synthesis & Implementation tuning for KU5P -1 300-333 MHz
# Patch 3: Allow LUT combining (reduces CLB density from 99.3% to ~86% for clean routing)
set_property STEPS.SYNTH_DESIGN.ARGS.CONTROL_SET_OPT_THRESHOLD 16 [get_runs synth_1]
set_property strategy Performance_ExplorePostRoutePhysOpt [get_runs impl_1]
set_property STEPS.PLACE_DESIGN.ARGS.DIRECTIVE AltSpreadLogic_high [get_runs impl_1]
set_property STEPS.WRITE_BITSTREAM.ARGS.BIN_FILE true [get_runs impl_1]
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]

puts "CREATE_PROJECT: SUCCESS -> [file join $prj_dir grape.xpr]"
