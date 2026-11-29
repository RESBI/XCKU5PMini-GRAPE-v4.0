# ==============================================================================
# scripts/polish_wns_and_bitgen.tcl - In-place Post-Route Timing Closure (~5-10m)
#
# Opens the already-routed DCP (WNS = -0.005 ns, TNS = -0.541 ns) and runs
# targeted post-route phys_opt_design + route_design -tns_cleanup loops to
# close the remaining 5 ps to positive WNS (>= 0.000 ns) without re-running
# synthesis or placement, then regenerates reports and bitstreams!
#
# Usage:
#   vivado -mode batch -source scripts/polish_wns_and_bitgen.tcl
# ==============================================================================

set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize [file join $script_dir ..]]
set impl_dir   [file join $root_dir project grape grape.runs impl_1]
set rpt_dir    [file join $root_dir reports]
set bdir       [file join $root_dir bitstreams]

set dcp_in [file join $impl_dir grape_pcie_top_postroute_physopt.dcp]
if {![file exists $dcp_in]} {
    set dcp_in [file join $impl_dir grape_pcie_top_routed.dcp]
}
if {![file exists $dcp_in]} {
    error "POLISH: routed DCP not found in $impl_dir"
}

puts "POLISH: opening $dcp_in"
open_checkpoint $dcp_in

proc get_wns {} {
    set p [get_timing_paths -delay_type max -max_paths 1 -nworst 1]
    if {[llength $p] == 0} { return 0.0 }
    return [get_property SLACK $p]
}
proc get_whs {} {
    set p [get_timing_paths -delay_type min -max_paths 1 -nworst 1]
    if {[llength $p] == 0} { return 0.0 }
    return [get_property SLACK $p]
}

set wns [get_wns]
set whs [get_whs]
puts "POLISH: initial WNS = $wns ns, WHS = $whs ns"

set passes {
    {phys_opt_design -directive AggressiveExplore}
    {route_design -tns_cleanup}
    {phys_opt_design -directive AlternateReplication}
    {route_design -tns_cleanup}
    {phys_opt_design -directive AggressiveFanoutOpt}
}

set idx 0
foreach cmd $passes {
    if {$wns >= 0.0 && $whs >= 0.0} {
        puts "POLISH: timing ALREADY MET (WNS=$wns, WHS=$whs), stopping early!"
        break
    }
    incr idx
    puts "POLISH: pass $idx -> $cmd"
    eval $cmd
    set wns [get_wns]
    set whs [get_whs]
    puts "POLISH: after pass $idx -> WNS = $wns ns, WHS = $whs ns"
}

if {$whs < 0.0} {
    puts "POLISH: fixing minor hold violation (WHS=$whs)..."
    phys_opt_design -hold_fix
    set wns [get_wns]
    set whs [get_whs]
    puts "POLISH: after hold_fix -> WNS = $wns ns, WHS = $whs ns"
}

write_checkpoint -force [file join $impl_dir grape_pcie_top_postroute_polished.dcp]

file mkdir $rpt_dir
report_utilization     -file [file join $rpt_dir utilization.rpt]
report_timing_summary  -file [file join $rpt_dir timing_summary.rpt]
report_route_status    -file [file join $rpt_dir route_status.rpt]
report_design_analysis -congestion -logic_level_distribution -file [file join $rpt_dir design_analysis.rpt]

file mkdir $bdir
set bit_out [file join $bdir grape_pcie_top.bit]
write_bitstream -force -bin_file $bit_out

puts "POLISH: DONE! Final WNS = $wns ns, WHS = $whs ns -> $bit_out"
exit
