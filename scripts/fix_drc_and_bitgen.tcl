# ==============================================================================
# XCKU5PMini-GRAPE-v3.0 Patch 4: Fast In-Place DRC AVAL-153 Fix + Bitstream
# Opens already-routed grape_pcie_top_routed.dcp (~1 min, skips 2h P&R!),
# sets ACASCREG=0 & BCASCREG=0 on the 672 AREG=0 DSP48E2 cells, dumps final
# routed timing/utilization reports, runs DRC, and writes bitstream.
# Usage:
#   vivado -mode batch -source scripts/fix_drc_and_bitgen.tcl
# ==============================================================================
set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize [file join $script_dir ..]]
set impl_dir   [file join $root_dir project grape grape.runs impl_1]
set rpt_dir    [file join $root_dir reports]
file mkdir $rpt_dir

set routed_dcp [file join $impl_dir grape_pcie_top_routed.dcp]
if {![file exists $routed_dcp]} {
    error "Routed DCP not found: $routed_dcp"
}

puts "PATCH4: Opening routed checkpoint $routed_dcp ..."
open_checkpoint $routed_dcp

# 1. Dump final routed timing & utilization reports FIRST
report_timing_summary -delay_type min_max -report_unconstrained -check_timing_verbose -max_paths 20 -input_pins -routable_nets -file [file join $rpt_dir timing_summary_routed.rpt]
report_utilization -file [file join $rpt_dir utilization_routed.rpt]

# 2. Patch ACASCREG=0 & BCASCREG=0 on all AREG==0 DSP_A_B_DATA / DSP48E2 cells (672 cells)
set dsp_ab [get_cells -quiet -hier -filter {REF_NAME == DSP_A_B_DATA && AREG == 0}]
set n_ab [llength $dsp_ab]
puts "PATCH4: Found $n_ab DSP_A_B_DATA cells with AREG==0"
if {$n_ab > 0} {
    set_property ACASCREG 0 $dsp_ab
    set_property BCASCREG 0 $dsp_ab
}

set dsp_top [get_cells -quiet -hier -filter {REF_NAME == DSP48E2 && AREG == 0}]
set n_top [llength $dsp_top]
if {$n_top > 0} {
    puts "PATCH4: Found $n_top DSP48E2 cells with AREG==0"
    catch {set_property ACASCREG 0 $dsp_top}
    catch {set_property BCASCREG 0 $dsp_top}
}

# 3. Save patched routed DCP & verify DRC
set fixed_dcp [file join $impl_dir grape_pcie_top_routed_drcfixed.dcp]
write_checkpoint -force $fixed_dcp

puts "PATCH4: Running report_drc..."
report_drc -file [file join $rpt_dir drc_after_patch4.rpt]

# 4. Generate bitstream directly
set bit_file [file join $impl_dir grape_pcie_top.bit]
puts "PATCH4: Writing bitstream to $bit_file ..."
write_bitstream -force $bit_file
puts "PATCH4: SUCCESS! Bitstream generated at $bit_file"
puts "PATCH4: Timing report saved to [file join $rpt_dir timing_summary_routed.rpt]"
