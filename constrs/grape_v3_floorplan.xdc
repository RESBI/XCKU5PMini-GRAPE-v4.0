# ==============================================================================
# constrs/grape_v3_floorplan.xdc - XCKU5PMini-GRAPE-v3.0 Optional Soft Floorplan
#
# Purpose:
#   - Guides Vivado placer on xcku5p-ffvb676-1-e for V3_OPT (112p, 14 clusters)
#     and V3_MAX (120p, 15 clusters) so each 8-pipe cluster (112 DSP48E2 +
#     8 RAMB18E2 + ~8,400 LUTs) stays aligned with vertical DSP/BRAM columns
#     and avoids crossing clock-region centers on 3-DSP R^2 cascades.
#   - Uses IS_SOFT TRUE so the router can borrow adjacent CLB sites without
#     creating artificial boundary congestion.
#   - By default, all Pblock lines below are commented out as a clean template:
#     run 1st build unconstrained first (at 64.9%-68.8% LUT, Vivado often closes
#     300 MHz cleanly without Pblocks), then uncomment & tune CLOCKREGION coords
#     in Vivado Device View only if Global Congestion >= Level 5 or WNS < 0.
# ==============================================================================

# Example Soft Pblock Template (uncomment if needed after 1st impl_1):
# create_pblock pblock_cl_0
# add_cells_to_pblock [get_pblocks pblock_cl_0] [get_cells -quiet -hierarchical -filter {NAME =~ *u_array/gen_cl[0].*}]
# resize_pblock [get_pblocks pblock_cl_0] -add {CLOCKREGION_X0Y0:CLOCKREGION_X1Y1}
# set_property IS_SOFT TRUE [get_pblocks pblock_cl_0]
