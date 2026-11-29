# ==============================================================================
# bd/grape_bd.tcl - XCKU5PMini-GRAPE-v3.0 Block Design
#
# Preserves 100% of the board-proven XDMA / DDR4 MIG / SmartConnect / Reset
# topology while binding grape_0 (rtl/grape_top.v) with explicit v3.0 profile
# parameters (NUM_PIPES, VMP_WAYS=1, FREQ_MHZ, PROFILE_ID).
# ==============================================================================

proc create_grape_bd {{compute_freq_mhz 300.000} {num_pipes 112} {profile_id 30}} {
    puts "BD: XCKU5PMini-GRAPE-v3.0 compute_freq=${compute_freq_mhz} MHz, NUM_PIPES=${num_pipes}, VMP=1, PROFILE_ID=${profile_id}"

    set vlnv_xdma  [lindex [get_ipdefs -all -filter {NAME == xdma}] end]
    set vlnv_util  [lindex [get_ipdefs -all -filter {NAME == util_ds_buf}] end]
    set vlnv_sc    [lindex [get_ipdefs -all -filter {NAME == smartconnect}] end]
    set vlnv_ddr4  [lindex [get_ipdefs -all -filter {NAME == ddr4}] end]
    set vlnv_psr   [lindex [get_ipdefs -all -filter {NAME == proc_sys_reset}] end]
    set vlnv_uvl   [lindex [get_ipdefs -all -filter {NAME == util_vector_logic}] end]
    set vlnv_xlc   [lindex [get_ipdefs -all -filter {NAME == xlconstant}] end]
    set vlnv_cwz   [lindex [get_ipdefs -all -filter {NAME == clk_wiz}] end]

    create_bd_design "grape_bd"

    # XDMA (PCIe Gen3 x4, DMA mode)
    set xdma [create_bd_cell -type ip -vlnv $vlnv_xdma xdma_0]
    set_property -dict [list \
        CONFIG.functional_mode            {DMA} \
        CONFIG.pl_link_cap_max_link_width  {X4} \
        CONFIG.pl_link_cap_max_link_speed  {8.0_GT/s} \
        CONFIG.ref_clk_freq                {100_MHz} \
        CONFIG.axi_data_width              {256_bit} \
        CONFIG.axi_addr_width              {64} \
        CONFIG.axi_id_width                {4} \
        CONFIG.xdma_rnum_chnl              {1} \
        CONFIG.axilite_master_en           {true} \
        CONFIG.xdma_num_usr_irq            {1} \
        CONFIG.pf0_msi_enabled             {true} \
        CONFIG.pf0_msi_cap_multimsgcap     {1_vector} \
        CONFIG.pf0_msix_enabled            {true} \
    ] $xdma

    set dsbuf [create_bd_cell -type ip -vlnv $vlnv_util util_ds_buf_0]
    set_property -dict [list CONFIG.C_BUF_TYPE {IBUFDSGTE}] $dsbuf

    # DDR4 MIG (MT40A512M16HA-075E, 1 GB x16)
    set ddr [create_bd_cell -type ip -vlnv $vlnv_ddr4 ddr4_0]
    set ddr_params [list \
        C0.DDR4_MemoryPart                   {MT40A512M16HA-075E} \
        C0.DDR4_MemoryType                   {Components} \
        C0.DDR4_TimePeriod                   {833} \
        C0.DDR4_DataWidth                    {16} \
        C0.DDR4_AxiSelection                 {true} \
        C0.DDR4_AxiDataWidth                 {128} \
        C0.DDR4_AxiAddressWidth              {30} \
        C0.DDR4_AxiIDWidth                   {4} \
        C0.DDR4_AxiArbitrationScheme         {RD_PRI_REG} \
        C0.DDR4_AxiNarrowBurst               {false} \
        C0.DDR4_InputClockPeriod             {9996} \
        System_Clock                         {Differential} \
        Reference_Clock                      {Differential} \
        C0.DDR4_OnDieTermination             {RZQ/6} \
        C0.DDR4_OutputDriverImpedenceControl {RZQ/7} \
        C0.DDR4_CasLatency                   {17} \
        C0.DDR4_CasWriteLatency              {12} \
        C0.DDR4_DataMask                     {DM_NO_DBI} \
        C0.DDR4_Slot                         {Single} \
        C0.DDR4_ChipSelect                   {true} \
        C0.DDR4_Mem_Add_Map                  {ROW_COLUMN_BANK} \
        C0.DDR4_AutoPrecharge                {false} \
        C0.DDR4_Ecc                          {false} \
        C0.DDR4_MCS_ECC                      {false} \
        C0.DDR4_BurstLength                  {8} \
        C0.DDR4_Ordering                     {Normal} \
        DCI_Cascade                          {false} \
        Debug_Signal                         {Disable} \
    ]
    foreach {k v} $ddr_params {
        catch {set_property CONFIG.$k $v $ddr}
    }

    # Compute clock MMCM (125 MHz -> 300 / 333.333 MHz)
    set cwz [create_bd_cell -type ip -vlnv $vlnv_cwz clk_wiz_0]
    set_property -dict [list \
        CONFIG.PRIM_IN_FREQ              {125.000} \
        CONFIG.PRIM_SOURCE               {No_buffer} \
        CONFIG.CLKOUT1_REQUESTED_OUT_FREQ $compute_freq_mhz \
        CONFIG.USE_LOCKED                {true} \
        CONFIG.USE_RESET                 {false} \
    ] $cwz

    set sc0 [create_bd_cell -type ip -vlnv $vlnv_sc smartconnect_0]
    set_property -dict [list CONFIG.NUM_SI {2} CONFIG.NUM_MI {1} CONFIG.NUM_CLKS {3}] $sc0

    set sc1 [create_bd_cell -type ip -vlnv $vlnv_sc smartconnect_1]
    set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1} CONFIG.NUM_CLKS {2}] $sc1

    set psr [create_bd_cell -type ip -vlnv $vlnv_psr proc_sys_reset_0]
    set notg [create_bd_cell -type ip -vlnv $vlnv_uvl util_vector_logic_0]
    set_property -dict [list CONFIG.C_SIZE {1} CONFIG.C_OPERATION {not}] $notg
    set vcc [create_bd_cell -type ip -vlnv $vlnv_xlc vcc_1]
    set_property -dict [list CONFIG.CONST_VAL {1} CONFIG.CONST_WIDTH {1}] $vcc
    connect_bd_net [get_bd_pins vcc_1/dout] [get_bd_pins proc_sys_reset_0/dcm_locked]

    # GRAPE v3.0 Module Reference with explicit parameters
    set mdl [create_bd_cell -type module -reference grape_top grape_0]
    set freq_int [expr {int(round($compute_freq_mhz))}]
    set_property -dict [list \
        CONFIG.NUM_PIPES  $num_pipes \
        CONFIG.VMP_WAYS   {1} \
        CONFIG.VMP_LOG2   {1} \
        CONFIG.FREQ_MHZ   $freq_int \
        CONFIG.PROFILE_ID $profile_id \
    ] $mdl

    # External interfaces
    create_bd_intf_port -mode Master -vlnv xilinx.com:interface:pcie_7x_mgt_rtl:1.0 pci_exp
    connect_bd_intf_net [get_bd_intf_ports pci_exp] [get_bd_intf_pins xdma_0/pcie_mgt]

    create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 pcie_sys_clk
    set_property CONFIG.FREQ_HZ 100000000 [get_bd_intf_ports pcie_sys_clk]
    connect_bd_intf_net [get_bd_intf_ports pcie_sys_clk] [get_bd_intf_pins util_ds_buf_0/CLK_IN_D]
    connect_bd_net [get_bd_pins util_ds_buf_0/IBUF_OUT]      [get_bd_pins xdma_0/sys_clk_gt]
    connect_bd_net [get_bd_pins util_ds_buf_0/IBUF_DS_ODIV2] [get_bd_pins xdma_0/sys_clk]

    set rst [create_bd_port -dir I -type rst pcie_rstn]
    set_property -dict [list CONFIG.POLARITY {ACTIVE_LOW}] $rst
    connect_bd_net [get_bd_ports pcie_rstn] [get_bd_pins xdma_0/sys_rst_n]

    create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 sys_ddr_clk
    set_property CONFIG.FREQ_HZ 100000000 [get_bd_intf_ports sys_ddr_clk]
    connect_bd_intf_net [get_bd_intf_ports sys_ddr_clk] [get_bd_intf_pins ddr4_0/C0_SYS_CLK]

    create_bd_intf_port -mode Master -vlnv xilinx.com:interface:ddr4_rtl:1.0 c0_ddr4
    connect_bd_intf_net [get_bd_intf_ports c0_ddr4] [get_bd_intf_pins ddr4_0/C0_DDR4]

    create_bd_port -dir O user_lnk_up
    create_bd_port -dir O ddr_calib_done
    create_bd_port -dir O led0

    # AXI wiring
    connect_bd_intf_net [get_bd_intf_pins xdma_0/M_AXI]          [get_bd_intf_pins smartconnect_0/S00_AXI]
    connect_bd_intf_net [get_bd_intf_pins grape_0/M_AXI]         [get_bd_intf_pins smartconnect_0/S01_AXI]
    connect_bd_intf_net [get_bd_intf_pins smartconnect_0/M00_AXI] [get_bd_intf_pins ddr4_0/C0_DDR4_S_AXI]
    connect_bd_intf_net [get_bd_intf_pins xdma_0/M_AXI_LITE]     [get_bd_intf_pins smartconnect_1/S00_AXI]
    connect_bd_intf_net [get_bd_intf_pins smartconnect_1/M00_AXI] [get_bd_intf_pins grape_0/S_AXI]

    # Clocks
    connect_bd_net [get_bd_pins xdma_0/axi_aclk] \
        [get_bd_pins smartconnect_0/aclk] \
        [get_bd_pins smartconnect_1/aclk] \
        [get_bd_pins clk_wiz_0/clk_in1] \
        [get_bd_pins grape_0/irq_clk]

    connect_bd_net [get_bd_pins ddr4_0/c0_ddr4_ui_clk] \
        [get_bd_pins smartconnect_0/aclk1] \
        [get_bd_pins proc_sys_reset_0/slowest_sync_clk]

    connect_bd_net [get_bd_pins clk_wiz_0/clk_out1] \
        [get_bd_pins smartconnect_0/aclk2] \
        [get_bd_pins smartconnect_1/aclk1] \
        [get_bd_pins grape_0/clk]

    # Resets
    connect_bd_net [get_bd_pins xdma_0/axi_aresetn] \
        [get_bd_pins smartconnect_0/aresetn] \
        [get_bd_pins smartconnect_1/aresetn] \
        [get_bd_pins util_vector_logic_0/Op1] \
        [get_bd_pins grape_0/irq_rstn]

    connect_bd_net [get_bd_pins ddr4_0/c0_ddr4_ui_clk_sync_rst] [get_bd_pins proc_sys_reset_0/ext_reset_in]
    connect_bd_net [get_bd_pins proc_sys_reset_0/peripheral_aresetn] [get_bd_pins ddr4_0/c0_ddr4_aresetn]
    connect_bd_net [get_bd_pins util_vector_logic_0/Res] [get_bd_pins ddr4_0/sys_rst]

    set rstsync [create_bd_cell -type module -reference grape_rst_sync rst_sync_0]
    connect_bd_net [get_bd_pins clk_wiz_0/clk_out1] [get_bd_pins rst_sync_0/clk]
    connect_bd_net [get_bd_pins clk_wiz_0/locked]   [get_bd_pins rst_sync_0/pll_locked]
    connect_bd_net [get_bd_pins xdma_0/axi_aresetn] [get_bd_pins rst_sync_0/ext_rstn]
    connect_bd_net [get_bd_pins rst_sync_0/rstn]    [get_bd_pins grape_0/rstn]

    # Status / IRQ
    connect_bd_net [get_bd_pins xdma_0/user_lnk_up] [get_bd_ports user_lnk_up] [get_bd_pins grape_0/pcie_lnk_up]
    connect_bd_net [get_bd_pins ddr4_0/c0_init_calib_complete] [get_bd_ports ddr_calib_done] [get_bd_pins grape_0/ddr_calib_done]
    connect_bd_net [get_bd_pins grape_0/led] [get_bd_ports led0]
    connect_bd_net [get_bd_pins grape_0/usr_irq_req] [get_bd_pins xdma_0/usr_irq_req]
    connect_bd_net [get_bd_pins xdma_0/usr_irq_ack]  [get_bd_pins grape_0/usr_irq_ack]

    validate_bd_design

    set mig_seg [get_bd_addr_segs ddr4_0/C0_DDR4_memory_map/C0_DDR4_window_block]
    if {[llength $mig_seg] == 0} { set mig_seg [get_bd_addr_segs ddr4_0/C0_DDR4_memory_map/*] }
    if {[llength $mig_seg] == 0} { assign_bd_address } else { assign_bd_address -offset 0x00000000 -range 0x40000000 $mig_seg }

    set mdl_seg [get_bd_addr_segs grape_0/S_AXI/*]
    if {[llength $mdl_seg] == 0} { set mdl_seg [get_bd_addr_segs grape_0/*] }
    if {[llength $mdl_seg] > 0} { assign_bd_address -offset 0x00000000 -range 0x00001000 $mdl_seg }

    validate_bd_design
    save_bd_design
    puts "BD: grape_bd v3.0 created successfully"
    return [current_bd_design]
}
