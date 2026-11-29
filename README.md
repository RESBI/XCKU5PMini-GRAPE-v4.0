# XCKU5PMini-GRAPE-v4.0

**English** | [简体中文](README_CN.md)

![JingNengGuan XCKU5PMini Development Board](docs/images/IMG_20261121_165633.jpg)

A collisionless astrophysical direct-summation $N$-body gravity accelerator (v4.0) targeting the **JingNengGuan XCKU5PMini** development board (AMD/Xilinx Kintex UltraScale+ `xcku5p-ffvb676-1-e`, `-1` speed grade, PCIe Gen3 x4, 1 GB onboard DDR4).

While remaining 100% compatible with the existing XDMA PCIe, DDR4 MIG, and BAR0 CSR infrastructure (and falling back to full v3.0 matrix mode when symmetric mode is disabled), v4.0 exploits **Newton's Third Law ($j>i$ upper-triangle symmetric dual-accumulation)** to push past the single-FPGA DSP ceiling: each physical pipeline shares the expensive distance-squared and fused Chebyshev interpolation core, concurrently producing both the forward force on particle $i$ and the strictly collinear reaction force on particle $j$, backed by a **252-DSP 64-bit reduction tree** and **32 UltraRAM `j_acc` accumulators**. The default `V4_SAFE` profile uses only **64 physical pipelines @ 300 MHz** to deliver **38.40 Gpps (1,459.2 GFLOPS)** equivalent peak throughput while reducing CLB LUTs from 78.59% (v3.0) to **70.84%** and DSPs to **80.87%** (Vivado 2024.2 `WNS = -0.005 ns`, `TNS = -0.482 ns`, `WHS = +0.003 ns`, 0 routing errors, 0 DRC errors). Silicon verification measures **0.0044%** force RMS error and **0.0026%** potential RMS error on Plummer spheres, sustained throughput of **37.61 Gpps (1,429.3 GFLOPS, 97.9% efficiency)** at $N=262{,}144$, and a 64K 60,001-step cold-collapse run (2.09 hours, 0 checksum errors) with **14.4×** better angular-momentum conservation than v3.0 (**295×** better than v1.0) and **3.90×** lower COM drift than v3.0.

> [!WARNING]
> **Power Delivery & Thermal Safety Notice**
>
> The default `V4_SAFE` profile (64 dual-accumulation pipelines + 252 reduction-tree DSPs + 48 UltraRAMs @ 300 MHz, 80.87% DSP48E2 and 70.84% CLB LUT utilization) draws substantial dynamic power under sustained full load. During actual 64K long-duration runs on the stock board, **severe overheating occurred and triggered the FPGA's thermal shutdown protection**, while the onboard power-delivery circuitry (core VRM inductors and regulators) also became very hot—indicating it may be operating near or beyond its continuous load rating. Always monitor the FPGA die temperature via Vivado Hardware Manager SYSMON, check VRM temperatures, and ensure strong chassis airflow.
>
> If you plan to run large-scale, multi-hour simulations, consider upgrading the cooling solution and **verifying that the core power rail can safely sustain >15 W continuously (as a conservative precaution)**; if cooling or VRM headroom is limited, lower the compute clock frequency or shorten continuous full-load intervals. If you choose to replace the heatsink, do so only when necessary and with proper care—**prolonged overheating, VRM overload, or improper heatsink installation (such as uneven mounting pressure cracking the package, poor thermal contact, or shorting nearby SMD components) can permanently damage the board.**

---

## 1. Background: The University of Tokyo GRAPE Project & Generation Positioning

**GRAPE (GRAvity PipE)** is a series of special-purpose astrophysical $N$-body supercomputers initiated in 1989 at the University of Tokyo by Daiichiro Sugimoto, Junichiro Makino, Tomoyoshi Ito, Toshikazu Ebisuzaki, and later Makoto Taiji, Toshiyuki Fukushige, and Atsushi Kawai ([Sugimoto et al. 1990](https://www.singulium.org/paper?doi=10.1038%2F345033a0); [Makino & Saitoh 2012, PTEP](https://academic.oup.com/ptep/article/2012/1/01A303/1568935)). Its central principle is to offload the $O(N^2)$ pairwise gravitational force summation onto dedicated hardware pipelines while keeping $O(N)$ orbit integration on a general-purpose host.

The GRAPE lineage follows a classic **odd/even generational split**:
- **Odd generations** (GRAPE-1 / 3 / 5 / 7 / 9-G5): target **collisionless systems** (galaxies, dark-matter halos, large-scale structure), computing acceleration and potential without Jerk using compact LNS pipelines.
- **Even generations** (GRAPE-2 / 4 / 6 / 6A / 9-G6): target **collisional systems** (globular cluster cores, binary black holes), using high-precision floating-point / wide fixed-point pipelines with fourth-order Hermite Jerk evaluation.

**Objective positioning of v4.0**:
- **Functionality & hardware form factor benchmark against GRAPE-5 / GRAPE-7**: v4.0 computes softened gravitational acceleration $\mathbf{a}_i$ and potential $\phi_i$ without a Hermite Jerk datapath, placing it functionally in the collisionless odd-generation family and in commercial-FPGA form factor alongside [GRAPE-7 (Kawai & Fukushige 2006)](http://www.kfcr.jp/grape7-e.html). Unlike classic unidirectional full-matrix GRAPE designs, v4.0 implements hardware Newton's 3rd law dual-accumulation (two directed interactions per pipeline evaluation).
- **Numerical accuracy occupies an intermediate tier with no strict 1:1 historical LNS counterpart**: with 32-bit fixed-point coordinates and an 18-bit-mantissa Chebyshev DSP48E2 core, v4.0 measures **0.0044%** ($4.4\times 10^{-5}$) force RMS error—roughly **68× tighter** than GRAPE-5 / GRAPE-7 (~0.3%)—while shared normalized vectors and post-truncation negation markedly improve long-term angular-momentum conservation; however, it remains below GRAPE-6 / GRAPE-6A's collisional FP32/FP64 precision ($\sim 10^{-7}$ with Jerk).

---

## 2. Key Specifications & Cross-Generation Performance Comparison

### 2.1 Measured Silicon Specifications (Default `V4_SAFE` Profile)

| Metric | v4.0 Silicon Result (Default `V4_SAFE`) | Notes |
| :--- | :--- | :--- |
| **Target Hardware** | JingNengGuan XCKU5PMini (`xcku5p-ffvb676-1-e`) | PCIe Gen3 x4 (XDMA) + 1 GB DDR4 |
| **Compute Array** | 64 physical pipelines × Newton's 3rd Law dual-acc (`VMP=1`) | 300 MHz clock; equivalent peak **38.40 Gpps / 1,459.2 GFLOPS** |
| **Resource Utilization** | LUT 70.84% · FF 43.57% · DSP 80.87% · BRAM 29.06% · URAM 75.00% | 1,475 DSP48E2 (incl. 252 tree DSPs), 48 URAMs |
| **Implementation & Timing** | `WNS = -0.005 ns` (`TNS = -0.482 ns`, 142/517,288 endpoints), `WHS = +0.003 ns` | Vivado 2024.2, 0 routing / 0 DRC errors (see note in §2.3) |
| **Accuracy (Plummer $N=2{,}048, \epsilon=0.02$)** | Force RMS **0.0044%** (Max 0.0163%), Pot RMS **0.0026%** | Against host IEEE-754 FP64; hardware DMA XOR-16 match |
| **Multi-Scale Sustained Throughput** | 16K: 34.60 · 64K: 37.08 · 128K: 37.43 · 256K: **37.61 Gpps** | **90.1%–97.9%** peak efficiency; 256K Wall **36.05 Gpps** |
| **Long-Run Stability (64K, 60,001 steps)** | **2.09 hours** continuous @ **37.08 Gpps**, `csum_fail = 0` | $2.577\times 10^{14}$ interactions; final $\lVert\Delta\mathbf{L}\rVert = 3.72\times 10^{-6}$ |

### 2.2 Comparison Against Benchmark GRAPE Generations & v1.0 / v3.0

Normalized to **equivalent directed particle-pair throughput (Gpps)** and the standard collisionless `38 ops/pair` GFLOPS convention:

| System | Year & Hardware | Pipelines × Clock | Peak (Gpps) | Equiv. Peak (@38 ops) | Force RMS Error | Typical Board Power | Host Interface |
| :--- | :--- | :--- | ---: | ---: | ---: | ---: | :--- |
| **[GRAPE-5](https://arxiv.org/pdf/astro-ph/9909116)** (full board) | 1999 · 8× G5 ASIC (0.5 µm) | 16 phys (96 VMP) @ 80 MHz | 1.28 Gpps | 48.6 GFLOPS* | ~0.3% | ~70 W | PCI (PHIB+Hlink) |
| **[GRAPE-6A](https://arxiv.org/pdf/astro-ph/0504407)** (force-only) | 2005 · 4× G6 ASIC (0.25 µm) | 24 phys (48 VMP) @ 90 MHz | 2.30 Gpps† | 87.5 GFLOPS† | ~10⁻⁵% (FP32/64) | ~48 W | PCI 32b/33 MHz |
| **[GRAPE-7 M600](http://www.kfcr.jp/grape7-e.html)** | 2006 · 6× Cyclone II | 120 phys @ 100 MHz | 12.00 Gpps | 456.0 GFLOPS | ~0.3% | 20–30 W | PCI-X / PCIe x4 |
| **[GRAPE-7 M800](http://www.kfcr.jp/grape7-e.html)** | 2006 · 4× Cyclone III | 128 phys @ 170 MHz | 21.76 Gpps | 827.0 GFLOPS | ~0.3% | ~30 W | PCIe x16 |
| **[XCKU5PMini-GRAPE-v1.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v1.0)** | 2026 · 1× XCKU5P (17b LNS) | 64 phys (512 VMP) @ 300 MHz | 19.20 Gpps (meas. 18.76) | 729.6 GFLOPS (meas. 713.0) | 0.1440% | ~15–20 W | PCIe Gen3 x4 |
| **[XCKU5PMini-GRAPE-v3.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v3.0)** | 2026 · 1× XCKU5P (14-DSP $N^2$) | 112 phys (1-VMP) @ 300 MHz | 33.60 Gpps (meas. 33.55) | 1,276.8 GFLOPS (meas. 1,275.1) | 0.0046% | ~26–30 W (est.) | PCIe Gen3 x4 |
| **XCKU5PMini-GRAPE-v4.0** | **2026 · 1× XCKU5P (19-DSP N3L)** | **64 phys (dual-acc) @ 300 MHz** | **38.40 Gpps** (meas. **37.61**) | **1,459.2 GFLOPS** (meas. **1,429.3**) | **0.0044%** | **~24–28 W (est.)** | **PCIe Gen3 x4** |

*\*Note: GRAPE-5 reports `38.4 GFLOPS` at `30 ops/pair`, corresponding to `48.6 GFLOPS` at `38 ops/pair`. †GRAPE-6A reports `131.3 GFLOPS` at `57 ops/pair` with Jerk and `87.5 GFLOPS` in force-only mode.*

### 2.3 Head-to-Head Silicon Comparison Against v1.0 & v3.0

On the exact same JingNengGuan XCKU5PMini board under identical initial conditions, v4.0 compares with [XCKU5PMini-GRAPE-v1.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v1.0) and [XCKU5PMini-GRAPE-v3.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v3.0) as follows:

| Metric | [v1.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v1.0) (64p LNS) | [v3.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v3.0) (112p $N^2$) | v4.0 (64p N3L Dual-Acc) | v4.0 vs. v3.0 / v1.0 |
| :--- | ---: | ---: | ---: | :--- |
| **Equivalent Peak** | 19.20 Gpps | 33.60 Gpps | **38.40 Gpps (1,459.2 GF)** | **+14.3%** vs. v3, **2.00×** vs. v1 |
| **$N=16\text{K} / 64\text{K} / 256\text{K}$ Sustained** | 17.24 / 18.67 / 18.76 | 32.82 / 33.39 / 33.55 | **34.60 / 37.08 / 37.61 Gpps** | **+5.4%–12.1%** vs. v3, **2.00×** vs. v1 |
| **Resources (LUT / DSP / URAM)** | 82.3% / 0.16% / 50% | 78.6% / 86.4% / 50% | **70.8% / 80.9% / 75%** | LUT −7.8%, DSP −5.5% |
| **Plummer Force / Pot RMS** | 0.1440% / 0.0894% | 0.0046% / 0.0026% | **0.0044% / 0.0026%** | Post-truncation negation cancels bias |
| **64K 60,001-Step Wall Time** | 3.94 h (14,167.5 s) | 2.24 h (8,050.9 s) | **2.09 h (7,509.9 s)** | **1.07×** vs. v3, **1.89×** vs. v1 |
| **64K Angular Momentum $\lVert\Delta\mathbf{L}\rVert$** | $1.10\times 10^{-3}$ | $5.35\times 10^{-5}$ | **$3.72\times 10^{-6}$** | **14.4×** vs. v3, **295×** vs. v1 |
| **64K COM Displacement $\lVert\Delta\mathbf{r}_{\text{COM}}\rVert$** | **0.0438** | 3.2336 | **0.8299** | **3.90×** lower vs. v3 ($K_{\text{COM}}$ **14.6×** lower) |
| **64K Final Total Energy $\Delta E/\lvert E_0\rvert$** | $+4.49\times 10^{-5}$ (0-crossing) | $+2.20\times 10^{-4}$ | $+2.35\times 10^{-4}$ | Matches v3; well below $10^{-3}$ threshold |
| **64K Internal Energy Slope ($t\ge 50$)** | $+1.18\times 10^{-6}/t$ | **$+1.74\times 10^{-7}/t$** | $+5.01\times 10^{-7}/t$ | **2.35×** better vs. v1; slightly above v3 (see note below) |

> [!NOTE]
> **Candid Notes on Timing Slack & 64K Energy Drift**
>
> - **Timing status (`WNS = -0.005 ns`, `TNS = -0.482 ns`)**: The final 300 MHz sign-off leaves a 5 ps setup deficit (equivalent to 299.55 MHz). Inspection shows the Top-1 path (`next_i_offset_reg[0] -> next2_batch_n_reg[8]/R`) toggles only at batch boundaries and is functionally a 24+ cycle multicycle path; on silicon, 90,006 cumulative hardware runs (4K 30K-step + 64K 60K-step) passed with `csum_fail = 0`. For a strictly green Vivado timing report, add a multicycle constraint on `next2_*` in XDC or adjust the compute clock to 295 MHz.
> - **Long-term energy drift (final $\Delta E/|E_0| = +2.35\times 10^{-4}$, COM-corrected slope $+5.01\times 10^{-7}/t$)**: v4.0's COM-corrected internal energy slope beats v1.0 by 2.35× but is slightly higher than v3.0 ($+1.74\times 10^{-7}/t$). In v3.0, the uniform negative bias field is nearly conservative (its work goes almost entirely into removable rigid-body COM kinetic energy $K_{\text{COM}}$), whereas in v4.0—after 0-ULP cancellation on 82% equal-mass pairs—asymmetric truncation and `i_acc`/`j_acc` accumulation order on the remaining 18% cross-mass pairs introduce a tiny non-conservative residual (total energy drift still matches v3.0). For full critical-path analysis, mathematical derivations, and bit-exact RTL experiments, see Sections 4 and 5.3–5.5 of the [English Technical Report](docs/XCKU5PMini_GRAPE_v4.0_Technical_Report_EN.pdf).

---

## 3. Architecture Overview

v4.0 retains the three-clock-domain architecture (125 MHz XDMA, DDR4 MIG, and 300 MHz compute core) while restructuring the compute topology around **upper-triangle ($j>i$) symmetric dual-accumulation**:

- **19-DSP48E2 Dual-Path Shared Pipeline**: Each pipeline shares S1–S9 (block-exponent normalization, 3-DSP distance-squared cascade, 2:1 shared `RAMB18E2` ROM, and 2-DSP fused Chebyshev interpolation) and adds 5 DSP48E2 slices in S10–S11 for the reaction force on $j$ (using positive multiply + post-truncation negation for exact 0-ULP Newton's 3rd law cancellation on equal-mass pairs), trading +21% per-pipe DSPs for **2.0× effective throughput**.
- **252-DSP Offloaded 2-Level 64-bit Reduction Tree (`grape_add64_dsp.v` / `grape_j_reduce_tree.v`)**: Every cycle, 64 pipes emit 64 reaction-force increments (4×64-bit each) for the broadcast source particle $j$. Idle DSP48E2 slices (`ONE48` + 16-bit `CARRY8`) implement the 8-cluster intra-cluster $8\to 1$ (224 DSPs) and inter-cluster $8\to 1$ (28 DSPs) pipelined reduction tree, saving 13,738 CLB LUTs.
- **32K Unified-Tile 48-URAM Engine (`grape_j_acc_uram.v`)**: 48 of 64 UltraRAMs are partitioned into 16 `j_coord` (512 KB, 32,768 particles) and 32 `j_acc` (1 MB, 32,768 × 256-bit), using a 0-LUT `s0` address register, `cascade_height=2`, internal `OREG`, and 3-tap ($d=1,2,3$) RAW forwarding for single-cycle 300 MHz read-modify-write accumulation.

```mermaid
flowchart LR
    Host["Host Software<br/>GrapeHost / GrapeSim"]
    subgraph FPGA["JingNengGuan XCKU5PMini (xcku5p-ffvb676-1-e)"]
        XDMA["XDMA PCIe Gen3 x4<br/>125 MHz · BAR0 CSR"]
        SC["AXI SmartConnect"]
        DDR["MIG DDR4 1 GB<br/>(i/j particles + i_out + j_out)"]
        subgraph CORE["grape_top (300 MHz Newton's 3rd Law Core)"]
            DMA["128-bit Full-Duplex AXI4 DMA<br/>64-Beat · 4KB-Safe · XOR-16"]
            JCOORD["16×URAM j_coord<br/>32K × 128-bit"]
            ARR["64 × 19-DSP Dual-Path Pipes (8 Clusters×8)<br/>Shared Core · On-DSP i_acc + j Reaction"]
            TREE["252-DSP 2-Level 64-bit Tree<br/>64→8→1 (12-Cycle Pipelined)"]
            JACC["32×URAM j_acc (1 MB)<br/>32K×256b · OREG · 3-Tap RAW Fwd"]
        end
    end

    Host <-->|PCIe Gen3 x4| XDMA
    XDMA <--> SC
    SC <--> DDR
    XDMA -->|AXI4-Lite CSR| CORE
    SC <-->|128-bit AXI4| DMA
    DMA --> JCOORD --> ARR
    ARR -->|i_out| DMA
    ARR -->|64 j-deltas| TREE --> JACC -->|j_out| DMA
```

*For full microarchitectural details and the mathematical proof of angular-momentum conservation, see [Architecture Design](docs/ARCHITECTURE.md). For new BAR0 registers (`0x54 SYM_CTRL`, `0x58 DDR_JOUT_BASE`) and 32K upper-triangle / off-diagonal scheduling, see [Software Communication Protocol](docs/PROTOCOL.md).*

---

## 4. End-to-End Flow: From Project Creation to On-Board Execution

### 4.1 Prerequisites

- **FPGA Toolchain**: AMD/Xilinx **Vivado 2024.2** ($\ge 16\text{ GB}$ host RAM recommended; scripts default to `-jobs 1`).
- **Host OS & Driver**: Windows 10/11 x64 with Xilinx XDMA Windows driver (`XDMA.sys 2017.4` or newer).
- **Host Compiler**: Built-in Windows .NET Framework 4.x (`%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe`), no Visual Studio required.
- **Offline Verification & Plotting (Optional)**: `iverilog`/`vvp` (for unmodified full-RTL simulation `sim/tb_grape_v4_full.v`), `g++` (C++17, for `verif/verify_v4_rtl2c_nba.cpp`), and Python 3.9+ (`numpy`, `matplotlib`).

---

### 4.2 Creating the Vivado Project & Building the Bitstream

v4.0 provides `scripts/create_project.tcl` and `scripts/build.tcl` with three profiles via `-tclargs`:

| Profile (`-tclargs`) | Pipelines × Mode | Compute Clock | Equiv. Peak (38 ops/pair) | Intended Use |
| :--- | :--- | :--- | :--- | :--- |
| **`V4_SAFE` (Default)** | **64 × Dual-Acc** | **300 MHz** | **38.40 Gpps / 1,459.2 GFLOPS** | Default silicon-verified build (70.84% LUT, 80.87% DSP, 0 DRC) |
| **`V4_FAST`** | 64 × Dual-Acc | 333 MHz | 42.67 Gpps / 1,621.3 GFLOPS | High-frequency exploration (closure not guaranteed on `-1`) |
| **`V4_OPT`** | 72 × Dual-Acc | 300 MHz | 43.20 Gpps / 1,641.6 GFLOPS | Experimental max-pipe profile (high routing pressure) |

```powershell
# Option A: Create the Vivado project only
D:\Xilinx\Vivado\2024.2\bin\vivado.bat -mode batch -source scripts\create_project.tcl -tclargs V4_SAFE

# Option B: One-step project creation, synthesis, implementation, and bitstream export
D:\Xilinx\Vivado\2024.2\bin\vivado.bat -mode batch -source scripts\build.tcl -tclargs V4_SAFE
```

**Helper Maintenance Scripts**: `scripts\rebuild.tcl` (incremental rebuild using `V4_SAFE` + `AltSpreadLogic_high`), `scripts\resume_impl.tcl` (resume implementation), `scripts\polish_wns_and_bitgen.tcl` (in-place post-route phys-opt and bitgen), and `scripts\fix_drc_and_bitgen.tcl` (standalone DRC + bitgen).

---

### 4.3 Flashing the Bitstream & PCIe Re-Enumeration

> Prebuilt default `V4_SAFE` (64 dual-acc pipes @ 300 MHz) bitstreams are included at `bitstreams/grape_pcie_top.bit` (JTAG) and `bitstreams/grape_pcie_top.bin` (QSPI Flash). If you do not need to modify the RTL, you can skip §4.2 and flash directly.

1. Seat the JingNengGuan XCKU5PMini in a PCIe slot, connect the JTAG cable, and verify auxiliary power.
2. Flash over JTAG:
   ```powershell
   D:\Xilinx\Vivado\2024.2\bin\vivado.bat -mode batch -source scripts\program.tcl
   ```
3. **Re-enumerate PCIe**: Perform a **warm Restart (do not power off)** of Windows, or try `pnputil /scan-devices` in an elevated PowerShell, and confirm the Xilinx XDMA device in Device Manager.

---

### 4.4 Offline RTL / RTL2C Verification & Board Self-Test

#### (1) Offline Full-RTL & C++17 RTL2C Verification (Optional)

```powershell
# 1. C++17 upper-triangle dual-accumulation verification
g++ -O3 -std=c++17 verif\verify_v4_rtl2c_nba.cpp -o verif\verify_v4_rtl2c_nba.exe
verif\verify_v4_rtl2c_nba.exe

# 2. Unmodified full-RTL simulation via Icarus Verilog (with DSP48E2/URAM288 models)
iverilog -g2012 -I rtl -o sim\tb_v4.vvp verif\unisims_sim_models.v rtl\grape_add64_dsp.v rtl\grape_dsp_pipe.v rtl\grape_pipe_pair.v rtl\grape_j_reduce_tree.v rtl\grape_j_acc_uram.v rtl\grape_pipe_array.v rtl\grape_axi_dma.v rtl\grape_top.v sim\tb_grape_v4_full.v
vvp sim\tb_v4.vvp
```

#### (2) Lightweight Board Self-Test (`GrapeHost.exe`)

```powershell
powershell -ExecutionPolicy Bypass -File sw\GrapeHost\build_sw.ps1
sw\GrapeHost\GrapeHost.exe 16384
```

Expected output includes `ID=0x47525035`, `VER=0x00040000`, `64 pipes x 1-way VMP @ 300 MHz (Profile 41)`, `DMA Checksum: EXACT MATCH`, and `PHYSICS CHECK: PASS`.

---

### 4.5 Host Simulation Suite (`GrapeSim.exe`)

`GrapeSim.cs` auto-detects `VER=0x00040000` and enables 32K-tile upper-triangle / off-diagonal Newton's 3rd law scheduling (while remaining backward-compatible with v3/v2/v1):

```powershell
# 1. Build host engine
powershell -ExecutionPolicy Bypass -File sw\GrapeHost\build_sim.ps1

# 2. Accuracy verification & multi-scale throughput benchmarks
sw\GrapeHost\GrapeSim.exe --verify --benchmark 16384
sw\GrapeHost\GrapeSim.exe --benchmark 65536
sw\GrapeHost\GrapeSim.exe --benchmark 131072
sw\GrapeHost\GrapeSim.exe --benchmark 262144

# 3. 4K pilot (30,001 steps, ~45 s) & 64K ultra-long collapse
sw\GrapeHost\GrapeSim.exe --config configs\collapse_4k_fast.ini
sw\GrapeHost\GrapeSim.exe --config configs\collapse_64k_ultra.ini --override simulation.t_end=600.0

# 4. Atomic checkpoint restart or CPU FP64 comparison
sw\GrapeHost\GrapeSim.exe --restart out\collapse_64k_ultra\collapse64k_latest.bin
sw\GrapeHost\GrapeSim.exe --config configs\collapse_4k_fast.ini --backend cpu

# 5. One-click benchmark + production + diagnostic plotting pipeline
powershell -ExecutionPolicy Bypass -File scripts\run_pilot_production.ps1 -Config configs\collapse_64k_ultra.ini
```

---

## 5. Repository Layout & Documentation Index

```text
XCKU5PMini-GRAPE-v4.0/
├── README.md                                          # English README (this file)
├── README_CN.md                                       # Chinese README
├── LICENSE                                            # MIT License
├── bd/                                                # Vivado Block Design script (grape_bd.tcl)
├── bitstreams/                                        # Prebuilt V4_SAFE (64p @ 300 MHz) bitstreams (.bit / .bin)
├── configs/                                           # GrapeSim INI presets (4K / 8K / 64K / 128K)
├── constrs/                                           # Pinout, timing & floorplan constraints
├── docs/
│   ├── ARCHITECTURE.md                                # Hardware architecture, math & error-structure spec (EN)
│   ├── ARCHITECTURE_CN.md                             # Hardware architecture, math & error-structure spec (CN)
│   ├── PROTOCOL.md                                    # Host-FPGA communication & dual-acc protocol (EN)
│   ├── PROTOCOL_CN.md                                 # Host-FPGA communication & dual-acc protocol (CN)
│   ├── XCKU5PMini_GRAPE_RTL2C_CycleSim_Guide.md       # RTL2C cycle-accurate simulation guide
│   ├── XCKU5PMini_GRAPE_v4.0_Technical_Report_EN.pdf  # Complete technical report (EN)
│   ├── XCKU5PMini_GRAPE_v4.0_Technical_Report_CN.pdf  # Complete technical report (CN)
│   └── images/
│       ├── IMG_20261121_165633.jpg                    # JingNengGuan XCKU5PMini header photo
│       ├── IMG_20261121_165128.jpg                    # JingNengGuan XCKU5PMini full board photo
│       └── IMG_20261128_181800.jpg                    # XCKU5P package & onboard DDR4 close-up
├── rtl/                                               # Verilog RTL (dual-path pipe, 252-DSP tree, 32-URAM j_acc, DMA, top)
├── scripts/                                           # Vivado build/polish/program TCL, LUT generator & batch scripts
├── sim/                                               # Verilog testbenches (tb_grape_top.v / tb_grape_v4_full.v)
├── sw/
│   ├── GrapeHost/                                     # C# host tools (GrapeHost.cs / GrapeSim.cs) & build scripts
│   └── grape_golden.py                                # Python golden reference model
└── verif/                                             # C++17 RTL2C verifiers & UNISIMS behavioral models
```

---

## 6. License & Credits

This project is released under the [MIT License](LICENSE).

Conceived and supervised by **Resbi**; planned and implemented by **Gemini Neon**; reviewed and debugged with contributions from **Claude Sonnet 5.5**.
