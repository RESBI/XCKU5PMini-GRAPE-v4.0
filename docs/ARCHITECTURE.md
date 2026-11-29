# XCKU5PMini-GRAPE-v4.0 Hardware Architecture & Microarchitecture Specification

This document provides a reference-grade hardware specification for **XCKU5PMini-GRAPE-v4.0** on the **Jingnengguan (精能冠) XCKU5PMini** (`xcku5p-ffvb676-1-e`), detailing its Newton's Third Law symmetric dual-path microarchitecture, fixed-point numerical pipeline, 252-DSP two-level reduction tree, 32-URAM `j` accumulator with 3-tap RAW forwarding, 11-state master FSM, and Vivado 2024.2 physical closure results.

> For the formal error-structure proof, 64K long-term energy-drift and negative-heat-capacity reconvergence analysis, and 4 bit-exact RTL numerical experiments, see [`XCKU5PMini_GRAPE_v4.0_Technical_Report_EN.pdf`](XCKU5PMini_GRAPE_v4.0_Technical_Report_EN.pdf). For the bit-exact C++17 offline reference simulator, see [`XCKU5PMini_GRAPE_RTL2C_CycleSim_Guide.md`](XCKU5PMini_GRAPE_RTL2C_CycleSim_Guide.md).

---

## 1. Architectural Evolution & Newton's Third Law Formulation

In direct-summation astrophysical $N$-body simulations, the Plummer-softened gravitational acceleration and potential on particle $i$ are defined as:

$$
\mathbf{a}_i = G \sum_{j=0}^{N-1} m_j \frac{\mathbf{r}_j - \mathbf{r}_i}{\left(|\mathbf{r}_j - \mathbf{r}_i|^2 + \epsilon^2\right)^{3/2}}, \qquad \phi_i = -G \sum_{j=0}^{N-1} \frac{m_j}{\left(|\mathbf{r}_j - \mathbf{r}_i|^2 + \epsilon^2\right)^{1/2}}
$$

Conventional unidirectional GRAPE pipelines—including [v1.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v1.0) and [v3.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v3.0) of this project—evaluate only the $j \to i$ interaction per cycle across all $N^2$ ordered pairs, computing the expensive $r^{-3/2}$ geometry factor twice for every unordered pair.

**v4.0 natively implements Newton's Third Law in hardware via a symmetric dual-path pipeline**. For each unordered pair $(i, j)$, the softened geometric kernel $\mathbf{g}_{ij} = (\mathbf{r}_j - \mathbf{r}_i)\left(|\mathbf{r}_j - \mathbf{r}_i|^2 + \epsilon^2\right)^{-3/2}$ is evaluated once, then simultaneously weighted by $m_j$ and $m_i$ and accumulated into both the forward `i` path and the reaction `j` path:

$$
\Delta \mathbf{a}_{ij} = m_j \mathbf{g}_{ij}, \qquad \Delta \mathbf{a}_{ji} = -m_i \mathbf{g}_{ij}, \qquad \Delta \phi_{ij} = -m_j r_{\text{eff}}^{-1}, \qquad \Delta \phi_{ji} = -m_i r_{\text{eff}}^{-1}
$$

By evaluating only the upper-triangular pairs $i < j$ (naturally masking out $i = j$ self-interactions), v4.0 doubles effective pairwise throughput ($2\times$ interactions/cycle) at the same 300 MHz clock frequency and 64-pipe array width:

| Dimension | v1.0 | v3.0 | v4.0 (`V4_SAFE` Default) |
| :--- | :---: | :---: | :---: |
| **Pipelines / Clock** | 16 pipes (×4 VMP) @ 250 MHz | 64 pipes (1-VMP) @ 300 MHz | **64 pipes (Dual-Path) @ 300 MHz** |
| **DSP Footprint / Per-Pipe DSP** | 400 DSP / 25 DSP | 1,024 DSP / 16 DSP | **1,475 DSP (80.87%) / 19 DSP + 252 Reduction-Tree DSP** |
| **Symmetry Model** | Unidirectional $N^2$ | Unidirectional $N^2$ | **Hardware Dual-Path $(i, j)$, $2\times$ effective throughput** |
| **Peak Equivalent Throughput** | 4.00 Gpps (152 GFLOPS) | 19.20 Gpps (729.6 GFLOPS) | **38.40 Gpps (1,459.2 GFLOPS)** |
| **On-Chip `j` Memory** | 16K × 128b (BRAM) | 32K × 128b (16 URAM288) | **32K × 128b `j_buf` (16 URAM) + 32K × 256b `j_acc` (32 URAM)** |
| **Max Particles per Tile** | 16,384 | 32,768 | **32,768** (multi-tile scalable to $N \ge 256\text{K}$) |

### 1.1 Compile-Time Profiles (`rtl/grape_config.vh`)

| Profile Macro | `PROFILE_ID` | Array Geometry | Target Clock | Peak Equivalent Rate | Notes |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `GRAPE_PROFILE_V4_SAFE` (Default) | `41` | 8 Clusters × 8 Pipes = 64 | 300.0 MHz | 38.40 Gpps (1,459.2 GFLOPS) | Default release build; matches prebuilt bitstream |
| `GRAPE_PROFILE_V4_FAST` | `42` | 8 Clusters × 8 Pipes = 64 | 333.333 MHz | 42.67 Gpps (1,621.3 GFLOPS) | Exploratory high-clock profile |
| `GRAPE_PROFILE_V4_OPT` | `40` | 9 Clusters × 8 Pipes = 72 | 300.0 MHz | 43.20 Gpps (1,641.6 GFLOPS) | Exploratory 72-pipe build (1,656 DSPs, high congestion) |

---

## 2. Top-Level System Architecture & Dataflow

`grape_pcie_top` integrates the Xilinx XDMA IP core (PCIe Gen3 ×4), 1 GB DDR4 MIG, full-duplex 128-bit AXI4 DMA engine (`grape_axi_dma`), 32K×128-bit `j_buf`, 8×8 clustered dual-path pipeline array (`grape_pipe_array`), 252-DSP two-level reduction tree (`grape_j_reduce_tree`), and 32-URAM `j_acc` accumulator (`grape_j_acc_uram`) in a single **300 MHz** `ui_clk` synchronous domain, eliminating clock-domain crossing latency on the compute datapath.

```mermaid
graph TB
    subgraph Host["Host PC (Windows 11 + XDMA Driver)"]
        SW["GrapeSim / GrapeHost (.NET)"]
    end

    subgraph PCIeDDR["PCIe Gen3 x4 & 1 GB DDR4 (300 MHz ui_clk)"]
        XDMA["XDMA IP Core<br/>BAR0 AXI-Lite CSR (1 MB)<br/>M_AXI 128-bit DMA"]
        DDR["DDR4 MIG (1 GB)<br/>j_in / i_in / i_out / j_out"]
    end

    subgraph Core["grape_top (300 MHz Synchronous Core)"]
        CSR["BAR0 CSR Bank<br/>0x00..0x58 + Param Validator"]
        FSM["11-State Master FSM<br/>ST_IDLE .. ST_PAD_I0"]
        DMA["grape_axi_dma<br/>128-bit Full-Duplex 64-Beat Burst<br/>Live XOR-16 Checksum"]
        JBUF["j_buf (16x URAM288)<br/>32K x 128-bit (512 KB)<br/>3-Cycle Pipelined Read"]

        subgraph Array["grape_pipe_array (8 Clusters x 8 Pipes = 64 Pipes)"]
            PIPE["64x grape_dsp_pipe<br/>19-Stage Dual-Path (19 DSP/pipe)<br/>32x Shared RAMB18E2 LUTs<br/>Forward i_acc (4 DSP/pipe) + Shadow Bank"]
            RTREE["grape_j_reduce_tree<br/>252x grape_add64_dsp (ONE48+CARRY8)<br/>Level-1 (8x7x4) + Level-2 (7x4)<br/>12-Cycle Pipelined Reduction"]
        end

        JACC["grape_j_acc_uram (32x URAM288)<br/>32K x 256-bit (1 MB), CH=2<br/>s0 0-LUT Addr Reg + Internal OREG<br/>3-Tap (d=1,2,3) RAW Forwarding"]
    end

    SW <-->|PCIe Gen3 x4| XDMA
    XDMA -->|AXI-Lite| CSR
    XDMA <-->|M_AXI| DDR
    CSR <--> FSM
    FSM --> DMA
    DMA <-->|M_AXI 128b| DDR
    DMA -->|ST_LOAD_J| JBUF
    DMA -->|ST_LOAD_I0 / Prefetch| PIPE
    JBUF -->|1x j/cycle Broadcast| PIPE
    PIPE -->|i_out 32B/particle| DMA
    PIPE -->|64x 256b Reaction Deltas| RTREE
    RTREE -->|1x 256b/cycle| JACC
    JACC -->|ST_WB_JACC 32B/particle| DMA
```

### 2.1 Zero-Bubble Double-Buffered Batch Scheduling

Each `grape_dsp_pipe` maintains three register banks for `i` particles:
- **Active Bank**: Holds the current batch's $(x_i, y_i, z_i, m_{i,18}, \text{idx}_i, \text{en}_i)$ while streaming through all $N_J$ `j` particles.
- **Shadow Bank**: Filled in the background by the read DMA during `ST_STREAM_RUN` with the next batch of up to 64 `i` particles.
- **Output Snapshot (`out_snap_*`)**: Atomically latches all 64 forward 256-bit `i_acc` sums on the final `j` beat (`arr_j_last` at S19), allowing the background write DMA to drain `i_out` to `DDR_OUT_BASE` while `arr_i_bank_swap` immediately starts the next batch.

This overlaps **prefetching batch $k+1$ + computing batch $k$ + writing back batch $k-1$**, eliminating inter-batch bubbles.

---

## 3. Numerical Format & 19-Stage Dual-Path Pipeline (`rtl/grape_dsp_pipe.v`)

### 3.1 Pure Power-of-Two Global Quantization

At each timestep, the host scans $R_{\max} = \max_k(|x_k|, |y_k|, |z_k|)$ and $m_{\max} = \max_k m_k$, selecting a power-of-two scale exponent $S_{\text{shift}} \in [0, 63]$ such that $2^{S_{\text{shift}}} \ge 1.05\,R_{\max}$:

$$
X_{\text{fix},k} = \left\lfloor x_k \cdot 2^{29 - S_{\text{shift}}} + 0.5 \right\rfloor \in \left[-2^{30}, 2^{30}\right], \qquad \epsilon_{\text{fix}} = \left\lfloor \epsilon \cdot 2^{29 - S_{\text{shift}}} + 0.5 \right\rfloor
$$

$$
m_{18,k} = \left\lfloor \frac{m_k}{m_{\max}} \cdot (2^{17} - 1) + 0.5 \right\rfloor \in [0, 131071]
$$

Key properties:
- Restricting coordinates to $[-2^{30}, 2^{30}]$ guarantees that every 32-bit signed difference $\Delta x_{ij} = X_j - X_i$ stays strictly within $[-2^{31}, 2^{31}-1]$ without overflow.
- 18-bit mass representation (17-bit unsigned value with MSB tied to `0` for the signed `DSP48E2` `B` port) supports a $131{,}071:1$ mass dynamic range.

### 3.2 Block-Exponent Normalization & Even-Exponent Split (S1–S6)

To map 32-bit coordinate deltas onto the $27 \times 18$ `DSP48E2` multipliers while avoiding irrational $\sqrt{2}$ factors:

1. **Shared Block-Exponent Normalization (S1–S2)**: Bitwise-OR $(|\Delta x|, |\Delta y|, |\Delta z|, \epsilon_{\text{fix}})$ and locate the leading-one bit position $\text{msb}$ via a 32-bit LOD, choosing an even shared right shift:

$$
s_h = 2 \cdot \min\!\left(7,\; \max\!\left(0,\; \left\lfloor \frac{\text{msb} - 15}{2} \right\rfloor\right)\right) \in \{0, 2, 4, 6, 8, 10, 12, 14\}
$$

All four terms are arithmetically right-shifted by $s_h$ to yield 18-bit signed normalized displacements $(n_x, n_y, n_z)$ and a 17-bit unsigned softening length $n_\epsilon$.

2. **3-DSP48E2 Cascaded Sum-of-Squares & Even-Exponent Split (S3–S6)**: Three `DSP48E2` blocks chained via dedicated `PCOUT -> PCIN` paths compute the 36-bit softened squared distance:

$$
R_{\text{sh}}^2 = n_x^2 + n_y^2 + n_z^2 + n_\epsilon^2
$$

A 36-bit LOD extracts $e_r = \lfloor \log_2 R_{\text{sh}}^2 \rfloor$ and splits it into an even half-exponent $e_{\text{half}} = \lfloor e_r / 2 \rfloor$ and normalized mantissa $u \in [1.0, 4.0)$:

$$
R_{\text{sh}}^2 = u \cdot 2^{2 e_{\text{half}}}, \qquad \left(R_{\text{fix}}^2\right)^{-3/2} = u^{-3/2} \cdot 2^{-3 e_{\text{half}} - 3 s_h}, \qquad \left(R_{\text{fix}}^2\right)^{-1/2} = u^{-1/2} \cdot 2^{-e_{\text{half}} - s_h}
$$

Because both exponents are pure powers of two, no $\sqrt{2}$ correction multiplier is required.

### 3.3 2:1 Shared BRAM 256-Segment Minimax Chebyshev Interpolation (S7–S9)

The top 8 bits of $u \in [1.0, 4.0)$ index a 256-entry table ($\text{idx} \in [0, 127]$ for $[1,2)$ and $[128, 255]$ for $[2,4)$), while the lower 10 bits form the intra-segment offset $\delta \in [0, 1023]$.

Each pair of adjacent pipelines (`grape_pipe_pair`) shares one true dual-port `RAMB18E2` (`DOA_REG = 1`, `DOB_REG = 1`; 32 `RAMB18E2` across all 64 pipes), storing 34-bit minimax linear Chebyshev coefficients $(c_0, c_1)$ for both $u^{-3/2}$ and $u^{-1/2}$. At S9, two `DSP48E2` blocks evaluate fused multiply-subtract with rounding:

$$
p_f = \left\lfloor \frac{(c_{0,f} \ll 10) + 511 - c_{1,f} \cdot \delta}{2^{10}} \right\rfloor, \qquad p_\phi = \left\lfloor \frac{(c_{0,\phi} \ll 10) + 511 - c_{1,\phi} \cdot \delta}{2^{10}} \right\rfloor
$$

Across the full interval $u \in [1, 4)$, relative interpolation error stays below $1.5 \times 10^{-5}$ (~16 bits of effective accuracy, roughly two orders of magnitude higher than GRAPE-5's $\sim 10^{-3}$).

### 3.4 Complete 19-Stage Dual-Path Pipeline Breakdown (19 DSP48E2 / Pipe)

| Stage | Function / Logic | DSPs | Key Signals & Precision Details |
| :--- | :--- | :---: | :--- |
| **S1** | 32-bit delta & abs | 0 | $\Delta x = x_j - x_i$ (32b signed); pipelines $m_{i,18}, m_{j,18}, \text{idx}_i, \text{idx}_j$ |
| **S2** | LOD32 block-exponent shift | 0 | Shared even shift $s_h \in \{0,2,\dots,14\}$; outputs 18b $(n_x,n_y,n_z)$ & 17b $n_\epsilon$ |
| **S3** | Sum-of-squares DSP #1 | 1 | `DSP48E2`: $P_1 = n_x^2 + n_\epsilon^2$ (`PCOUT`) |
| **S4** | Sum-of-squares DSP #2 | 1 | `DSP48E2`: $P_2 = P_1 + n_y^2$ (`PCIN -> PCOUT`) |
| **S5** | Sum-of-squares DSP #3 | 1 | `DSP48E2`: $R_{\text{sh}}^2 = P_2 + n_z^2$ (36-bit unsigned) |
| **S6** | LOD36 even-exponent split | 0 | Extracts $e_{\text{half}} \in [0,17]$, 8-bit LUT `idx`, 10-bit offset $\delta$ |
| **S7** | Shared `RAMB18E2` read | 0 | 2:1 shared true dual-port BRAM lookup for $(c_0, c_1)$ |
| **S8** | BRAM internal `OREG` | 0 | Absorbs BRAM output delay for 300 MHz timing closure |
| **S9** | Fused Chebyshev interpolation | 2 | 2× `DSP48E2` computing 18-bit $p_f(u)$ and $p_\phi(u)$ |
| **S10_i** | Forward mass weighting (`i`) | 2 | 2× `DSP48E2`: $s_{18,i} = (p_f \cdot m_{j,18}) \gg 17$, $p_{18,i} = (p_\phi \cdot m_{j,18}) \gg 17$ |
| **S10_j** | Reaction mass weighting (`j`) | 2 | 2× `DSP48E2`: $s_{18,j} = (p_f \cdot m_{i,18}) \gg 17$, $p_{18,j} = (p_\phi \cdot m_{i,18}) \gg 17$ |
| **S11_i** | Forward force vector (`i`) | 3 | 3× `DSP48E2`: $\mathbf{f}_{ij}^{(24)} = \lfloor \mathbf{n}_{ij} \cdot s_{18,i} / 2^{12} \rfloor$ |
| **S11a_j** | Reaction positive multiply (`j`, Patch 4) | 3 | 3× `DSP48E2` (with `MREG`): pure positive $\mathbf{p}_{ji} = \mathbf{n}_{ij} \cdot s_{18,j}$, slice `[35:12]` |
| **S11b_j** | Post-truncation negate + upper-tri gate | 0 | $\mathbf{f}_{ji}^{(24)} = -\lfloor \mathbf{n}_{ij} \cdot s_{18,j} / 2^{12} \rfloor$; masks both paths to zero if `sym_diag_en=1` and $j \le i$ |
| **S12** | 9-bit saturating barrel shifters | 0 | $f_{\text{sh}} = 79 + S_{\text{shift}} - 2 s_h - 3 e_{\text{half}}$, $p_{\text{sh}} = 44 + S_{\text{shift}} - s_h - e_{\text{half}}$; exact $2^{67}$ / $2^{44}$ scaling |
| **S13–S19 (`i`)** | Forward 64-bit hybrid accumulator | 4 | 4× `DSP48E2` 48b accum (`P <= (first?0:P)+C`) + 16b `CARRY8`; latches into `out_snap_*` |
| **S13–S19 (`j`)** | Reaction delta handoff | 0 | Feeds 4×64-bit $(\Delta \mathbf{f}_{ji}, \Delta \phi_{ji})$ + `(j_valid, j_idx)` into `grape_j_reduce_tree` |

> **Critical Design Note (Patch 4 — Post-Truncation Negation)**:
> Under two's-complement arithmetic right shift, $\lfloor (-A)/2^{12} \rfloor = -\lceil A/2^{12} \rceil \neq -\lfloor A/2^{12} \rfloor$. Negating $\mathbf{n}_{ij}$ before truncation introduces a systematic $-1\text{ ULP}$ bias whenever $A$ is not divisible by $2^{12}$, breaking linear momentum conservation. By executing an identical positive multiply and `[35:12]` slice in **S11a_j** followed by exact two's-complement negation in **S11b_j**, equal-mass pairs satisfy **bit-exact $\mathbf{f}_{ij} + \mathbf{f}_{ji} \equiv \mathbf{0}$** (0 ULP net momentum error; measured $|\Delta \mathbf{P}| \approx 2.6 \times 10^{-14}$).

### 3.5 Diagonal Upper-Triangle Gating (`sym_diag_en`)

On diagonal tiles (`SYM_CTRL[1] = 1`, where tiles $I$ and $J$ contain the same particles), S11b compares `j_idx` against each pipe's `i_idx`:
- If `i_en == 0` (unused tail-batch lane) or (`sym_diag_en == 1` and `j_idx <= i_idx`), both forward and reaction deltas are forced to zero.
- Only strictly upper-triangular pairs ($j > i$) contribute, preventing self-force ($i=j$) and double-counting without altering sequential `j_buf` streaming.

---

## 4. 252-DSP Two-Level Reduction Tree (`rtl/grape_j_reduce_tree.v`)

Every clock cycle, all 64 pipes simultaneously compute reaction forces from 64 distinct `i` particles onto the **same `j` particle**. These 64 × 256-bit deltas must be reduced into a single 256-bit update per cycle before entering `j_acc`:

$$
\Delta \mathbf{F}_j^{(\text{batch})} = \sum_{p=0}^{63} \Delta \mathbf{f}_{j, i_p}, \qquad \Delta \Phi_j^{(\text{batch})} = \sum_{p=0}^{63} \Delta \phi_{j, i_p}
$$

A fabric-only 63-node × 256-bit adder tree would require ~16,128 LUTs and 2,016 `CARRY8` chains, causing severe routing congestion on XCKU5P. Instead, v4.0 builds the tree from **`grape_add64_dsp`**, a 2-cycle hybrid 64-bit adder:
- **Lower 48 bits**: `DSP48E2` in `USE_MULT = "NONE"`, `USE_SIMD = "ONE48"` mode, exporting `CARRYOUT[3]`.
- **Upper 16 bits**: 2× `CARRY8` chain merging the carry-out, with an exact **2-cycle latency**.

The 63 reduction nodes (252 `grape_add64_dsp` instances total) are partitioned into two levels:
- **Level-1 (Intra-Cluster 8→1)**: 7 nodes × 4 components = 28 DSPs per cluster × 8 clusters = **224 DSPs**, 3 binary levels = **6 cycles**.
- **Level-2 (Inter-Cluster 8→1)**: 7 nodes × 4 components = **28 DSPs**, 3 binary levels = **6 cycles**.
- **Total Latency & Savings**: Exact **12-cycle** pipelined latency at **1 update/cycle** throughput, saving **13,738 LUTs and 1,868 `CARRY8`** versus a pure-LUT tree.

---

## 5. 32-URAM `j_acc` Accumulator & 3-Tap RAW Forwarding (`rtl/grape_j_acc_uram.v`)

`grape_j_acc_uram` performs streaming **Read-Modify-Write (RMW)** accumulation across up to 32,768 `j` particles using **32 `URAM288` blocks** (4 components × 8 URAMs = 1 MB, `32K × 256-bit` simple dual-port).

### 5.1 Patch 5 Physical Timing Closure

To close the `-0.113 ns` worst-case URAM address path observed in Patch 4 at 300 MHz, Patch 5 applies two structural fixes:
1. **Dedicated `s0` 0-LUT Address Register (`uram_raddr_s0`, `max_fanout = 16`)**: Isolates the `rd_en ? rd_addr : upd_addr` mux from the URAM address pins.
2. **`(* ram_style = "ultra", cascade_height = 2 *)` + Internal `OREG`**: Splits the default 4-deep URAM address cascade into 2-deep pairs (saving ~`0.45 ns` of `CAS_OUT -> CAS_IN` delay) and enables the URAM internal output register (`r_*_s2 <= r_*_s1`), keeping utilization at exactly 32 `URAM288` blocks with a deterministic **3-cycle read latency (`s0 -> s1 -> s2`)**.

### 5.2 3-Tap RAW (Read-After-Write) Hazard Forwarding

When $N_J$ is small (e.g., $N_J \in \{1, 2, 3\}$ during self-tests) or consecutive batch boundaries target the same `j` address within 1–3 cycles, the read at `s0` precedes the writeback at `s3`. `grape_j_acc_uram` resolves distance $d = 1, 2, 3$ hazards via a 3-tap bypass mux at `s2` with strict newest-first priority: `we_s3` ($d=1$) > `we_s4` ($d=2$) > `we_s5` ($d=3$) > `r_*_s2` (URAM `OREG`):

```mermaid
gantt
    title grape_j_acc_uram 6-Stage RMW Pipeline & 3-Tap Forwarding (Clock Cycles)
    dateFormat X
    axisFormat %s

    section Update A (addr=k)
    s0 Addr Reg (uram_raddr_s0)     :a0, 0, 1
    s1 URAM Array Read (r_*_s1)     :a1, 1, 2
    s2 Internal OREG + Bypass Mux   :a2, 2, 3
    s3 64b Add & Write URAM (we_s3) :a3, 3, 4
    s4 Forward Reg (we_s4, d=2)     :a4, 4, 5
    s5 Forward Reg (we_s5, d=3)     :a5, 5, 6

    section Update B (same addr=k, d=1)
    s0 Addr Reg                     :b0, 1, 2
    s1 URAM Read (stale)            :b1, 2, 3
    s2 hit_s3 -> Forward w_*_s3     :crit, b2, 3, 4
    s3 Correct Accum & Write URAM   :b3, 4, 5
```

This guarantees full 1-update/cycle RMW throughput with zero stalls even for $N_J = 1$.

---

## 6. 11-State Master FSM & Multi-Tile Scheduling (`rtl/grape_top.v`)

| State ID | Name | Role & Transitions |
| :---: | :--- | :--- |
| `0` | `ST_IDLE` | Waits for `CTRL[0]=1`; validates parameters (sets `ERR_CODE=1` on failure); clears cycle counter and transitions to `ST_LOAD_J` |
| `1` | `ST_LOAD_J` | Reads $N_J$ `j` particles from `DDR_J_BASE` into `j_buf`; when `r_sym_en=1`, **simultaneously clears** `j_acc[0..N_J-1]` in parallel; transitions to `ST_LOAD_I0` |
| `2` | `ST_LOAD_I0` | Loads the first `i` batch (up to 64 particles) into the shadow bank; transitions to `ST_PAD_I0` if batch size $< 64$, else `ST_PRIME_J` |
| `3` | `ST_PRIME_J` | Issues `arr_i_bank_swap`, primes the 3-cycle `j_buf` read pipeline, starts next-batch `i` prefetch, and enters `ST_STREAM_RUN` |
| `4` | `ST_STREAM_RUN` | Broadcasts `j_buf[0..N_J-1]` at 1 particle/cycle across all 64 pipes while overlapping previous `i_out` writeback and next `i` prefetch; transitions to `ST_WAIT_NEXT` or `ST_FINAL_WB` |
| `5` | `ST_WAIT_NEXT` | Synchronizes next `i` prefetch and prior `i_out` writeback completion, swaps banks, and returns to `ST_STREAM_RUN` |
| `6` | `ST_FINAL_WB` | Waits for final batch `out_snap_done` and writes its `i_out` to `DDR_OUT_BASE`; transitions to `ST_DRAIN_JACC` if `r_sym_en=1`, else sets `DONE=1` and returns to `ST_IDLE` |
| `7` | `ST_ABORT_WT` | Handles `CTRL[1]=1` abort by draining in-flight AXI4 DMA bursts cleanly before returning to `ST_IDLE` |
| `8` | `ST_DRAIN_JACC` | Symmetric mode only: drains the final reaction update through the 12-cycle `grape_j_reduce_tree` and 3-cycle `j_acc` RMW pipeline |
| `9` | `ST_WB_JACC` | Symmetric mode only: streams $N_J \times 32\text{ B}$ from `j_acc[0..N_J-1]` (3-cycle registered read) to `DDR_JOUT_BASE` via write DMA and updates the XOR-16 checksum; sets `DONE=1` and returns to `ST_IDLE` |
| `10` | `ST_PAD_I0` | Clears `i_en=0` on unused lanes of partial tail batches ($N_I \bmod 64 \neq 0$ or $N_I < 64$) so stale lanes never inject spurious forces into `j_acc` |

### 6.1 32K Upper-Triangular Multi-Tile Scheduling

For $N > 32{,}768$, the host partitions the system into $B = \lceil N / 32768 \rceil$ tiles of up to 32,768 particles and dispatches only the $B(B+1)/2$ upper-triangular tile pairs ($0 \le b_i \le b_j < B$):
- **Diagonal tiles ($b_i = b_j$)**: `SYM_CTRL = 0x3` (`sym_en=1, sym_diag=1`); host aliases `DDR_J_BASE = DDR_I_BASE` to eliminate a redundant H2C DMA copy.
- **Off-diagonal tiles ($b_i < b_j$)**: `SYM_CTRL = 0x1` (`sym_en=1, sym_diag=0`); one pass produces both `i_out` (forces on $b_i$ from $b_j$) and `j_out` (reaction forces on $b_j$ from $b_i$).

For $N = 65{,}536$ ($B = 2$), only **3 FPGA launches** (2 diagonal + 1 off-diagonal) are required, cutting hardware compute cycles exactly in half compared to v3.0.

---

## 7. Vivado 2024.2 Physical Implementation & Timing Closure

Default release build (`V4_SAFE`: 64 dual-path pipes @ 300 MHz, Vivado 2024.2 `Performance_ExtraTimingOpt` + `PostRoutePhysOpt`) on `xcku5p-ffvb676-1-e`:

### 7.1 Resource Utilization

| Resource | Used | Available | Utilization | Primary Consumers |
| :--- | ---: | ---: | ---: | :--- |
| **CLB LUTs** | 153,691 | 216,960 | 70.84% | 64-pipe control & barrel shifters + XDMA/MIG |
| **CLB Registers (FF)** | 189,056 | 433,920 | 43.57% | 19-stage pipeline + reduction tree + 3-tap forwarding |
| **CARRY8** | 3,826 | 27,120 | 14.11% | `grape_add64_dsp` upper 16b + pipe add/sub |
| **DSP48E2** | 1,475 | 1,824 | **80.87%** | 64×19 = 1,216 pipe DSPs + 252 tree DSPs + 7 misc |
| **Block RAM (36Kb equiv.)** | 139.5 | 480 | 29.06% | 32× `RAMB18E2` shared Chebyshev LUTs + XDMA/MIG FIFOs |
| **UltraRAM (URAM288)** | 48 | 64 | **75.00%** | 16× `j_buf` (512 KB) + 32× `j_acc` (1 MB) |

### 7.2 Patch 3 → Patch 5 Closure Progression & Candid `-0.005 ns` Timing Note

| Iteration | Key Microarchitectural Change | WNS (ns) | TNS (ns) | WHS (ns) | Bottleneck Notes |
| :--- | :--- | :---: | :---: | :---: | :--- |
| Patch 3 | Initial 64-pipe + LUT reduction tree | -0.342 | -18.6 | +0.011 | Reduction-tree fanout & routing congestion |
| Patch 4 | 252-DSP `grape_add64_dsp` + S11a/b post-truncation negate | -0.113 | -4.12 | +0.008 | Shifted to 4-deep URAM address cascade in `j_acc` |
| **Patch 5 (Release)** | `j_acc` `s0` 0-LUT addr reg + `cascade_height = 2` | **-0.005** | **-0.482** | **+0.003** | **0 routing errors, 0 DRC errors** |

Regarding the residual **`WNS = -0.005 ns` (-5 ps)** and **`TNS = -0.482 ns`** (142 / 517,288 endpoints) in the release bitstream:
- **Top-1 Path**: `next_i_offset_reg[0] -> next2_batch_n_reg[8]/R` inside `grape_top` batch-control logic—a low-frequency reset/control path sampled at intervals exceeding 24 clock cycles across batch boundaries, not on the 300 MHz compute datapath.
- **Datapath Margin**: All 19 pipeline stages, the 252-DSP reduction tree, the 32-URAM `j_acc` RMW forwarding loop, and the DDR4/PCIe datapaths meet 300 MHz with positive slack.
- **Hardware Verification**: The release bitstream passes all on-board self-tests and 64K long-term integrations with **0 ULP bit-exact agreement** against the offline C++17 reference simulator.

---

## 8. Error Structure, Energy Drift & `v4.1-sym` Outlook

During the 64K-particle Plummer-sphere integration ($T = 500\text{ NB}$, 102,400 steps; detailed in Sections 5.4–5.5 of the Technical Report):
- **Linear Momentum Conservation**: $|\Delta \mathbf{P}| \approx 2.6 \times 10^{-14}$, owing to Patch 4's bit-exact equal-mass cancellation.
- **Total Energy Drift**: $|\Delta E / E_0| = 2.35 \times 10^{-4}$ at $T = 500\text{ NB}$ (linear slope $+5.01 \times 10^{-7}/\text{NB}$).
- **Root Cause**: Four bit-exact RTL numerical experiments establish that this small secular slope stems from **256-segment Chebyshev interpolation residuals (Term I)** combined with **non-conservative tangential residuals from S10/S11 floor truncation (Term II)**, while the temporary excursion and reconvergence around $t \approx 300\text{–}380\text{ NB}$ is a physical negative-heat-capacity gravitational scattering event confirmed across 6 independent FP64 and RTL runs.
- **`v4.1-sym` Roadmap**: Replacing S10/S11 floor truncation with symmetric rounding (round-to-nearest-even / round-half-away-from-zero) and expanding to a 512-segment LUT can reduce 64K secular energy drift by roughly an order of magnitude without adding DSPs.
