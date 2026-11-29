# XCKU5PMini-GRAPE-v4.0 Software Communication Protocol & Binary Storage Specification

This document specifies the host-to-FPGA communication protocol for **XCKU5PMini-GRAPE-v4.0** over PCIe Gen3 ×4 (Windows XDMA driver + `GrapeHost` / `GrapeSim`), covering XDMA device endpoints, the complete BAR0 CSR map, 1 GB DDR4 memory layout, bit-level particle/force packing and dequantization, symmetric multi-tile handshaking, the live XOR-16 hardware checksum, and the 160-byte dual-CRC32 binary snapshot/checkpoint format.

---

## 1. PCIe XDMA Endpoints & Windows Driver Safety Rules

The FPGA exposes three user-space character device endpoints via the Xilinx XDMA IP core (enumerated under `\\?\pci#ven_10ee&dev_9034...\...` on Windows):

| Endpoint Suffix | Access Method | Hardware Bus | Purpose & Constraints |
| :--- | :--- | :--- | :--- |
| `\user` | `ReadFile` / `WriteFile` (offset = register address) | `M_AXI_LITE` (BAR0, 1 MB) | 32-bit CSR control & status access (`0x00..0x58`) |
| `\h2c_0` | `WriteFile` (offset = DDR4 byte address) | `M_AXI` 128-bit DMA Ch 0 | Host-to-Card transfer of input particle buffers (`i_in`, `j_in`) |
| `\c2h_0` | `ReadFile` (offset = DDR4 byte address) | `M_AXI` 128-bit DMA Ch 0 | Card-to-Host readout of output force/potential buffers (`i_out`, `j_out`) |

> **Windows XDMA Driver Caveat (BSOD `0x3B`)**:
> Issuing oversized or unaligned synchronous DMA transfers to `\h2c_0` / `\c2h_0` on Windows 10/11 can trigger `SYSTEM_SERVICE_EXCEPTION (0x3B)` in older XDMA driver builds. `GrapeHost` and `GrapeSim` enforce:
> 1. **4096-byte (4 KB) alignment** on DMA base addresses and chunked transfers (at most 4 MB per single I/O call, minimum 32-byte alignment);
> 2. Clean shutdown ordering—never closing active handles while an overlapped I/O request or FPGA run is still in flight.

---

## 2. BAR0 Control & Status Register (CSR) Map

All CSRs are **32-bit Little-Endian**, accessed at 4-byte aligned offsets on `\user` (decoded via `addr[7:2]`).

### 2.1 Complete Register Table (`0x00` – `0x58`)

| Offset | Name | Access | Reset Value | Bitfields & Description |
| :---: | :--- | :---: | :---: | :--- |
| `0x00` | `REG_ID` | R | `0x47525035` | Hardware signature, ASCII `"GRP5"` |
| `0x04` | `REG_VER` | R | `0x00040000` | Version register: major `0x0004`, minor `0x0000` (v4.0) |
| `0x08` | `REG_SCRATCH` | R/W | `0x00000000` | 32-bit scratchpad register for PCIe BAR0 link sanity checks |
| `0x0C` | `REG_STATUS` | R | `0x0000000C` | Run status flags & 8-bit error code (see §2.2) |
| `0x10` | `REG_LED` | R/W | `0x00000000` | `bit[0]`: on-board status LED XOR toggle |
| `0x14` | `REG_IRQ` | R/W | `0x00000000` | Write: `bit[0]=1` software test IRQ pulse, `bit[1]` completion IRQ enable (`r_irq_en`); Read: `{30'd0, r_irq_en, r_irq_req}` |
| `0x18` | `REG_UPTIME_MS` | R | `0x00000000` | Millisecond uptime counter since FPGA configuration |
| `0x1C` | `REG_IRQ_CNT` | R | `0x00000000` | Total acknowledged MSI/Legacy interrupts |
| `0x20` | `REG_CTRL` | W1P | `0x00000000` | `bit[0]=1` start tile pulse (`cmd_start_pulse`); `bit[1]=1` abort run pulse (`cmd_abort_pulse`) |
| `0x24` | `REG_N_I` | R/W | `0x00000000` | Number of `i` particles $N_I$ ($1 \le N_I \le 16{,}777{,}216$; diagonal symmetric mode requires $N_I = N_J \le 32{,}768$) |
| `0x28` | `REG_N_J` | R/W | `0x00000000` | Number of `j` particles $N_J$ ($1 \le N_J \le 32{,}768$) |
| `0x2C` | `REG_DDR_I_BASE` | R/W | `0x00000000` | DDR4 byte address of `i` input buffer (16-byte aligned, $< 1\text{ GB}$) |
| `0x30` | `REG_DDR_J_BASE` | R/W | `0x00000000` | DDR4 byte address of `j` input buffer (16-byte aligned, $< 1\text{ GB}$) |
| `0x34` | `REG_DDR_OUT_BASE` | R/W | `0x00000000` | DDR4 byte address of `i_out` buffer (32-byte aligned, $< 1\text{ GB}$) |
| `0x38` | `REG_EPS_FIX` | R/W | `0x00000000` | 32-bit unsigned fixed-point softening length $\epsilon_{\text{fix}}$ (hardware pipelines $\epsilon_{\text{fix}}^2$) |
| `0x3C` | `REG_SCALE_SHIFT` | R/W | `0x00000000` | `bit[5:0]`: pure power-of-two coordinate scale exponent $S_{\text{shift}} \in [0, 63]$ |
| `0x40` | `REG_DMA_WR_COMMIT` | R | `0x00000000` | `bit[23:0]`: count of 128-bit write-DMA beats acknowledged via AXI `BVALID` |
| `0x44` | `REG_DMA_CHECKSUM` | R | `0x00000000` | `bit[15:0]`: live hardware XOR-16 checksum of the latest write-DMA stream (see §6) |
| `0x48` | `REG_CYCLES_LO` | R | `0x00000000` | Lower 32 bits of 64-bit 300 MHz hardware cycle counter |
| `0x4C` | `REG_CYCLES_HI` | R | `0x00000000` | Upper 32 bits of 64-bit 300 MHz hardware cycle counter |
| `0x50` | `REG_CAP` | R | `0x292C0140` | Capability word: `[31:24]=PROFILE_ID (41)`, `[23:16]=FREQ_MHZ (300&0xFF=44)`, `[15:8]=VMP_WAYS (1)`, `[7:0]=NUM_PIPES (64)` |
| `0x54` | `REG_SYM_CTRL` | R/W | `0x00000000` | **New in v4.0**: `bit[0]=r_sym_en` (symmetric dual-path enable), `bit[1]=r_sym_diag` (diagonal upper-triangle gate) |
| `0x58` | `REG_DDR_JOUT_BASE` | R/W | `0x00000000` | **New in v4.0**: DDR4 byte address of `j_out` reaction buffer (32-byte aligned, $< 1\text{ GB}$) |

### 2.2 `REG_STATUS` (`0x0C`) Bitfields & Error Codes

| Bits | Field | Meaning |
| :---: | :--- | :--- |
| `bit[0]` | `DONE` | `1` once tile computation and all writebacks (including `j_out` in symmetric mode) have received AXI `BVALID` |
| `bit[1]` | `BUSY` | `1` while the master FSM is outside `ST_IDLE` |
| `bit[2]` | `PCIE_LNK_UP` | `1` when PCIe Gen3 ×4 link is up |
| `bit[3]` | `DDR_CALIB_DONE` | `1` when DDR4 MIG calibration is complete |
| `bit[4]` | `DMA_WR_BUSY` | `1` while the write DMA engine is active |
| `bit[5]` | `DMA_ERR` | `1` if read or write DMA observed a non-`OKAY` AXI response (`RRESP`/`BRESP != 2'b00`) |
| `bit[7:6]` | `RESERVED` | Always `0` |
| `bit[15:8]` | `ERR_CODE` | `0x00` = OK, `0x01` = parameter validation failure, `0x02` = AXI DMA error, `0x03` = aborted via `CTRL[1]` |

### 2.3 `REG_SYM_CTRL` (`0x54`) Modes & Hardware Parameter Validation

| `SYM_CTRL` | `sym_en` | `sym_diag` | Execution Mode |
| :---: | :---: | :---: | :--- |
| `0x0` | `0` | `0` | **v3.0-Compatible Unidirectional Mode**: evaluates $j \to i$ only; writes `DDR_OUT_BASE` and skips `ST_DRAIN_JACC`/`ST_WB_JACC` |
| `0x1` | `1` | `0` | **v4.0 Off-Diagonal Symmetric Mode ($b_i < b_j$)**: evaluates all $(i, j)$ pairs bidirectionally; writes both `DDR_OUT_BASE` and `DDR_JOUT_BASE` |
| `0x3` | `1` | `1` | **v4.0 Diagonal Symmetric Mode ($b_i = b_j$)**: accumulates only $j > i$ pairs (hardware masks $j \le i$); writes upper and lower contributions to `i_out` and `j_out` |
| `0x2` | `0` | `1` | Invalid combination (must not be set by host) |

On `CTRL[0]=1`, `grape_top` validates all parameters in `ST_IDLE` and rejects the launch with `ERR_CODE = 0x01` if any condition fails:
1. `N_I == 0` or `N_J == 0` or `N_J > 32768`;
2. `DDR_I_BASE[3:0] != 0`, `DDR_J_BASE[3:0] != 0`, or `DDR_OUT_BASE[4:0] != 0`;
3. Any base address has `[31:30] != 2'b00` (exceeds 1 GB DDR4 range);
4. If `r_sym_en == 1`: `DDR_JOUT_BASE[4:0] != 0` or `DDR_JOUT_BASE[31:30] != 2'b00`;
5. If `r_sym_diag == 1`: `N_I > 32768` or `N_I != N_J`.

---

## 3. On-Board 1 GB DDR4 Memory Map (`0x0000_0000` – `0x3FFF_FFFF`)

`GrapeSim.cs` uses a static, non-overlapping 16 MB-aligned partition map inside the 1 GB DDR4:

| Region | DDR4 Base Address | Reserved Size | Max Single-Tile Footprint (32K) | Purpose & Optimization |
| :--- | :---: | :---: | :---: | :--- |
| **`DDR_J_BASE`** | `0x0000_0000` | 16 MB | 512 KB ($32{,}768 \times 16\text{ B}$) | Off-diagonal `j` particle input buffer |
| **`DDR_I_BASE`** | `0x0100_0000` | 272 MB | 512 KB (tile) to 256 MB | `i` particle input buffer; **diagonal tiles ($b_i=b_j$) set `REG_DDR_J_BASE = 0x0100_0000` to avoid a redundant H2C copy** |
| **`DDR_OUT_BASE`** | `0x1200_0000` | 256 MB | 1 MB ($32{,}768 \times 32\text{ B}$) | Forward `i_out` acceleration & potential output buffer |
| **`DDR_JOUT_BASE`** | `0x2200_0000` | 256 MB | 1 MB ($32{,}768 \times 32\text{ B}$) | **New in v4.0**: reaction `j_out` acceleration & potential output buffer |
| Reserved | `0x3200_0000` – `0x3FFF_FFFF` | 224 MB | — | Reserved for future ping-pong host queueing |

---

## 4. Bit-Level Input/Output Packing & Dequantization

### 4.1 Input Particle Record (16 Bytes / Particle = 1× 128-bit AXI Beat)

Each particle is packed Little-Endian into 16 contiguous bytes:

| Byte Offset | 128-bit Slice | Type | Field | Quantization Formula & Range |
| :---: | :---: | :---: | :---: | :--- |
| `+0x00 .. +0x03` | `[31:0]` | `int32` | `x_fix` | $\lfloor x \cdot 2^{29 - S_{\text{shift}}} + 0.5 \rfloor \in [-2^{30}, 2^{30}]$ |
| `+0x04 .. +0x07` | `[63:32]` | `int32` | `y_fix` | $\lfloor y \cdot 2^{29 - S_{\text{shift}}} + 0.5 \rfloor \in [-2^{30}, 2^{30}]$ |
| `+0x08 .. +0x0B` | `[95:64]` | `int32` | `z_fix` | $\lfloor z \cdot 2^{29 - S_{\text{shift}}} + 0.5 \rfloor \in [-2^{30}, 2^{30}]$ |
| `+0x0C .. +0x0F` | `[127:96]` | `uint32` | `m_18` | `[16:0]` = $\lfloor (m / m_{\max}) \cdot 131071 + 0.5 \rfloor$; `[31:17]` must be `0` |

### 4.2 Output Force & Potential Record (32 Bytes / Particle = 2× 128-bit AXI Beats)

Both `i_out` and `j_out` share the exact same 32-byte Little-Endian layout (four 64-bit signed two's-complement accumulators):

| Byte Offset | AXI Beat Position | Type | Field | Physical Dequantization Formula |
| :---: | :---: | :---: | :---: | :--- |
| `+0x00 .. +0x07` | Beat 0 `[63:0]` | `int64` | `fx_acc` | $a_x = G \cdot m_{\max} \cdot f_{x,\text{acc}} \cdot 2^{-67}$ |
| `+0x08 .. +0x0F` | Beat 0 `[127:64]` | `int64` | `fy_acc` | $a_y = G \cdot m_{\max} \cdot f_{y,\text{acc}} \cdot 2^{-67}$ |
| `+0x10 .. +0x17` | Beat 1 `[63:0]` | `int64` | `fz_acc` | $a_z = G \cdot m_{\max} \cdot f_{z,\text{acc}} \cdot 2^{-67}$ |
| `+0x18 .. +0x1F` | Beat 1 `[127:64]` | `int64` | `pot_acc` | $\phi = -G \cdot m_{\max} \cdot \text{pot}_{\text{acc}} \cdot 2^{-44}$ |

> **Scaling Note**: Because the S12 barrel shifters absorb $S_{\text{shift}}$ directly inside the hardware, the host dequantization factors $2^{-67}$ and $2^{-44}$ remain constant regardless of $S_{\text{shift}}$. On diagonal tiles, particle $k$'s total self-tile force is `i_out[k] + j_out[k]`.

---

## 5. Symmetric Multi-Tile Handshake Sequence

For any particle count $N$ partitioned into $B = \lceil N / 32768 \rceil$ tiles, each force evaluation executes the following sequence:

```mermaid
sequenceDiagram
    participant Host as Host (GrapeSim)
    participant CSR as BAR0 CSR (\user)
    participant DDR as DDR4 (\h2c_0, \c2h_0)
    participant FPGA as grape_top Core

    Note over Host: 1. Scan R_max and m_max, pick S_shift, quantize all N particles

    loop Upper-Triangular Tiles (0 <= bi <= bj < B)
        Host->>DDR: H2C write Tile bi to DDR_I_BASE (0x0100_0000)
        alt Diagonal Tile (bi == bj)
            Host->>CSR: Write DDR_J_BASE = 0x0100_0000, SYM_CTRL = 0x3
        else Off-Diagonal Tile (bi < bj)
            Host->>DDR: H2C write Tile bj to DDR_J_BASE (0x0000_0000)
            Host->>CSR: Write DDR_J_BASE = 0x0000_0000, SYM_CTRL = 0x1
        end
        Host->>CSR: Write N_I, N_J, DDR_OUT_BASE, DDR_JOUT_BASE, EPS_FIX, SCALE_SHIFT
        Host->>CSR: Write CTRL = 0x1 (Start Pulse)
        CSR->>FPGA: Validate -> ST_LOAD_J -> ST_STREAM_RUN -> ST_DRAIN_JACC -> ST_WB_JACC
        loop Poll REG_STATUS (0x0C)
            Host->>CSR: Read STATUS until DONE=1 (or ERR_CODE!=0)
        end
        Host->>CSR: Read DMA_CHECKSUM (0x44) & CYCLES (0x48/0x4C)
        Host->>DDR: C2H read i_out (N_I x 32B) & j_out (N_J x 32B)
        Note over Host: 2. Verify host XOR-16(j_out) == REG_DMA_CHECKSUM<br/>3. Accumulate i_out into Tile bi and j_out into Tile bj
    end
```

Approximate hardware cycles per tile:

$$
T_{\text{tile}} \approx \left\lceil \frac{N_I}{64} \right\rceil \cdot N_J + T_{\text{load-j}} + T_{\text{wb-jacc}} + T_{\text{drain}}
$$

At 300 MHz, a 64K-particle force evaluation ($B = 2$, 3 tiles) completes in **56.3 ms** of hardware time (**38.17 Gpps** sustained, **99.4%** pipeline efficiency).

---

## 6. Live Hardware XOR-16 Checksum Algorithm

To detect silent bit corruption across DDR4 writeback or PCIe C2H readback, `grape_axi_dma` folds every accepted 128-bit write beat (`m_axi_wvalid && m_axi_wready`) into a 16-bit XOR checksum exposed at `REG_DMA_CHECKSUM` (`0x44`):

$$
\text{CSUM}_{16} = \bigoplus_{b=0}^{M-1} \left( \bigoplus_{k=0}^{7} W_b\big[16k + 15 : 16k\big] \right)
$$

where each 128-bit beat $W_b$ ($M = 2 \cdot N_{\text{out}}$ beats total) is split into eight Little-Endian `uint16` lanes.

**Mode Semantics**:
- **Unidirectional Mode (`sym_en = 0`)**: `REG_DMA_CHECKSUM` reflects the final `i` batch write-DMA transaction (`ST_FINAL_WB`).
- **Symmetric Mode (`sym_en = 1`)**: `ST_WB_JACC` is the last continuous write-DMA transaction of the tile, streaming all $N_J \times 32\text{ B}$ of `j_out` in one contiguous pass. `REG_DMA_CHECKSUM` therefore covers the **entire `j_out` buffer**; `GrapeSim` verifies it on every tile readback and aborts immediately on mismatch.

---

## 7. Binary Snapshot & Atomic Checkpoint Format (`.bin`)

`GrapeSim` stores both physics snapshots and restart checkpoints in a unified **160-byte Little-Endian header + SoA (Structure-of-Arrays) payload** binary format protected by dual IEEE CRC32 (`0xEDB88320`) checksums and an INI configuration CRC guard.

### 7.1 160-Byte Header Layout

| Offset | Size | Type | Field | Description |
| :---: | :---: | :---: | :--- | :--- |
| `0x00` | 8 B | `char[8]` | `magic` | `"GRPSNAP1"` (snapshot) or `"GRPCHKP1"` (checkpoint) |
| `0x08` | 4 B | `uint32` | `version` | Format version (currently `1`) |
| `0x0C` | 4 B | `uint32` | `endian_mark` | Endianness marker `0x01020304` |
| `0x10` | 4 B | `uint32` | `flags` | Payload bitmask: `bit[0] (0x1)` includes `ax,ay,az`; `bit[1] (0x2)` includes `phi` |
| `0x14` | 4 B | `uint32` | `config_crc` | IEEE CRC32 of critical INI parameters (guards against config mismatch on restart) |
| `0x18` | 8 B | `uint64` | `step` | Current integration step index |
| `0x20` | 8 B | `float64` | `time` | Current physical simulation time $t$ (N-body units) |
| `0x28` | 8 B | `float64` | `dt` | Current timestep $\Delta t$ |
| `0x30` | 8 B | `uint64` | `n_particles` | Total particle count $N$ |
| `0x38` | 8 B | `uint64` | `wall_ms` | Cumulative wall-clock time (ms) |
| `0x40` | 8 B | `uint64` | `payload_bytes` | Exact byte length of the SoA payload |
| `0x48` | 8 B | `float64` | `e_total` | Total system energy $E = K + W$ |
| `0x50` | 24 B | `float64[3]` | `L[0..2]` | Total angular momentum vector $(L_x, L_y, L_z)$ |
| `0x68` | 32 B | `uint64[4]` | `rng[0..3]` | Full `xoshiro256**` PRNG state |
| `0x88` | 4 B | `uint32` | `pipes_vmp` | Recorded hardware capability descriptor |
| `0x8C` | 4 B | `uint32` | `freq_mhz` | Recorded hardware clock frequency (MHz) |
| `0x90` | 4 B | `uint32` | `payload_crc` | IEEE CRC32 over the entire SoA payload |
| `0x94` | 4 B | `uint32` | `header_crc` | IEEE CRC32 over bytes `0x00..0x93` (first 148 bytes) |
| `0x98` | 8 B | `uint64` | `total_fpga_cycles` | Cumulative 300 MHz FPGA compute cycles |

### 7.2 SoA Payload Order & Atomic Write Protocol

Arrays are written contiguously with zero inter-array padding (**65 bytes/particle** minimal, **97 bytes/particle** with accelerations and potential):
1. Mandatory: `X[N]`, `Y[N]`, `Z[N]`, `Vx[N]`, `Vy[N]`, `Vz[N]` ($8N$ bytes each, `float64`);
2. If `flags & 0x1`: `Ax[N]`, `Ay[N]`, `Az[N]` ($8N$ bytes each, `float64`);
3. If `flags & 0x2`: `Phi[N]` ($8N$ bytes, `float64`);
4. Mandatory: `Mass[N]` ($8N$ bytes `float64`), `Id[N]` ($8N$ bytes `uint64`), `Type[N]` ($N$ bytes `uint8`).

All checkpoints use an **atomic commit sequence**: write to `<path>.tmp` → flush to disk (`Flush(true)`) → atomically replace the target file with rotation backups, ensuring lossless recovery even after power loss or thermal shutdown during long 64K runs.
