# XCKU5PMini-GRAPE-v4.0 软件通信协议与二进制存储规范

本文档完整定义 **XCKU5PMini-GRAPE-v4.0** 上位机（Windows XDMA 驱动 + `GrapeHost` / `GrapeSim`）与 FPGA 硬件之间的 PCIe BAR0 寄存器映射、1 GB DDR4 内存分区、粒子与力数据打包格式、对称多瓦片握手时序、实时 XOR-16 硬件校验和算法以及 160 字节双 CRC32 二进制快照/断点续算格式。

---

## 1. PCIe XDMA 端点与 Windows 驱动安全规范

FPGA 通过 PCIe Gen3 ×4（Xilinx XDMA IP Core）暴露 3 个用户态字符设备句柄（在 Windows 下由 `XDMA` 驱动枚举，位于设备接口路径 `\\?\pci#ven_10ee&dev_9034...\` 下）：

| 设备端点路径后缀 | 访问方式 | 硬件对应总线 | 用途与限制 |
| :--- | :--- | :--- | :--- |
| `\user` | `ReadFile` / `WriteFile`（偏移量 = 寄存器地址） | `M_AXI_LITE`（BAR0，1 MB） | 读写 `0x00..0x58` 32-bit CSR 控制与状态寄存器 |
| `\h2c_0` | `WriteFile`（偏移量 = DDR4 字节地址） | `M_AXI` 128-bit DMA 通道 0 | 主机向板载 1 GB DDR4 写入输入粒子缓冲（`i_in`, `j_in`） |
| `\c2h_0` | `ReadFile`（偏移量 = DDR4 字节地址） | `M_AXI` 128-bit DMA 通道 0 | 主机从板载 1 GB DDR4 读回输出力/势缓冲（`i_out`, `j_out`） |

> **Windows XDMA 驱动关键避坑提醒（BSOD `0x3B`）**：
> 在 Windows 10/11 上，对 `\h2c_0` / `\c2h_0` 执行单次过大尺寸或未 4 KB 对齐的同步传输可能触发旧版 XDMA 驱动的 `SYSTEM_SERVICE_EXCEPTION (0x3B)` 蓝屏。`GrapeHost` / `GrapeSim` 强制遵循以下约束：
> 1. 所有 DMA 起始地址与传输长度均为 **4096 字节（4 KB）对齐**（或至少 32 字节对齐且单次分片不超过 4 MB）；
> 2. 避免在 `FILE_FLAG_OVERLAPPED` 未完成时强行关闭句柄；程序退出或异常捕获时先等待或安全中止硬件任务再释放句柄。

---

## 2. BAR0 控制与状态寄存器（CSR）完整映射

所有 CSR 均为 **32-bit Little-Endian**，通过 BAR0 `\user` 设备以 4 字节对齐地址访问（有效地址解码为 `addr[7:2]`）。

### 2.1 寄存器总表（`0x00` – `0x58`）

| 偏移地址 | 名称 | 权限 | 复位值 | 位域定义与功能说明 |
| :---: | :--- | :---: | :---: | :--- |
| `0x00` | `REG_ID` | R | `0x47525035` | 硬件识别码，ASCII `"GRP5"` |
| `0x04` | `REG_VER` | R | `0x00040000` | 架构版本号：主版本 `0x0004`，次版本 `0x0000`（v4.0） |
| `0x08` | `REG_SCRATCH` | R/W | `0x00000000` | 32-bit 通用测试暂存器，用于验证 PCIe BAR0 链路读写正常 |
| `0x0C` | `REG_STATUS` | R | `0x0000000C` | 运行状态与错误码（详见 §2.2） |
| `0x10` | `REG_LED` | R/W | `0x00000000` | `bit[0]`：板载状态 LED 异或翻转控制位 |
| `0x14` | `REG_IRQ` | R/W | `0x00000000` | 写：`bit[0]=1` 触发软件测试中断，`bit[1]` 使能完成中断 (`r_irq_en`)；读：`{30'd0, r_irq_en, r_irq_req}` |
| `0x18` | `REG_UPTIME_MS` | R | `0x00000000` | FPGA 上电后毫秒级运行计数器（300 MHz 分频） |
| `0x1C` | `REG_IRQ_CNT` | R | `0x00000000` | 已应答 MSI/Legacy 中断累计计数 |
| `0x20` | `REG_CTRL` | W1P | `0x00000000` | `bit[0]=1` 启动瓦片计算脉冲（`cmd_start_pulse`）；`bit[1]=1` 中止当前计算脉冲（`cmd_abort_pulse`） |
| `0x24` | `REG_N_I` | R/W | `0x00000000` | 当前瓦片 `i` 粒子数 $N_I$（$1 \le N_I \le 16{,}777{,}216$；对角对称模式下必须 $N_I = N_J \le 32{,}768$） |
| `0x28` | `REG_N_J` | R/W | `0x00000000` | 当前瓦片 `j` 粒子数 $N_J$（必须满足 $1 \le N_J \le 32{,}768$） |
| `0x2C` | `REG_DDR_I_BASE` | R/W | `0x00000000` | DDR4 中 `i` 粒子输入数组起始字节地址（必须 16 字节对齐，且 $< 1\text{ GB}$） |
| `0x30` | `REG_DDR_J_BASE` | R/W | `0x00000000` | DDR4 中 `j` 粒子输入数组起始字节地址（必须 16 字节对齐，且 $< 1\text{ GB}$） |
| `0x34` | `REG_DDR_OUT_BASE` | R/W | `0x00000000` | DDR4 中 `i_out` 结果数组起始字节地址（必须 32 字节对齐，且 $< 1\text{ GB}$） |
| `0x38` | `REG_EPS_FIX` | R/W | `0x00000000` | 32-bit 无符号定点软化长度 $\epsilon_{\text{fix}}$（硬件自动流水计算 $\epsilon_{\text{fix}}^2$） |
| `0x3C` | `REG_SCALE_SHIFT` | R/W | `0x00000000` | `bit[5:0]`：纯二次幂全局坐标缩放指数 $S_{\text{shift}} \in [0, 63]$ |
| `0x40` | `REG_DMA_WR_COMMIT` | R | `0x00000000` | `bit[23:0]`：最近一次写 DMA 已收到 AXI `BVALID` 确认的 128-bit beat 总数 |
| `0x44` | `REG_DMA_CHECKSUM` | R | `0x00000000` | `bit[15:0]`：最近一次写 DMA 数据流的实时 XOR-16 硬件校验和（详见 §6） |
| `0x48` | `REG_CYCLES_LO` | R | `0x00000000` | 64-bit 硬件计算周期计数器低 32 位（300 MHz 时钟拍数） |
| `0x4C` | `REG_CYCLES_HI` | R | `0x00000000` | 64-bit 硬件计算周期计数器高 32 位 |
| `0x50` | `REG_CAP` | R | `0x292C0140` | 硬件能力描述符：`[31:24]=PROFILE_ID (41)`，`[23:16]=FREQ_MHZ (300&0xFF=44)`，`[15:8]=VMP_WAYS (1)`，`[7:0]=NUM_PIPES (64)` |
| `0x54` | `REG_SYM_CTRL` | R/W | `0x00000000` | **v4.0 新增**：`bit[0]=r_sym_en`（对称双路径总开关），`bit[1]=r_sym_diag`（对角上三角门控开关） |
| `0x58` | `REG_DDR_JOUT_BASE` | R/W | `0x00000000` | **v4.0 新增**：DDR4 中 `j_out` 反作用力结果起始字节地址（必须 32 字节对齐，且 $< 1\text{ GB}$） |

### 2.2 `REG_STATUS` (`0x0C`) 位域与错误码

| 位域 | 名称 | 含义 |
| :---: | :--- | :--- |
| `bit[0]` | `DONE` | `1` 表示当前瓦片计算及全部结果写回（含对称模式 `j_out`）已通过 AXI `BVALID` 落盘 |
| `bit[1]` | `BUSY` | `1` 表示主控 FSM 处于非 `ST_IDLE` 运行状态 |
| `bit[2]` | `PCIE_LNK_UP` | `1` 表示 PCIe Gen3 ×4 物理链路已建立 |
| `bit[3]` | `DDR_CALIB_DONE` | `1` 表示板载 DDR4 MIG 初始化与校准完成 |
| `bit[4]` | `DMA_WR_BUSY` | `1` 表示写 DMA 引擎仍在传输中 |
| `bit[5]` | `DMA_ERR` | `1` 表示读或写 DMA 收到非 `OKAY` 的 AXI 响应（`RRESP`/`BRESP != 2'b00`） |
| `bit[7:6]` | `RESERVED` | 恒为 `0` |
| `bit[15:8]` | `ERR_CODE` | 8-bit 硬件错误码：`0x00`=正常，`0x01`=参数校验失败，`0x02`=AXI DMA 读写错误，`0x03`=用户通过 `CTRL[1]` 中止 |

### 2.3 `REG_SYM_CTRL` (`0x54`) 模式组合与硬件参数校验

| `SYM_CTRL` 值 | `sym_en` | `sym_diag` | 运行模式与物理语义 |
| :---: | :---: | :---: | :--- |
| `0x0` | `0` | `0` | **v3.0 兼容单向模式**：仅计算 $j \to i$ 并写回 `DDR_OUT_BASE`，跳过 `ST_DRAIN_JACC` 与 `ST_WB_JACC` |
| `0x1` | `1` | `0` | **v4.0 非对角对称模式（$b_i < b_j$）**：计算全部 $(i, j)$ 双向作用力，分别写回 `DDR_OUT_BASE` 与 `DDR_JOUT_BASE` |
| `0x3` | `1` | `1` | **v4.0 对角对称模式（$b_i = b_j$）**：仅累加 $j > i$ 上三角对（硬件屏蔽 $j \le i$），双路写回同一瓦片的上下三角贡献 |
| `0x2` | `0` | `1` | 非法组合（上位机禁止设置） |

当 `CTRL[0]=1` 触发启动时，硬件在 `ST_IDLE` 立即执行以下原子校验，任意一项不满足则拒绝启动并置 `ERR_CODE = 0x01`：
1. `N_I == 0` 或 `N_J == 0` 或 `N_J > 32768`；
2. `DDR_I_BASE[3:0] != 0`、`DDR_J_BASE[3:0] != 0`、`DDR_OUT_BASE[4:0] != 0`（对齐检查）；
3. 任一基址高 2 位 `[31:30] != 2'b00`（超出 1 GB DDR4 地址空间）；
4. 若 `r_sym_en == 1`：`DDR_JOUT_BASE[4:0] != 0` 或 `DDR_JOUT_BASE[31:30] != 2'b00`；
5. 若 `r_sym_diag == 1`：`N_I > 32768` 或 `N_I != N_J`。

---

## 3. 板载 1 GB DDR4 内存分区（`0x0000_0000` – `0x3FFF_FFFF`）

上位机 `GrapeSim.cs` 在 1 GB 板载 DDR4 中采用无重叠静态分区方案（所有边界均为 16 MB 对齐，满足 AXI4 4 KB 突发边界与 XDMA 对齐要求）：

| 区域名称 | DDR4 起始地址 | 预留容量 | 单瓦片最大占用（32K 粒子） | 用途与优化说明 |
| :--- | :---: | :---: | :---: | :--- |
| **`DDR_J_BASE`** | `0x0000_0000` | 16 MB | 512 KB（$32{,}768 \times 16\text{ B}$） | 非对角瓦片的 `j` 粒子输入缓冲 |
| **`DDR_I_BASE`** | `0x0100_0000` | 272 MB | 512 KB（单瓦片）至 256 MB | `i` 粒子输入缓冲；**对角瓦片（$b_i=b_j$）直接令 `REG_DDR_J_BASE = 0x0100_0000`，省去一次 H2C 拷贝** |
| **`DDR_OUT_BASE`** | `0x1200_0000` | 256 MB | 1 MB（$32{,}768 \times 32\text{ B}$） | 前向路径 `i_out` 力与引力势输出缓冲 |
| **`DDR_JOUT_BASE`** | `0x2200_0000` | 256 MB | 1 MB（$32{,}768 \times 32\text{ B}$） | **v4.0 新增**：反作用路径 `j_out` 力与引力势输出缓冲 |
| 保留区 | `0x3200_0000` – `0x3FFF_FFFF` | 224 MB | — | 未来双缓冲乒乓队列扩展预留 |

---

## 4. 粒子输入与力/势输出位级打包规范

### 4.1 输入粒子格式（16 字节 / 粒子 = 1 个 128-bit AXI Beat）

每个粒子占用连续 16 字节（Little-Endian），依次存储 3 个 32-bit 有符号定点坐标与 1 个 32-bit 质量字（低 18 位有效）：

| 字节偏移 | 位域（128-bit 字内） | 数据类型 | 字段名 | 量化公式与范围 |
| :---: | :---: | :---: | :---: | :--- |
| `+0x00 .. +0x03` | `[31:0]` | `int32` | `x_fix` | $\lfloor x \cdot 2^{29 - S_{\text{shift}}} + 0.5 \rfloor \in [-2^{30}, 2^{30}]$ |
| `+0x04 .. +0x07` | `[63:32]` | `int32` | `y_fix` | $\lfloor y \cdot 2^{29 - S_{\text{shift}}} + 0.5 \rfloor \in [-2^{30}, 2^{30}]$ |
| `+0x08 .. +0x0B` | `[95:64]` | `int32` | `z_fix` | $\lfloor z \cdot 2^{29 - S_{\text{shift}}} + 0.5 \rfloor \in [-2^{30}, 2^{30}]$ |
| `+0x0C .. +0x0F` | `[127:96]` | `uint32` | `m_18` | `[16:0]` 为 $\lfloor (m / m_{\max}) \cdot 131071 + 0.5 \rfloor$，`[31:17]` 必须填 `0` |

### 4.2 输出力与引力势格式（32 字节 / 粒子 = 2 个 128-bit AXI Beats）

`i_out` 与 `j_out` 采用完全一致的 32 字节结构（Little-Endian，每粒子 4 个 64-bit 有符号二补码累加值）：

| 字节偏移 | AXI Beat 位置 | 数据类型 | 字段名 | 物理反量化公式（乘以 $G \cdot m_{\max}$） |
| :---: | :---: | :---: | :---: | :--- |
| `+0x00 .. +0x07` | Beat 0 `[63:0]` | `int64` | `fx_acc` | $a_x = G \cdot m_{\max} \cdot f_{x,\text{acc}} \cdot 2^{-67}$ |
| `+0x08 .. +0x0F` | Beat 0 `[127:64]` | `int64` | `fy_acc` | $a_y = G \cdot m_{\max} \cdot f_{y,\text{acc}} \cdot 2^{-67}$ |
| `+0x10 .. +0x17` | Beat 1 `[63:0]` | `int64` | `fz_acc` | $a_z = G \cdot m_{\max} \cdot f_{z,\text{acc}} \cdot 2^{-67}$ |
| `+0x18 .. +0x1F` | Beat 1 `[127:64]` | `int64` | `pot_acc` | $\phi = -G \cdot m_{\max} \cdot \text{pot}_{\text{acc}} \cdot 2^{-44}$ |

> **精度说明**：由于硬件 S12 移位器已将 $S_{\text{shift}}$ 精确吸收进 $f_{\text{sh}}$ 与 $p_{\text{sh}}$，主机反量化系数 $2^{-67}$ 与 $2^{-44}$ 为全局常数，与当前步的 $S_{\text{shift}}$ 无关。在对角瓦片上，粒子 $k$ 的完整合力为 `i_out[k] + j_out[k]`（分别对应 $j > k$ 与 $i < k$ 的两部分贡献）。

---

## 5. 对称多瓦片握手时序与工作量估算

对于任意规模 $N$（划分为 $B = \lceil N / 32768 \rceil$ 个瓦片），上位机在每个积分步的力评估阶段按以下序列与 FPGA 交互：

```mermaid
sequenceDiagram
    participant Host as 上位机 (GrapeSim)
    participant CSR as BAR0 CSR (\user)
    participant DDR as DDR4 (\h2c_0, \c2h_0)
    participant FPGA as grape_top 核心

    Note over Host: 1. 扫描 R_max, m_max，确定 S_shift，量化全部 N 粒子

    loop 对所有上三角瓦片 (0 <= bi <= bj < B)
        Host->>DDR: H2C 写入 Tile bi 到 DDR_I_BASE (0x0100_0000)
        alt 对角瓦片 (bi == bj)
            Host->>CSR: 写 DDR_J_BASE = 0x0100_0000, SYM_CTRL = 0x3
        else 非对角瓦片 (bi < bj)
            Host->>DDR: H2C 写入 Tile bj 到 DDR_J_BASE (0x0000_0000)
            Host->>CSR: 写 DDR_J_BASE = 0x0000_0000, SYM_CTRL = 0x1
        end
        Host->>CSR: 写 N_I, N_J, DDR_OUT_BASE, DDR_JOUT_BASE, EPS_FIX, SCALE_SHIFT
        Host->>CSR: 写 CTRL = 0x1 (启动脉冲)
        CSR->>FPGA: 参数校验 -> ST_LOAD_J -> ST_STREAM_RUN -> ST_DRAIN_JACC -> ST_WB_JACC
        loop 轮询 REG_STATUS (0x0C)
            Host->>CSR: 读 STATUS，等待 DONE=1 (或 ERR_CODE!=0)
        end
        Host->>CSR: 读 DMA_CHECKSUM (0x44) 与 CYCLES (0x48/0x4C)
        Host->>DDR: C2H 读回 i_out (N_I x 32B) 与 j_out (N_J x 32B)
        Note over Host: 2. 校验 j_out 的 XOR-16 与硬件 REG_DMA_CHECKSUM 一致<br/>3. 将 i_out 累加至 Tile bi，将 j_out 累加至 Tile bj
    end
```

单瓦片核心计算周期近似为：

$$
T_{\text{tile}} \approx \left\lceil \frac{N_I}{64} \right\rceil \cdot N_J + T_{\text{load-j}} + T_{\text{wb-jacc}} + T_{\text{drain}}
$$

在 300 MHz 下，64K 粒子（$B = 2$，3 个 32K 瓦片）单步总硬件计算耗时约 **56.3 ms**（有效算力 **38.17 Gpps**，管线利用率达 **99.4%**）。

---

## 6. 实时 XOR-16 硬件校验和算法

为防止 PCIe C2H 读取或 DDR4 写回链路发生静默比特翻转，`grape_axi_dma` 在写回数据通路的每一拍 128-bit 有效握手（`m_axi_wvalid && m_axi_wready`）上实时计算 16-bit 折叠异或校验和，并在 `REG_DMA_CHECKSUM` (`0x44`) 中暴露：

$$
\text{CSUM}_{16} = \bigoplus_{b=0}^{M-1} \left( \bigoplus_{k=0}^{7} W_b\big[16k + 15 : 16k\big] \right)
$$

其中 $W_b$ 为第 $b$ 个 128-bit 写入 beat（共 $M = 2 \cdot N_{\text{out}}$ 个 beat），即每个 beat 拆分为 8 个 Little-Endian `uint16` 逐一异或。

**模式差异（关键注意）**：
- **单向模式（`sym_en = 0`）**：每次启动仅写回 `i_out`，`REG_DMA_CHECKSUM` 覆盖的是**最后一个 `i` 批次的写 DMA 事务**（若需整瓦片校验，上位机需与 `ST_FINAL_WB` 对应区间比对）。
- **对称模式（`sym_en = 1`）**：`ST_WB_JACC` 是整个瓦片生命周期中的**最后一次连续写 DMA 事务**，一次性写出全部 $N_J \times 32\text{ B}$ 的 `j_out`，因此 `REG_DMA_CHECKSUM` 精确覆盖**完整 `j_out` 缓冲区**。`GrapeSim` 在每次 C2H 读回 `j_out` 后都会逐字节计算本地 XOR-16 并与 `REG_DMA_CHECKSUM` 比对，不匹配立即报错中止。

---

## 7. 二进制快照与原子断点续算格式（`.bin`）

`GrapeSim` 采用统一的 **160 字节 Little-Endian 文件头 + SoA（Structure-of-Arrays）载荷** 二进制格式保存物理快照与断点续算检查点，支持双 IEEE CRC32（多项式 `0xEDB88320`）完整性校验与配置一致性守卫。

### 7.1 160 字节文件头位级定义

| 字节偏移 | 长度 | 类型 | 字段名 | 说明 |
| :---: | :---: | :---: | :--- | :--- |
| `0x00` | 8 B | `char[8]` | `magic` | `"GRPSNAP1"`（物理快照）或 `"GRPCHKP1"`（断点检查点） |
| `0x08` | 4 B | `uint32` | `version` | 格式版本号（当前为 `1`） |
| `0x0C` | 4 B | `uint32` | `endian_mark` | 字节序标记 `0x01020304` |
| `0x10` | 4 B | `uint32` | `flags` | 可选载荷位掩码：`bit[0] (0x1)` 含加速度 `ax,ay,az`；`bit[1] (0x2)` 含引力势 `phi` |
| `0x14` | 4 B | `uint32` | `config_crc` | 关键 INI 参数的 IEEE CRC32，断点续算时防配置漂移 |
| `0x18` | 8 B | `uint64` | `step` | 当前积分步编号 |
| `0x20` | 8 B | `float64` | `time` | 当前模拟物理时间 $t$（N-body 单位） |
| `0x28` | 8 B | `float64` | `dt` | 当前积分时间步长 $\Delta t$ |
| `0x30` | 8 B | `uint64` | `n_particles` | 粒子总数 $N$ |
| `0x38` | 8 B | `uint64` | `wall_ms` | 累计墙钟耗时（毫秒） |
| `0x40` | 8 B | `uint64` | `payload_bytes` | 紧随头部的载荷总字节数 |
| `0x48` | 8 B | `float64` | `e_total` | 当前系统总能量 $E = K + W$ |
| `0x50` | 24 B | `float64[3]` | `L[0..2]` | 当前系统总角动量 $(L_x, L_y, L_z)$ |
| `0x68` | 32 B | `uint64[4]` | `rng[0..3]` | `xoshiro256**` 随机数发生器完整状态 |
| `0x88` | 4 B | `uint32` | `pipes_vmp` | 记录运行时的硬件能力字（流水线与 VMP 信息） |
| `0x8C` | 4 B | `uint32` | `freq_mhz` | 记录运行时的硬件时钟频率（MHz） |
| `0x90` | 4 B | `uint32` | `payload_crc` | 全部 SoA 载荷字节的 IEEE CRC32 |
| `0x94` | 4 B | `uint32` | `header_crc` | 字节 `0x00..0x93`（前 148 字节）的 IEEE CRC32 |
| `0x98` | 8 B | `uint64` | `total_fpga_cycles` | 累计消耗的 FPGA 300 MHz 时钟周期总数 |

### 7.2 SoA 载荷排布与原子落盘流程

载荷按数组顺序连续存储（无数组间填充），每粒子最小占 **65 字节**（仅位置/速度/质量/ID/类型）或全量 **97 字节**（含加速度与引力势）：
1. 必选：`X[N]`, `Y[N]`, `Z[N]`, `Vx[N]`, `Vy[N]`, `Vz[N]`（各 $8N$ 字节 `float64`）；
2. 若 `flags & 0x1`：`Ax[N]`, `Ay[N]`, `Az[N]`（各 $8N$ 字节 `float64`）；
3. 若 `flags & 0x2`：`Phi[N]`（$8N$ 字节 `float64`）；
4. 必选：`Mass[N]`（$8N$ 字节 `float64`）、`Id[N]`（$8N$ 字节 `uint64`）、`Type[N]`（$N$ 字节 `uint8`）。

所有检查点写入均遵循 **原子落盘协议**：先写入 `<path>.tmp` → `Flush(true)` 刷入磁盘介质 → 原子替换目标文件并按轮转策略保留历史备份，确保即使在 64K 长时积分中遭遇断电或板卡过热下线，重启后仍可从最近一次完整检查点无损恢复。
