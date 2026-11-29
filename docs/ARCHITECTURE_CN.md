# XCKU5PMini-GRAPE-v4.0 硬件架构与微架构设计规范

本文档面向硬件工程师与数值天体物理开发者，完整阐述 **XCKU5PMini-GRAPE-v4.0** 在 **精能冠 XCKU5PMini**（`xcku5p-ffvb676-1-e`）上的牛顿第三定律对称双路径（Symmetric Dual-Path）微架构、定点数值管线、252-DSP 两级归约树、32-URAM `j` 累加器前推机制、主控 FSM 调度以及 Vivado 2024.2 物理实现细节。

> 更深入的误差结构数学证明、64K 长时积分能量漂移与负热容回升归因分析以及 4 项 RTL 级对比实验，请配合阅读 [`XCKU5PMini_GRAPE_v4.0_Technical_Report_CN.pdf`](XCKU5PMini_GRAPE_v4.0_Technical_Report_CN.pdf)；与 RTL 逐拍等价的 C++17 离线参考仿真器使用说明见 [`XCKU5PMini_GRAPE_RTL2C_CycleSim_Guide.md`](XCKU5PMini_GRAPE_RTL2C_CycleSim_Guide.md)。

---

## 1. 架构演进与牛顿第三定律物理基础

在直接求和 $N$ 体引力计算中，所有粒子两两之间的 Plummer 软化加速度与引力势定义为：

$$
\mathbf{a}_i = G \sum_{j=0}^{N-1} m_j \frac{\mathbf{r}_j - \mathbf{r}_i}{\left(|\mathbf{r}_j - \mathbf{r}_i|^2 + \epsilon^2\right)^{3/2}}, \qquad \phi_i = -G \sum_{j=0}^{N-1} \frac{m_j}{\left(|\mathbf{r}_j - \mathbf{r}_i|^2 + \epsilon^2\right)^{1/2}}
$$

在传统的单向 GRAPE 架构（包括本项目 [v1.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v1.0) 与 [v3.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v3.0)）中，每条流水线在每个时钟周期仅计算 $j \to i$ 单向引力，对全部 $N^2$ 对有序粒子对逐一求值，虽然利用几何对称性可以省去一半的 $r^{-3/2}$ 昂贵求逆运算，但硬件并未保存反作用力。

**v4.0 的核心突破在于硬件原生实现牛顿第三定律对称双路径计算**。对于任意一对粒子 $(i, j)$，几何距离项仅计算一次，随后同时乘以 $m_j$ 与 $m_i$ 并向 $i$ 与 $j$ 两条路径分别累加：

$$
\Delta \mathbf{a}_{ij} = m_j \mathbf{g}_{ij}, \qquad \Delta \mathbf{a}_{ji} = -m_i \mathbf{g}_{ij}, \qquad \Delta \phi_{ij} = -m_j r_{\text{eff}}^{-1}, \qquad \Delta \phi_{ji} = -m_i r_{\text{eff}}^{-1}
$$

其中 $\mathbf{g}_{ij} = (\mathbf{r}_j - \mathbf{r}_i)\left(|\mathbf{r}_j - \mathbf{r}_i|^2 + \epsilon^2\right)^{-3/2}$。通过仅遍历无序上三角粒子对 $i < j$（并自然跳过 $i = j$ 自作用项），系统在相同硅片频率与流水线数量下将等效两体吞吐量翻倍（$2\times$ 有效相互作用/周期）：

| 维度 | v1.0 | v3.0 | v4.0 (`V4_SAFE` 默认) |
| :--- | :---: | :---: | :---: |
| **物理流水线 / 频率** | 16 pipes (×4 VMP) @ 250 MHz | 64 pipes (1-VMP) @ 300 MHz | **64 pipes (Dual-Path) @ 300 MHz** |
| **DSP 规模 / 单管线 DSP** | 400 DSP / 25 DSP | 1,024 DSP / 16 DSP | **1,475 DSP (80.87%) / 19 DSP + 252 归约树 DSP** |
| **对称性支持** | 单向 $N^2$ | 单向 $N^2$ | **硬件双向 $(i, j)$ 对称，有效算力 $2\times$** |
| **等效峰值相互作用率** | 4.00 Gpps (152 GFLOPS) | 19.20 Gpps (729.6 GFLOPS) | **38.40 Gpps (1,459.2 GFLOPS)** |
| **片上 `j` 缓存容量** | 16K × 128b (BRAM) | 32K × 128b (16 URAM288) | **32K × 128b `j_buf` (16 URAM) + 32K × 256b `j_acc` (32 URAM)** |
| **单瓦片最大粒子数** | 16,384 | 32,768 | **32,768**（支持多瓦片分块扩展至 $N \ge 256\text{K}$） |

### 1.1 编译配置档位（`rtl/grape_config.vh`）

| 宏开关 | `PROFILE_ID` | 流水线配置 | 目标频率 | 峰值有效算力 | 说明 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `GRAPE_PROFILE_V4_SAFE`（默认） | `41` | 8 Clusters × 8 Pipes = 64 | 300.0 MHz | 38.40 Gpps (1,459.2 GFLOPS) | 发布版默认配置，预编译比特流对应此档 |
| `GRAPE_PROFILE_V4_FAST` | `42` | 8 Clusters × 8 Pipes = 64 | 333.333 MHz | 42.67 Gpps (1,621.3 GFLOPS) | 高频探索档，需按目标单板体质重新时序收敛 |
| `GRAPE_PROFILE_V4_OPT` | `40` | 9 Clusters × 8 Pipes = 72 | 300.0 MHz | 43.20 Gpps (1,641.6 GFLOPS) | 72 管线探索档（需 1,656 DSP，布局布线拥塞高） |

---

## 2. 系统顶层架构与数据流

系统顶层 `grape_pcie_top` 将 Xilinx XDMA（PCIe Gen3 ×4）、1 GB DDR4 MIG、全双工 128-bit AXI4 DMA（`grape_axi_dma`）、32K×128b `j_buf`、8×8 集群化双路径流水线阵列（`grape_pipe_array`）、252-DSP 两级归约树（`grape_j_reduce_tree`）以及 32-URAM `j_acc` 累加器（`grape_j_acc_uram`）统一运行在 **300 MHz** `ui_clk`（DDR4 控制器用户时钟域）下，彻底规避了跨时钟域（CDC）延迟与亚稳态开销。

```mermaid
graph TB
    subgraph Host["上位机 (Windows 11 + XDMA Driver)"]
        SW["GrapeSim / GrapeHost (.NET)"]
    end

    subgraph PCIeDDR["PCIe Gen3 x4 与 1 GB DDR4 (300 MHz ui_clk)"]
        XDMA["XDMA IP Core<br/>BAR0 AXI-Lite CSR (1 MB)<br/>M_AXI 128-bit DMA"]
        DDR["DDR4 MIG (1 GB)<br/>j_in / i_in / i_out / j_out"]
    end

    subgraph Core["grape_top (300 MHz 同步核心)"]
        CSR["BAR0 CSR 寄存器组<br/>0x00..0x58 + 参数校验"]
        FSM["11 状态主控 FSM<br/>ST_IDLE .. ST_PAD_I0"]
        DMA["grape_axi_dma<br/>128-bit 全双工 64-beat Burst<br/>实时 XOR-16 校验"]
        JBUF["j_buf (16x URAM288)<br/>32K x 128-bit (512 KB)<br/>3-cycle 流水读"]
        
        subgraph Array["grape_pipe_array (8 Clusters x 8 Pipes = 64 Pipes)"]
            PIPE["64x grape_dsp_pipe<br/>19-Stage 双路径 (19 DSP/pipe)<br/>32x 共享 RAMB18E2 LUT<br/>前向 i_acc (4 DSP/pipe) + 影子银行"]
            RTREE["grape_j_reduce_tree<br/>252x grape_add64_dsp (ONE48+CARRY8)<br/>Level-1 (8x7x4) + Level-2 (7x4)<br/>12-cycle 全流水归约"]
        end

        JACC["grape_j_acc_uram (32x URAM288)<br/>32K x 256-bit (1 MB), CH=2<br/>s0 0-LUT 地址寄存 + 内部 OREG<br/>3-Tap (d=1,2,3) RAW 前推"]
    end

    SW <-->|PCIe Gen3 x4| XDMA
    XDMA -->|AXI-Lite| CSR
    XDMA <-->|M_AXI| DDR
    CSR <--> FSM
    FSM --> DMA
    DMA <-->|M_AXI 128b| DDR
    DMA -->|ST_LOAD_J| JBUF
    DMA -->|ST_LOAD_I0 / 预取| PIPE
    JBUF -->|1x j/cycle 广播| PIPE
    PIPE -->|i_out 32B/粒子| DMA
    PIPE -->|64x 256b 反作用力| RTREE
    RTREE -->|1x 256b/cycle| JACC
    JACC -->|ST_WB_JACC 32B/粒子| DMA
```

### 2.1 双缓冲零气泡调度架构

阵列中的每条 `grape_dsp_pipe` 为 `i` 粒子维护两套独立的寄存器组：
- **工作组（Active Bank）**：保存当前正在扫描全部 $N_J$ 个 `j` 粒子的 $(x_i, y_i, z_i, m_{i,18}, \text{idx}_i, \text{en}_i)$。
- **影子组（Shadow Bank）**：在 `ST_STREAM_RUN` 扫描 `j_buf` 期间，由后台读 DMA 提前预取下一批 64 个 `i` 粒子写入影子组。
- **结果快照组（`out_snap_*`）**：在当前批次最后一个 `j` 粒子进入累加器（`arr_j_last` 到达 S19）时，64 条管线的 256-bit `i_acc` 结果在单周期内原子锁存到 `out_snap_*`，随后后台写 DMA 将其流式写回 `DDR_OUT_BASE`，而 `arr_i_bank_swap` 立即将影子组切换为新的工作组。

由此实现了 **“预取下一批 `i` + 计算当前批 `i × j` + 写回上一批 `i_out`”** 的三路完全重叠，消除了批次切换气泡。

---

## 3. 数值格式与 19 级双路径定点流水线（`rtl/grape_dsp_pipe.v`）

### 3.1 纯二次幂全局量化（Zero-Multiplier Scaling）

为确保主机量化与反量化不引入任何非二次幂舍入误差，并使硬件定点标度与坐标动态范围完全解耦，上位机在每个时间步根据当前粒子坐标边界 $R_{\max} = \max_k(|x_k|, |y_k|, |z_k|)$ 与最大质量 $m_{\max} = \max_k m_k$，选取纯二次幂缩放指数 $S_{\text{shift}} \in [0, 63]$（满足 $2^{S_{\text{shift}}} \ge R_{\max} \cdot 1.05$）：

$$
X_{\text{fix},k} = \left\lfloor x_k \cdot 2^{29 - S_{\text{shift}}} + 0.5 \right\rfloor \in \left[-2^{30}, 2^{30}\right], \qquad \epsilon_{\text{fix}} = \left\lfloor \epsilon \cdot 2^{29 - S_{\text{shift}}} + 0.5 \right\rfloor
$$

$$
m_{18,k} = \left\lfloor \frac{m_k}{m_{\max}} \cdot (2^{17} - 1) + 0.5 \right\rfloor \in [0, 131071]
$$

关键约束：
- 32-bit 坐标被限制在 $[-2^{30}, 2^{30}]$，保证任意两粒子坐标差 $\Delta x_{ij} = X_j - X_i \in [-2^{31}, 2^{31}-1]$ 严格不溢出 32-bit 有符号整数。
- 18-bit 质量（17-bit 无符号值，最高位补 `0` 适配 `DSP48E2` 有符号 `B` 端口）最高支持 $131{,}071:1$ 的质量动态范围。

### 3.2 块指数归一化与偶指数分解（S1–S6）

为将 32-bit 坐标差高效映射到 `DSP48E2` 的 $27 \times 18$ 乘法端口，同时彻底避免 $\sqrt{2}$ 无理因子：

1. **共享块指数归一化（S1–S2）**：对 $(|\Delta x|, |\Delta y|, |\Delta z|, \epsilon_{\text{fix}})$ 按位或并求 32-bit 前导 1 位置 $\text{msb}$，取偶数共享右移量：

$$
s_h = 2 \cdot \min\!\left(7,\; \max\!\left(0,\; \left\lfloor \frac{\text{msb} - 15}{2} \right\rfloor\right)\right) \in \{0, 2, 4, 6, 8, 10, 12, 14\}
$$

四路输入统一算术右移 $s_h$ 位，生成 18-bit 有符号归一化位移 $(n_x, n_y, n_z)$ 与 17-bit 无符号软化长度 $n_\epsilon$。

2. **3-DSP48E2 级联平方和与偶指数分解（S3–S6）**：利用 3 颗 `DSP48E2` 的专用 `PCOUT -> PCIN` 级联总线，无进位链损耗地算出 36-bit 软化平方距离：

$$
R_{\text{sh}}^2 = n_x^2 + n_y^2 + n_z^2 + n_\epsilon^2
$$

通过 36-bit LOD 求其最高有效位 $e_r = \lfloor \log_2 R_{\text{sh}}^2 \rfloor$，按偶指数拆分为 $e_{\text{half}} = \lfloor e_r / 2 \rfloor$ 与归一化尾数 $u \in [1.0, 4.0)$：

$$
R_{\text{sh}}^2 = u \cdot 2^{2 e_{\text{half}}}, \qquad \left(R_{\text{fix}}^2\right)^{-3/2} = u^{-3/2} \cdot 2^{-3 e_{\text{half}} - 3 s_h}, \qquad \left(R_{\text{fix}}^2\right)^{-1/2} = u^{-1/2} \cdot 2^{-e_{\text{half}} - s_h}
$$

由于指数部分均为偶数倍位移，硬件中完全不需要 $\sqrt{2}$ 常量乘法。

### 3.3 2:1 共享 BRAM 256 段极小极大 Chebyshev 插值（S7–S9）

取归一化尾数 $u \in [1.0, 4.0)$ 的高 8 位作为查表索引 $\text{idx} \in [0, 255]$（其中 $\text{idx} \in [0, 127]$ 对应 $[1, 2)$，$\text{idx} \in [128, 255]$ 对应 $[2, 4)$），低 10 位作为段内偏移 $\delta \in [0, 1023]$。

相邻两条流水线通过 `grape_pipe_pair` 共享 1 块真双端口 `RAMB18E2`（启用内部 `DOA_REG = 1` / `DOB_REG = 1` 输出寄存器，整阵列 64 条管线仅消耗 32 块 `RAMB18E2`）。表项位宽 34-bit，同时存储 $u^{-3/2}$（引力）与 $u^{-1/2}$（引力势）的一阶极小极大线性系数 $(c_0, c_1)$。在 S9 级使用 2 颗 `DSP48E2` 执行单周期融合乘减与四舍五入：

$$
p_f = \left\lfloor \frac{(c_{0,f} \ll 10) + 511 - c_{1,f} \cdot \delta}{2^{10}} \right\rfloor, \qquad p_\phi = \left\lfloor \frac{(c_{0,\phi} \ll 10) + 511 - c_{1,\phi} \cdot \delta}{2^{10}} \right\rfloor
$$

在全区间 $u \in [1, 4)$ 上，查表插值相对精度稳定优于 $1.5 \times 10^{-5}$（约 16-bit 有效精度，与 GRAPE-5 的 $\sim 10^{-3}$ 相比高约两个数量级，定位在 GRAPE-5 与 FP32 之间）。

### 3.4 完整 19 级双路径流水线逐级分解（19 DSP48E2 / Pipe）

| 流水级 | 模块 / 关键逻辑 | DSP 消耗 | 关键信号与精度细节 |
| :--- | :--- | :---: | :--- |
| **S1** | 32-bit 坐标差与绝对值 | 0 | $\Delta x = x_j - x_i$（32b 有符号），同步寄存 $m_{i,18}, m_{j,18}, \text{idx}_i, \text{idx}_j$ |
| **S2** | LOD32 块指数归一化 | 0 | 计算共享偶数移位 $s_h \in \{0,2,\dots,14\}$，输出 18b $(n_x,n_y,n_z)$ 与 17b $n_\epsilon$ |
| **S3** | 平方和 DSP #1 | 1 | `DSP48E2`: $P_1 = n_x^2 + n_\epsilon^2$（`PCOUT` 级联） |
| **S4** | 平方和 DSP #2 | 1 | `DSP48E2`: $P_2 = P_1 + n_y^2$（`PCIN -> PCOUT`） |
| **S5** | 平方和 DSP #3 | 1 | `DSP48E2`: $R_{\text{sh}}^2 = P_2 + n_z^2$（36-bit 无符号） |
| **S6** | LOD36 偶指数分解 | 0 | 提取 $e_{\text{half}} \in [0, 17]$、8-bit LUT 地址 `idx`、10-bit 偏移 $\delta$ |
| **S7** | 共享 `RAMB18E2` 读请求 | 0 | 2:1 共享真双端口 BRAM 读取 $(c_0, c_1)$ |
| **S8** | BRAM 内部 `OREG` 寄存 | 0 | 吸收 BRAM 输出延迟，保护 300 MHz 时序 |
| **S9** | Chebyshev 融合乘减 | 2 | 2× `DSP48E2` 计算 18-bit $p_f(u)$ 与 $p_\phi(u)$ |
| **S10_i** | 前向质量加权（`i` 路径） | 2 | 2× `DSP48E2`: $s_{18,i} = (p_f \cdot m_{j,18}) \gg 17$，$p_{18,i} = (p_\phi \cdot m_{j,18}) \gg 17$ |
| **S10_j** | 反作用质量加权（`j` 路径） | 2 | 2× `DSP48E2`: $s_{18,j} = (p_f \cdot m_{i,18}) \gg 17$，$p_{18,j} = (p_\phi \cdot m_{i,18}) \gg 17$ |
| **S11_i** | 前向三分量力乘（`i` 路径） | 3 | 3× `DSP48E2`: $\mathbf{f}_{ij}^{(24)} = \lfloor \mathbf{n}_{ij} \cdot s_{18,i} / 2^{12} \rfloor$ |
| **S11a_j** | 反作用力正向乘（`j` 路径，Patch 4） | 3 | 3× `DSP48E2`（启用 `MREG`）纯正向乘：$\mathbf{p}_{ji} = \mathbf{n}_{ij} \cdot s_{18,j}$，截取 `[35:12]` |
| **S11b_j** | 反作用力截断后取反 + 上三角门控 | 0 | $\mathbf{f}_{ji}^{(24)} = -\lfloor \mathbf{n}_{ij} \cdot s_{18,j} / 2^{12} \rfloor$；若 `sym_diag_en=1` 且 $j \le i$，将双路增量置零 |
| **S12** | 9-bit 饱和桶形移位对齐 | 0 | 力移位 $f_{\text{sh}} = 79 + S_{\text{shift}} - 2 s_h - 3 e_{\text{half}}$，势移位 $p_{\text{sh}} = 44 + S_{\text{shift}} - s_h - e_{\text{half}}$，输出 64-bit 对齐增量（标度 $2^{67}$ / $2^{44}$） |
| **S13–S19 (`i`)** | 前向 64-bit 混合累加器 | 4 | 4× `DSP48E2` 低 48b 累加（`P <= (first?0:P)+C`）+ 16b `CARRY8` 进位扩展，末拍锁存至 `out_snap_*` |
| **S13–S19 (`j`)** | 反作用力输出至归约树 | 0 | 将 4×64-bit $\Delta \mathbf{f}_{ji}, \Delta \phi_{ji}$ 及伴随元数据 `(j_valid, j_idx)` 送入 `grape_j_reduce_tree` |

> **关键设计细节（Patch 4：为什么必须在截断后取反？）**
> 在二补码算术右移下，$\lfloor (-A)/2^{12} \rfloor = -\lceil A/2^{12} \rceil \neq -\lfloor A/2^{12} \rfloor$。若在 `DSP48E2` 乘法输入端直接对 $\mathbf{n}_{ij}$ 取负再右移截断，当 $A$ 不是 $2^{12}$ 的整数倍时会产生恒定 $-1\text{ ULP}$ 的不对称偏置，破坏等质量粒子对的总动量守恒。v4.0 在 **S11a_j** 先完成与前向路径完全一致的正向乘法并截取 `[35:12]`，再于 **S11b_j** 执行精确二补码取反，由此使等质量对满足**逐位精确的 $\mathbf{f}_{ij} + \mathbf{f}_{ji} \equiv \mathbf{0}$**（总动量误差 $0\text{ ULP}$，硬件实测 $|\Delta \mathbf{P}| \approx 2.6 \times 10^{-14}$）。

### 3.5 对角瓦片上三角门控（`sym_diag_en`）

当主控下发对角瓦片（`SYM_CTRL[1] = 1`，此时 $I$ 块与 $J$ 块为同一组粒子）时，流水线在 S11b 级实时比较当前 `j` 粒子全局索引 `j_idx` 与该管线锁存的 `i` 粒子索引 `i_idx`：
- 若 `i_en == 0`（尾批次空管线）或（`sym_diag_en == 1` 且 `j_idx <= i_idx`），则该对相互作用被门控清零；
- 仅当 `j_idx > i_idx` 时同时向 `i_acc` 与 `j_reduce_tree` 贡献有效增量。
由此避免了对角自作用项（$i=j$）与下三角重复累加，且硬件无需改变 `j_buf` 顺序扫描模式。

---

## 4. 252-DSP 两级归约树（`rtl/grape_j_reduce_tree.v`）

在每个时钟周期，全部 64 条流水线同时处理**同一个 `j` 粒子**对 64 个不同 `i` 粒子的反作用力。因此，必须先将 64 路 256-bit（4×64-bit）反作用力增量归约为单路 256-bit 总和，再写入 `j_acc` URAM：

$$
\Delta \mathbf{F}_j^{(\text{batch})} = \sum_{p=0}^{63} \Delta \mathbf{f}_{j, i_p}, \qquad \Delta \Phi_j^{(\text{batch})} = \sum_{p=0}^{63} \Delta \phi_{j, i_p}
$$

若使用纯 LUT / `CARRY8` 构造 64 路 256-bit 二叉加法树，需要 63 个 256-bit 加法器（共 252 个 64-bit 加法器），将额外消耗约 16,128 LUT 与 2,016 `CARRY8`，在 XCKU5P 上直接引发严重布线拥塞。

v4.0 设计了基于硬核 `DSP48E2` 的 2-cycle 64-bit 加法单元 **`grape_add64_dsp`**，以极低 LUT 代价构建全流水两级归约树：

1. **`grape_add64_dsp` 结构**：
   - **低 48 位**：配置 `DSP48E2` 为 `USE_MULT = "NONE"`、`USE_SIMD = "ONE48"` 模式，利用硬核 48-bit 加法器与内置输入/输出寄存器执行 $S[47:0] = A[47:0] + B[47:0]$ 并导出 `CARRYOUT[3]`（48-bit 进位）。
   - **高 16 位**：使用 2 个 `CARRY8` 完成 16-bit 高位相加与进位合并，总延迟精确为 **2 个时钟周期**。
2. **两级集群归约拓扑（总计 63 节点 × 4 分量 = 252 个 `grape_add64_dsp`）**：
   - **Level-1（簇内 8→1 归约）**：每个 Cluster 内部署 3 层二叉树（4+2+1 = 7 节点 × 4 分量 = 28 DSP/Cluster），8 个 Cluster 共消耗 **224 DSP**，延迟 $3 \times 2 = 6$ 周期，输出 8 路簇级反作用力总和。
   - **Level-2（簇间 8→1 归约）**：顶层部署 3 层二叉树（7 节点 × 4 分量 = **28 DSP**），延迟 $3 \times 2 = 6$ 周期，输出最终单路 256-bit $\Delta \mathbf{F}_j, \Delta \Phi_j$。
   - **总归约延迟**：精确 **12 个时钟周期**，吞吐量维持 **1 完整 `j` 更新 / 周期**，与仅用 fabric 的方案相比实测节省 **13,738 LUT 与 1,868 `CARRY8`**。

---

## 5. 32-URAM `j_acc` 累加器与 3-Tap RAW 前推（`rtl/grape_j_acc_uram.v`）

归约树每拍产出的 256-bit 更新值需对片上 32,768 个 `j` 粒子执行 **读-改-写（Read-Modify-Write, RMW）** 累加。v4.0 使用 32 颗 `URAM288`（4 路分量 × 8 颗 URAM = 1 MB，组成 `32K × 256-bit` 简单双端口阵列）实现 `grape_j_acc_uram`。

### 5.1 Patch 5 物理时序优化

针对 300 MHz 下 32K 深 URAM 地址链的关键路径（最初出现 `-0.113 ns` 违例），Patch 5 引入两项结构性改进：
1. **专用 `s0` 0-LUT 地址寄存级（`uram_raddr_s0`，`max_fanout = 16`）**：彻底切开 `rd_en ? rd_addr : upd_addr` 多路选择器到 URAM 地址引脚的组合路径。
2. **`(* ram_style = "ultra", cascade_height = 2 *)` + 内部 `OREG`**：将默认的 4 级 URAM 级联拆分为 2 级配对，节省约 `0.45 ns` 的 `CAS_OUT -> CAS_IN` 级联延时，并启用 URAM 硬核内部输出寄存器（`r_*_s2 <= r_*_s1`），在不增加任何 URAM 数量（保持精确 32 颗）的前提下使总读延迟规整为 **3 拍（`s0 -> s1 -> s2`）**。

### 5.2 3-Tap RAW（Read-After-Write）冒险前推机制

当瓦片粒子数极小（例如自检测试中 $N_J \in \{1, 2, 3\}$）或相邻批次边界连续命中同一 `j` 地址时，新一次读请求（`s0`）会在前一次写回（`s3`）尚未落入 URAM 阵列或刚写入同周期到达，从而形成 **距离 $d=1, 2, 3$ 的 RAW 数据冒险**。

`grape_j_acc_uram` 在 `s2` 级（加法器输入端）设置三级旁路前推多路器，优先级严格按时间从新到旧排列：`we_s3`（$d=1$）> `we_s4`（$d=2$）> `we_s5`（$d=3$）> `r_*_s2`（URAM 内部 `OREG` 读出值）：

```mermaid
gantt
    title grape_j_acc_uram 6 级 RMW 流水线与 3-Tap 前推时序（单位：时钟周期）
    dateFormat X
    axisFormat %s

    section 更新 A (地址 addr=k)
    s0 地址寄存 (uram_raddr_s0)     :a0, 0, 1
    s1 URAM 阵列读 (r_*_s1)         :a1, 1, 2
    s2 内部 OREG + 前推选择 (base)  :a2, 2, 3
    s3 64b 加法完成 & 写 URAM (we_s3):a3, 3, 4
    s4 前推寄存 (we_s4, d=2)        :a4, 4, 5
    s5 前推寄存 (we_s5, d=3)        :a5, 5, 6

    section 更新 B (同地址 addr=k, d=1)
    s0 地址寄存                     :b0, 1, 2
    s1 URAM 读 (旧值)               :b1, 2, 3
    s2 命中 hit_s3 -> 旁路 w_*_s3   :crit, b2, 3, 4
    s3 正确累加并写回 URAM          :b3, 4, 5
```

这种全硬件前推机制保证即便 $N_J = 1$（连续每拍写同一地址）也完全无需插入气泡，维持 **100% 满速率 RMW 吞吐**。

---

## 6. 11 状态主控 FSM 与多瓦片调度（`rtl/grape_top.v`）

`grape_top` 内置 11 状态主控有限状态机，负责协调整个瓦片的 `j_buf` 加载、`j_acc` 清零、`i` 批次预取/填充、流水线扫描、归约树排空以及双路结果写回：

| 状态编号 | 状态名 | 核心职责与转移条件 |
| :---: | :--- | :--- |
| `0` | `ST_IDLE` | 等待 `CTRL[0]=1` 启动脉冲；先做硬件参数校验（失败则置 `ERR_CODE=1` 并停留在 IDLE）；校验通过后清零周期计数器并进入 `ST_LOAD_J` |
| `1` | `ST_LOAD_J` | 启动读 DMA 从 `DDR_J_BASE` 加载 $N_J$ 个 `j` 粒子至 `j_buf`；当 `r_sym_en=1` 时**同步并行清零** `j_acc[0..N_J-1]`，完成后转 `ST_LOAD_I0` |
| `2` | `ST_LOAD_I0` | 加载首个 `i` 批次（最多 64 粒子）至影子组；若当前批次粒子数 $< 64$，转 `ST_PAD_I0`，否则转 `ST_PRIME_J` |
| `3` | `ST_PRIME_J` | 发出 `arr_i_bank_swap` 切换工作组，并对 `j_buf` 的 3-cycle 读管线进行预充，同时启动下一批次 `i` 后台预取，随后转 `ST_STREAM_RUN` |
| `4` | `ST_STREAM_RUN` | 以 1 粒子/周期满速将 `j_buf[0..N_J-1]` 广播至 64 条管线；同步并行执行上一批 `i_out` 写回与下一批 `i` 预取；末 `j` 发出后转 `ST_WAIT_NEXT`（仍有后续批）或 `ST_FINAL_WB`（末批） |
| `5` | `ST_WAIT_NEXT` | 等待下一批 `i` 预取与上一批 `i_out` 写回就绪（零气泡情况下仅停留极少周期），随后切换工作组回 `ST_STREAM_RUN` |
| `6` | `ST_FINAL_WB` | 等待最后一个 `i` 批次的 `out_snap_done` 并将其 32B/粒子结果写回 `DDR_OUT_BASE`；若 `r_sym_en=1` 则转 `ST_DRAIN_JACC`，否则置 `DONE=1` 回 `ST_IDLE` |
| `7` | `ST_ABORT_WT` | 响应 `CTRL[1]=1` 中止请求，安全排空在途 AXI4 DMA 事务后回到 `ST_IDLE` |
| `8` | `ST_DRAIN_JACC` | 对称模式专属：等待最后一次反作用力更新完全通过 12 级 `grape_j_reduce_tree` 与 3 级 `grape_j_acc_uram` 写回管线，确保 `j_acc` 数据 100% 落盘 |
| `9` | `ST_WB_JACC` | 对称模式专属：以精确 3-cycle 读延迟从 `j_acc[0..N_J-1]` 流式读出 $N_J \times 32\text{ B}$ 结果经写 DMA 写回 `DDR_JOUT_BASE`，并更新硬件 XOR-16 校验和；完成后置 `DONE=1` 回 `ST_IDLE` |
| `10` | `ST_PAD_I0` | 对尾批次（$N_I \bmod 64 \neq 0$ 或 $N_I < 64$）中未使用的管线槽位清零 `i_en=0`，防止残留粒子向 `j_acc` 注入虚假反作用力 |

### 6.1 32K 分块上三角多瓦片调度

当系统总粒子数 $N > 32{,}768$ 时，上位机将粒子划分为 $B = \lceil N / 32768 \rceil$ 个 32K 瓦片，仅调度上三角瓦片矩阵 $0 \le b_i \le b_j < B$（共 $B(B+1)/2$ 次调用）：
- **对角瓦片（$b_i = b_j$）**：配置 `SYM_CTRL = 0x3`（`sym_en=1, sym_diag=1`），硬件同时计算该瓦片内部全部 $i < j$ 对，且上位机将 `DDR_J_BASE` 直接指向 `DDR_I_BASE`，无需重复 H2C 传输。
- **非对角瓦片（$b_i < b_j$）**：配置 `SYM_CTRL = 0x1`（`sym_en=1, sym_diag=0`），单次遍历即可同时产出 $b_i$ 所受来自 $b_j$ 的力（`i_out`）以及 $b_j$ 所受来自 $b_i$ 的反作用力（`j_out`）。

以 $N = 65{,}536$（$B = 2$）为例，仅需 **3 次** FPGA 启动（2 次对角瓦片 + 1 次非对角瓦片），总计算周期比单向 v3.0 精确减半。

---

## 7. Vivado 2024.2 物理实现与时序收敛实录

默认发布版（`V4_SAFE`：64 双路径管线 @ 300 MHz，Vivado 2024.2 `Performance_ExtraTimingOpt` + `PostRoutePhysOpt`）在 XCKU5P 上的资源与时序实测如下：

### 7.1 资源利用率（`xcku5p-ffvb676-1-e`）

| 资源类型 | 已用数量 | 可用总量 | 利用率 | 主要归属 |
| :--- | ---: | ---: | ---: | :--- |
| **CLB LUTs** | 153,691 | 216,960 | 70.84% | 64 条管线控制/桶形移位 + XDMA/MIG |
| **CLB Registers (FF)** | 189,056 | 433,920 | 43.57% | 19 级流水线 + 归约树 + 3-Tap 前推 |
| **CARRY8** | 3,826 | 27,120 | 14.11% | `grape_add64_dsp` 高 16 位 + 管线低位加减 |
| **DSP48E2** | 1,475 | 1,824 | **80.87%** | 64×19 = 1,216 管线 DSP + 252 归约树 DSP + 7 控制/接口 DSP |
| **Block RAM (36Kb 等效)** | 139.5 | 480 | 29.06% | 32× `RAMB18E2` 共享 Chebyshev LUT + XDMA/MIG FIFO |
| **UltraRAM (URAM288)** | 48 | 64 | **75.00%** | 16× `j_buf` (512 KB) + 32× `j_acc` (1 MB) |

### 7.2 Patch 3 → Patch 5 时序收敛历程与 `-0.005 ns` 透明说明

| 迭代版本 | 关键改动 | WNS (ns) | TNS (ns) | WHS (ns) | 关键路径说明 |
| :--- | :--- | :---: | :---: | :---: | :--- |
| Patch 3 | 初始 64 管线 + 纯 LUT 归约树 | -0.342 | -18.6 | +0.011 | 归约树高扇出与布线拥塞 |
| Patch 4 | 252-DSP `grape_add64_dsp` + S11a/b 后截断取反 | -0.113 | -4.12 | +0.008 | 瓶颈转移至 `j_acc` URAM 4 级级联地址路径 |
| **Patch 5（发布版）** | `j_acc` `s0` 0-LUT 地址寄存 + `cascade_height = 2` | **-0.005** | **-0.482** | **+0.003** | **0 布线错误、0 DRC 错误** |

关于发布版比特流中残留的 **`WNS = -0.005 ns`（-5 ps）** 与 **`TNS = -0.482 ns`**（涉及 142 / 517,288 个时序端点）：
- **Top-1 路径定位**：位于 `grape_top` 批次控制逻辑的 `next_i_offset_reg[0] -> next2_batch_n_reg[8]/R`，这是一条在**批次切换期间相隔 24 个时钟周期以上才会被采样**的低频控制复位路径（非 300 MHz 数据通路）。
- **数据通路完整性**：全部 19 级 DSP 计算管线、252-DSP 归约树、32-URAM `j_acc` RMW 前推环路以及 DDR4/PCIe 数据通路在 300 MHz 下均为正裕量。
- **实测验证**：该比特流已在真实 XCKU5PMini 单板上通过全部自检测试与 64K 粒子长时积分，与离线 bit-exact C++17 参考仿真器保持 **0 ULP 逐位一致**。

---

## 8. 精度误差结构、能量漂移与 v4.1 展望

在 64K 粒子 Plummer 球长时积分（$T = 500\text{ NB}$，102,400 步）实测中，系统呈现以下数值特性（详见技术报告第 5.4 与 5.5 节）：
- **总动量守恒**：$|\Delta \mathbf{P}| \approx 2.6 \times 10^{-14}$（得益于 Patch 4 截断后取反，等质量对精确抵消）。
- **总能量漂移**：500 NB 结束时 $|\Delta E / E_0| = 2.35 \times 10^{-4}$，线性漂移斜率约 $+5.01 \times 10^{-7}/\text{NB}$。
- **物理归因**：通过 4 项 RTL 级对比实验证实，该微小正向能量斜率并非来自单向/双向截断不对称，而是由 **256 段 Chebyshev 插值残差（Term I）** 与 **S10/S11 定点向负无穷截断导致的非保守非中心切向力残差（Term II）** 在辛积分器下长期累积所致；而 $t \approx 300\text{–}380\text{ NB}$ 处的短暂能量回落已被证实为大 $N$ 自引力系统的真实负热容引力散射事件（6 组 FP64 与 RTL 独立实验复现）。
- **未来 `v4.1-sym` 方向**：在不增加 DSP 的前提下，将 S10/S11 截断改为 **对称零向舍入（Round-to-Nearest-Even / Round-Half-Away-From-Zero）** 并采用 512 段分段线性/二阶 LUT，可将 64K 长时能量漂移再压低约一个数量级。
