# XCKU5PMini-GRAPE-v4.0

[English](README.md) | **简体中文**

![精能冠 XCKU5PMini 开发板](docs/images/IMG_20261121_165633.jpg)

面向 **精能冠 XCKU5PMini** 开发板（AMD/Xilinx Kintex UltraScale+ `xcku5p-ffvb676-1-e`，`-1` 速度等级，PCIe Gen3 x4，板载 1 GB DDR4）实现的无碰撞天体物理 $N$ 体直接求和引力加速器工程（v4.0）。

v4.0 在 100% 兼容既有 XDMA PCIe、DDR4 MIG 与 BAR0 协议（关闭对称模式时完全兼容 v3.0 全矩阵模式）的前提下，利用**牛顿第三定律（$j>i$ 上三角对称双累加）**突破单颗芯片 DSP 物理上限：每条物理流水线共享昂贵的距离平方与融合切比雪夫插值核，同步产出 $i$ 粒子正向力与严格共线的 $j$ 粒子反作用力，并配合 **252 颗空闲 DSP48E2 构成的 64-bit 归约树**与 **32 颗 UltraRAM `j_acc` 累加器**实现高密度双累加。默认 `V4_SAFE` 档位仅用 **64 条物理流水线 @ 300 MHz** 即达成 **38.40 Gpps（1,459.2 GFLOPS）等效峰值**，同时将 CLB LUT 从 v3.0 的 78.59% 降至 **70.84%**、DSP 降至 **80.87%**（Vivado 2024.2 实测 `WNS = -0.005 ns`、`TNS = -0.482 ns`、`WHS = +0.003 ns`，0 布线错误、0 DRC 错误）。硅后实测 Plummer 球力 RMS 相对误差为 **0.0044%**，势能 RMS 误差为 **0.0026%**，$N=262{,}144$ 规模持续硬件吞吐达 **37.61 Gpps（1,429.3 GFLOPS，峰值效率 97.9%）**；在 64K 粒子 60,001 步（2.09 小时）超长冷坍塌生产中零校验错误跑通，并将总角动量漂移相对 v3.0 再降 **14.4 倍**（相对 v1.0 降 **295 倍**）、质心漂移相对 v3.0 压降 **3.90 倍**。

> [!WARNING]
> **功耗、供电与散热安全警告**
>
> 本工程默认 `V4_SAFE` 档位（64 管双累加 + 252 颗归约树 DSP + 48 颗 UltraRAM @ 300 MHz，DSP48E2 占用 80.87%，CLB LUT 占用 70.84%）在满载计算时动态功耗较高。实测在运行 64K 大规模长时模拟期间，板卡曾出现**严重发热并触发 FPGA 过热保护下线**的情况，同时板载供电电路（核心供电电感与电源芯片区域）也因疑似接近或超出持续负载能力而显著发烫。上板测试及长时模拟时，请务必通过 Vivado Hardware Manager 的 SYSMON 持续关注 FPGA 结温，并留意供电区域温度与机箱风道。
>
> 如果计划进行大规模、长时间连续模拟，建议提前评估改进散热方案，并**核查板卡核心供电是否能够安全承受 >15 W 的持续负载（保险起见）**；若散热或供电条件受限，可适当降低计算主频或减少连续满载时长。如需更换规格更高的散热器，请在确有必要且具备动手条件的前提下谨慎操作——**无论是长期过热、供电过载，还是更换散热器时的不当操作（如受力不均压损芯片、导热界面接触不良或短路周边元件），均有可能导致开发板永久损坏。**

---

## 1. 背景：东京大学 GRAPE 项目与本工程对标定位

**GRAPE（GRAvity PipE）** 是由东京大学杉本大一郎（Daiichiro Sugimoto）、牧野淳一郎（Junichiro Makino）、伊藤智义（Tomoyoshi Ito）、戎崎俊一（Toshikazu Ebisuzaki）及后续加入的泰地真弘人、福重俊幸、川井敦等学者自 1989 年发起的专用天体物理 $N$ 体超级计算机项目（[Sugimoto et al. 1990](https://www.singulium.org/paper?doi=10.1038%2F345033a0)；[Makino & Saitoh 2012, PTEP](https://academic.oup.com/ptep/article/2012/1/01A303/1568935)）。其核心思想是将引力 $N$ 体模拟中占绝大多数计算量的 $O(N^2)$ 成对引力求和卸载至专用硬件流水线，而将 $O(N)$ 轨道积分与调度留在通用宿主机中。

GRAPE 家族遵循经典的**奇偶世代分工**：
- **奇数代**（GRAPE-1 / 3 / 5 / 7 / 9-G5）：面向**无碰撞系统**（星系演化、暗物质晕、大尺度结构），仅计算引力加速度与势能（不含加加速度 Jerk），通常采用对数数制（LNS）换取高管线密度。
- **偶数代**（GRAPE-2 / 4 / 6 / 6A / 9-G6）：面向**强碰撞系统**（球状星团致密核心、双黑洞），采用高精度浮点/宽位宽定点硬件并支持四阶 Hermite 积分所需的 Jerk 计算。

**本工程（v4.0）的客观对标定位**：
- **功能与实现载体对标 GRAPE-5 / GRAPE-7**：v4.0 仅计算软化引力加速度 $\mathbf{a}_i$ 与势能 $\phi_i$，不含 Hermite Jerk 通路，属于无碰撞奇数代路线；在商用 FPGA 载体上对应 [GRAPE-7（Kawai & Fukushige 2006）](http://www.kfcr.jp/grape7-e.html)。但与历代单向全矩阵求和的 GRAPE 不同，v4.0 在 FPGA 内直接实现了牛顿第三定律成对双累加（每次求值产出 2 条有向交互）。
- **数值精度无严格一一对应的历史奇数代目标（介于 GRAPE-5/7 与 GRAPE-6 之间）**：v4.0 延续 32-bit 定点坐标与 18-bit 尾数切比雪夫 DSP48E2 核，实测力 RMS 相对误差进一步压低至 **0.0044%**（约 $4.4\times 10^{-5}$），比 GRAPE-5 / GRAPE-7（约 **0.3%**）高约 **68 倍**，同时通过共享归一化方向与截断后取反大幅改善了长时角动量守恒；但精度仍低于 GRAPE-6 / GRAPE-6A 面向碰撞系统的 FP32/FP64 级（$\sim 10^{-7}$ 含 Jerk）。

---

## 2. 核心指标与跨代际性能对比

### 2.1 本工程实测指标（默认 `V4_SAFE` 档位）

| 指标项 | v4.0 实测值（默认 `V4_SAFE` 档位） | 说明 |
| :--- | :--- | :--- |
| **目标硬件** | 精能冠 XCKU5PMini（`xcku5p-ffvb676-1-e`） | PCIe Gen3 x4（XDMA）+ 1 GB DDR4 |
| **计算阵列** | 64 条物理流水线 × 牛顿第三定律双累加（`VMP=1`） | 300 MHz 计算主频，等效峰值 **38.40 Gpps / 1,459.2 GFLOPS** |
| **片上资源占用** | LUT 70.84% · FF 43.57% · DSP 80.87% · BRAM 29.06% · URAM 75.00% | 1,475 颗 DSP48E2（含 252 颗归约树 DSP），48 颗 URAM |
| **实现与时序状态** | `WNS = -0.005 ns`（`TNS = -0.482 ns`，142/517,288 端点），`WHS = +0.003 ns` | Vivado 2024.2，0 布线错误、0 DRC 错误（详见 §2.3 说明） |
| **数值精度（Plummer $N=2{,}048, \epsilon=0.02$）** | Force RMS **0.0044%**（Max 0.0163%），Pot RMS **0.0026%** | 对比主机 IEEE-754 FP64；DMA XOR-16 校验匹配 |
| **多规模持续吞吐** | 16K: 34.60 · 64K: 37.08 · 128K: 37.43 · 256K: **37.61 Gpps** | 峰值效率 **90.1%–97.9%**；256K Wall 吞吐 **36.05 Gpps** |
| **长时稳定性（64K 60,001 步）** | 连续运行 **2.09 小时**，恒定 **37.08 Gpps**，`csum_fail = 0` | 累计 $2.577\times 10^{14}$ 次交互；末态 $\lvert\Delta\mathbf{L}\rvert = 3.72\times 10^{-6}$ |

### 2.2 与对标 GRAPE 世代及 v1.0 / v3.0 性能总览

为统一不同文献的算力口径，下表按**等效有向粒子对吞吐（Gpps）**及无碰撞标准 `38 ops/pair` 折算的 GFLOPS 列出对照：

| 系统 | 年份与器件形态 | 流水线 × 主频 | 理论峰值 (Gpps) | 等效峰值 (@38 ops) | 力 RMS 误差 | 典型板卡功耗 | 主机接口 |
| :--- | :--- | :--- | ---: | ---: | ---: | ---: | :--- |
| **[GRAPE-5](https://arxiv.org/pdf/astro-ph/9909116)**（整板） | 1999 · 8× G5 ASIC（0.5 µm） | 16 物理（96 VMP）@ 80 MHz | 1.28 Gpps | 48.6 GFLOPS* | ~0.3% | ~70 W | PCI (PHIB+Hlink) |
| **[GRAPE-6A](https://arxiv.org/pdf/astro-ph/0504407)**（单卡力模式） | 2005 · 4× G6 ASIC（0.25 µm） | 24 物理（48 VMP）@ 90 MHz | 2.30 Gpps† | 87.5 GFLOPS† | ~10⁻⁵% (FP32/64) | ~48 W | PCI 32b/33 MHz |
| **[GRAPE-7 M600](http://www.kfcr.jp/grape7-e.html)** | 2006 · 6× Cyclone II | 120 物理 @ 100 MHz | 12.00 Gpps | 456.0 GFLOPS | ~0.3% | 20–30 W | PCI-X / PCIe x4 |
| **[GRAPE-7 M800](http://www.kfcr.jp/grape7-e.html)** | 2006 · 4× Cyclone III | 128 物理 @ 170 MHz | 21.76 Gpps | 827.0 GFLOPS | ~0.3% | ~30 W | PCIe x16 |
| **[XCKU5PMini-GRAPE-v1.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v1.0)** | 2026 · 1× XCKU5P（17b LNS） | 64 物理（512 VMP）@ 300 MHz | 19.20 Gpps（实测 18.76） | 729.6 GFLOPS（实测 713.0） | 0.1440% | ~15–20 W | PCIe Gen3 x4 |
| **[XCKU5PMini-GRAPE-v3.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v3.0)** | 2026 · 1× XCKU5P（14-DSP $N^2$） | 112 物理（1-VMP）@ 300 MHz | 33.60 Gpps（实测 33.55） | 1,276.8 GFLOPS（实测 1,275.1） | 0.0046% | ~26–30 W（估测） | PCIe Gen3 x4 |
| **XCKU5PMini-GRAPE-v4.0** | **2026 · 1× XCKU5P（19-DSP N3L）** | **64 物理（双累加）@ 300 MHz** | **38.40 Gpps**（实测 **37.61**） | **1,459.2 GFLOPS**（实测 **1,429.3**） | **0.0044%** | **~24–28 W（估测）** | **PCIe Gen3 x4** |

*\*注：GRAPE-5 原论文按 `30 ops/pair` 记为 `38.4 GFLOPS`，按 `38 ops/pair` 折算为 `48.6 GFLOPS`。†GRAPE-6A 含 Jerk 按 `57 ops/pair` 记为 `131.3 GFLOPS`，纯力模式记为 `87.5 GFLOPS`。*

### 2.3 与本系列 v1.0 / v3.0 硅后实测专项对比

在完全相同的精能冠 XCKU5PMini 硬件平台上，v4.0 与 [XCKU5PMini-GRAPE-v1.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v1.0)、[XCKU5PMini-GRAPE-v3.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v3.0) 的同初值实测对照如下：

| 对比维度 | [v1.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v1.0)（64p LNS） | [v3.0](https://github.com/RESBI/XCKU5PMini-GRAPE-v3.0)（112p $N^2$） | v4.0（64p N3L 双累加） | v4.0 相对 v3.0 / v1.0 变化 |
| :--- | ---: | ---: | ---: | :--- |
| **等效峰值吞吐** | 19.20 Gpps | 33.60 Gpps | **38.40 Gpps（1,459.2 GF）** | 较 v3 **+14.3%**，较 v1 **2.00×** |
| **$N=16\text{K} / 64\text{K} / 256\text{K}$ 实测** | 17.24 / 18.67 / 18.76 | 32.82 / 33.39 / 33.55 | **34.60 / 37.08 / 37.61 Gpps** | 较 v3 **+5.4%–12.1%**，较 v1 **2.00×** |
| **片上资源（LUT / DSP / URAM）** | 82.3% / 0.16% / 50% | 78.6% / 86.4% / 50% | **70.8% / 80.9% / 75%** | LUT 降 7.8%，DSP 降 5.5% |
| **Plummer Force / Pot RMS** | 0.1440% / 0.0894% | 0.0046% / 0.0026% | **0.0044% / 0.0026%** | 截断后取反抵消相干负偏置 |
| **64K 60,001 步墙钟耗时** | 3.94 h（14,167.5 s） | 2.24 h（8,050.9 s） | **2.09 h（7,509.9 s）** | 较 v3 快 **1.07×**，较 v1 快 **1.89×** |
| **64K 末态角动量漂移 $\lVert\Delta\mathbf{L}\rVert$** | $1.10\times 10^{-3}$ | $5.35\times 10^{-5}$ | **$3.72\times 10^{-6}$** | 较 v3 优 **14.4×**，较 v1 优 **295×** |
| **64K 末态质心位移 $\lVert\Delta\mathbf{r}_{\text{COM}}\rVert$** | **0.0438** | 3.2336 | **0.8299** | 较 v3 降 **3.90×**（$K_{\text{COM}}$ 降 **14.6×**） |
| **64K 末态总能漂移 $\Delta E/\lvert E_0\rvert$** | $+4.49\times 10^{-5}$（偶发过零） | $+2.20\times 10^{-4}$ | $+2.35\times 10^{-4}$ | 与 v3 持平，均远优于 $10^{-3}$ 门槛 |
| **64K 长期内能斜率（$t\ge 50$）** | $+1.18\times 10^{-6}/t$ | **$+1.74\times 10^{-7}/t$** | $+5.01\times 10^{-7}/t$ | 较 v1 优 **2.35×**，略高于 v3（详见下方说明） |

> [!NOTE]
> **关于时序余量与 64K 能量漂移的客观说明**
>
> - **时序状态（`WNS = -0.005 ns`，`TNS = -0.482 ns`）**：终版 300 MHz 签核存在 5 ps（等效 299.55 MHz）的建立时间负余量，但解剖 Top-1 路径（`next_i_offset_reg[0] -> next2_batch_n_reg[8]/R`）可见其仅在批次边界切换、功能上为 24+ 拍多周期路径；在常温实板上累计 90,006 次运行（含 4K 30K 步与 64K 60K 步）均保持 `csum_fail = 0`。若需 Vivado 报告全绿签核，可在 XDC 中为 `next2_*` 补充多周期约束或将主频微调至 295 MHz。
> - **长时能量偏移（末态 $\Delta E/|E_0| = +2.35\times 10^{-4}$，扣质心内能斜率 $+5.01\times 10^{-7}/t$）**：v4.0 的 64K 扣质心内能斜率优于 v1.0（2.35×），但略高于 v3.0（$+1.74\times 10^{-7}/t$）。这是因为 v3.0 的全矩阵均匀负偏置场近似保守场（做功几乎全部进入可剥离的质心平动动能 $K_{\text{COM}}$），而 v4.0 在 82% 等质量对实现 0-ULP 抵消后，残留在 18% 异质量跨类对上的非对称截断与 `i_acc`/`j_acc` 累加顺序差异引入了极微弱的非保守残差（总能末态仍与 v3.0 持平）。完整的时序路径解剖、误差数学推导与位精确数值实验请查阅 [中文技术报告](docs/XCKU5PMini_GRAPE_v4.0_Technical_Report_CN.pdf) 第 4 节与第 5.3–5.5 节。

---

## 3. 架构概览

v4.0 保留 125 MHz XDMA、DDR4 MIG 与 300 MHz 计算核心三时钟域设计，将计算拓扑升级为**上三角（$j>i$）成对双累加架构**：

- **19-DSP48E2 双路共享管线**：每条物理管线共享 S1–S9 的块指数归一化、3-DSP 距离平方级联、2:1 共享 `RAMB18E2` 真双口 ROM 与 2-DSP 融合切比雪夫插值，仅在 S10–S11 新增 5 颗 DSP48E2 同步计算 $j$ 粒子反作用力（采用先正乘截断、后补码取反，使全部等质量粒子对实现严格 0-ULP 牛顿第三定律抵消），以 +21% 的单管 DSP 成本换取 **2.0× 等效算力**。
- **252-DSP 卸载两级 64-bit 归约树（`grape_add64_dsp.v` / `grape_j_reduce_tree.v`）**：每拍 64 条管线针对同一广播粒子 $j$ 产出 64 组 4×64-bit 反作用力增量，利用片上空闲 DSP48E2（`ONE48` + 16-bit `CARRY8`）构建 8 簇内 $8\to 1$（224 颗）与簇间 $8\to 1$（28 颗）两级全流水归约树，实测节省 13,738 个 CLB LUT。
- **32K 统一分块 48-URAM 读写引擎（`grape_j_acc_uram.v`）**：将 64 颗 UltraRAM 中的 48 颗划分为 16 颗 `j_coord`（512 KB，32,768 颗粒子）与 32 颗 `j_acc`（1 MB，32,768 × 256-bit），配合 `s0` 地址寄存、`cascade_height=2`、内部 `OREG` 及 $d=1,2,3$ 三级 RAW 前递，在 300 MHz 下完成单拍读-改-写累加。

```mermaid
flowchart LR
    Host["主机上位机<br/>GrapeHost / GrapeSim"]
    subgraph FPGA["精能冠 XCKU5PMini (xcku5p-ffvb676-1-e)"]
        XDMA["XDMA PCIe Gen3 x4<br/>125 MHz · BAR0 CSR"]
        SC["AXI SmartConnect"]
        DDR["MIG DDR4 1 GB<br/>(i/j 粒子 + i_out + j_out)"]
        subgraph CORE["grape_top (300 MHz 牛顿第三定律双累加核心)"]
            DMA["128-bit 全双工 AXI4 DMA<br/>64-Beat · 4KB 安全 · XOR-16"]
            JCOORD["16×URAM j_coord<br/>32K × 128-bit"]
            ARR["64 × 19-DSP 双路管线 (8 簇×8)<br/>共享核 · i_acc 片内累加 + j 反作用力"]
            TREE["252-DSP 两级 64-bit 归约树<br/>64→8→1 (12 拍全流水)"]
            JACC["32×URAM j_acc (1 MB)<br/>32K×256b · OREG · 3 级 RAW 前递"]
        end
    end

    Host <-->|PCIe Gen3 x4| XDMA
    XDMA <--> SC
    SC <--> DDR
    XDMA -->|AXI4-Lite CSR| CORE
    SC <-->|128-bit AXI4| DMA
    DMA --> JCOORD --> ARR
    ARR -->|i_out| DMA
    ARR -->|64 路 j 增量| TREE --> JACC -->|j_out| DMA
```

*关于 19-DSP 双路微架构、252-DSP 归约树、32-URAM 3 级前递及成对双累加角动量守恒数学证明的完整细节，请参阅 [架构设计文档](docs/ARCHITECTURE_CN.md)。关于新增 BAR0 寄存器（`0x54 SYM_CTRL`、`0x58 DDR_JOUT_BASE`）、32K 分块上三角/非对角调度与二进制格式，请参阅 [软件通讯协议文档](docs/PROTOCOL_CN.md)。*

---

## 4. 从建工程到上板运行的完整流程

### 4.1 环境准备

- **FPGA 工具链**：AMD/Xilinx **Vivado 2024.2**（建议宿主机内存 $\ge 16\text{ GB}$；脚本默认 `-jobs 1` 以避免 Windows 下多进程内存波动）。
- **主机系统与驱动**：Windows 10/11 x64，已安装 Xilinx XDMA Windows 驱动（已验证兼容 `XDMA.sys 2017.4` 及后续版本）。
- **上位机编译环境**：Windows 自带 .NET Framework 4.x 编译器（`%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe`），无需 Visual Studio。
- **离线验证与绘图（可选）**：`iverilog` / `vvp`（用于全模块未改写 RTL 仿真 `sim/tb_grape_v4_full.v`）、`g++`（C++17，用于 `verif/verify_v4_rtl2c_nba.cpp`）及 Python 3.9+（`numpy`、`matplotlib`）。

---

### 4.2 创建 Vivado 工程与生成比特流

v4.0 提供 `scripts/create_project.tcl`（仅建工程）与 `scripts/build.tcl`（建工程 + 综合 + 实现 + 比特流），支持三种档位：

| 档位 (`-tclargs`) | 物理管线 × 模式 | 计算主频 | 等效峰值（38 ops/对） | 适用场景 |
| :--- | :--- | :--- | :--- | :--- |
| **`V4_SAFE`（默认）** | **64 × 双累加** | **300 MHz** | **38.40 Gpps / 1,459.2 GFLOPS** | 默认实测版（LUT 70.84%，DSP 80.87%，0 DRC 错） |
| **`V4_FAST`** | 64 × 双累加 | 333 MHz | 42.67 Gpps / 1,621.3 GFLOPS | 高频探索档位（`-1` 器件不保证收敛） |
| **`V4_OPT`** | 72 × 双累加 | 300 MHz | 43.20 Gpps / 1,641.6 GFLOPS | 探索档位（LUT/布线拥塞压力较高） |

在仓库根目录打开 PowerShell，按实际 Vivado 路径运行：

```powershell
# 方式 A：仅创建 Vivado 工程（可在 GUI 中检视 Block Design 与约束）
D:\Xilinx\Vivado\2024.2\bin\vivado.bat -mode batch -source scripts\create_project.tcl -tclargs V4_SAFE

# 方式 B：一键建工程、综合、实现并导出比特流（默认 V4_SAFE）
D:\Xilinx\Vivado\2024.2\bin\vivado.bat -mode batch -source scripts\build.tcl -tclargs V4_SAFE
```

**常用构建维护脚本**：
- **增量重建**：修改 RTL 后运行 `scripts\rebuild.tcl`（默认 `V4_SAFE` + `AltSpreadLogic_high`）。
- **断点续跑与后布线精调**：`scripts\resume_impl.tcl` 用于续跑实现；`scripts\polish_wns_and_bitgen.tcl` 用于在已布线检查点上执行原地物理优化与比特流导出；`scripts\fix_drc_and_bitgen.tcl` 用于独立 DRC 复核与出包。

---

### 4.3 烧录比特流与 PCIe 枚举

> 仓库已在 `bitstreams/grape_pcie_top.bit`（JTAG 烧录）与 `bitstreams/grape_pcie_top.bin`（QSPI Flash 固化）内置签核完成的默认 `V4_SAFE`（64 管双累加 @ 300 MHz）预编译比特流。若无需修改 RTL，可跳过 §4.2 直接烧录。

1. 将精能冠 XCKU5PMini 插入主板 PCIe 插槽，连接 JTAG 下载器并确保辅助供电可靠。
2. 运行烧录脚本：
   ```powershell
   D:\Xilinx\Vivado\2024.2\bin\vivado.bat -mode batch -source scripts\program.tcl
   ```
3. **重枚举 PCIe 设备**：JTAG 热加载后请**热重启（Restart，勿断电关机）Windows**，或在管理员 PowerShell 中执行 `pnputil /scan-devices`，在设备管理器中确认 Xilinx XDMA 设备就绪。

---

### 4.4 离线 RTL / RTL2C 验证与板级自检

#### （1）离线全模块 RTL 仿真与 C++17 RTL2C 验证（上板前可选）

```powershell
# 1. C++17 上三角双累加算术与周期验证
g++ -O3 -std=c++17 verif\verify_v4_rtl2c_nba.cpp -o verif\verify_v4_rtl2c_nba.exe
verif\verify_v4_rtl2c_nba.exe

# 2. Icarus Verilog 全模块未改写 RTL 仿真（含 DSP48E2/URAM288 行为模型）
iverilog -g2012 -I rtl -o sim\tb_v4.vvp verif\unisims_sim_models.v rtl\grape_add64_dsp.v rtl\grape_dsp_pipe.v rtl\grape_pipe_pair.v rtl\grape_j_reduce_tree.v rtl\grape_j_acc_uram.v rtl\grape_pipe_array.v rtl\grape_axi_dma.v rtl\grape_top.v sim\tb_grape_v4_full.v
vvp sim\tb_v4.vvp
```

#### （2）轻量级板级自检（`GrapeHost.exe`）

```powershell
powershell -ExecutionPolicy Bypass -File sw\GrapeHost\build_sw.ps1
sw\GrapeHost\GrapeHost.exe 16384
```

正常输出应包含 `ID=0x47525035`、`VER=0x00040000`、`64 pipes x 1-way VMP @ 300 MHz (Profile 41)`、`DMA Checksum: EXACT MATCH` 与 `PHYSICS CHECK: PASS`。

---

### 4.5 上位机模拟引擎（`GrapeSim.exe`）使用指南

`GrapeSim.cs` 自动检测 `VER=0x00040000` 并启用 32K 分块上三角/非对角牛顿第三定律双累加调度（同时向下兼容 v3/v2/v1）：

```powershell
# 1. 编译上位机
powershell -ExecutionPolicy Bypass -File sw\GrapeHost\build_sim.ps1

# 2. 精度验证与多规模基准测试（16K / 64K / 128K / 256K）
sw\GrapeHost\GrapeSim.exe --verify --benchmark 16384
sw\GrapeHost\GrapeSim.exe --benchmark 65536
sw\GrapeHost\GrapeSim.exe --benchmark 131072
sw\GrapeHost\GrapeSim.exe --benchmark 262144

# 3. 运行 4K 快速试产（30,001 步，约 45 秒）与 64K 超长生产
sw\GrapeHost\GrapeSim.exe --config configs\collapse_4k_fast.ini
sw\GrapeHost\GrapeSim.exe --config configs\collapse_64k_ultra.ini --override simulation.t_end=600.0

# 4. 从断点续算或切换 CPU FP64 对拍
sw\GrapeHost\GrapeSim.exe --restart out\collapse_64k_ultra\collapse64k_latest.bin
sw\GrapeHost\GrapeSim.exe --config configs\collapse_4k_fast.ini --backend cpu

# 5. 一键基准 + 模拟 + 诊断绘图流水线
powershell -ExecutionPolicy Bypass -File scripts\run_pilot_production.ps1 -Config configs\collapse_64k_ultra.ini
```

---

## 5. 目录结构与文档索引

```text
XCKU5PMini-GRAPE-v4.0/
├── README.md                                          # 英文 README
├── README_CN.md                                       # 中文 README（本文档）
├── LICENSE                                            # MIT License
├── bd/                                                # Vivado Block Design 脚本 (grape_bd.tcl)
├── bitstreams/                                        # 预编译 V4_SAFE (64p @ 300 MHz) 比特流 (.bit / .bin)
├── configs/                                           # GrapeSim INI 模拟配置文件 (4K / 8K / 64K / 128K)
├── constrs/                                           # 引脚、时序与物理约束 (grape.xdc / grape_v3_floorplan.xdc)
├── docs/
│   ├── ARCHITECTURE.md                                # 硬件架构、数学原理与误差结构文档 (EN)
│   ├── ARCHITECTURE_CN.md                             # 硬件架构、数学原理与误差结构文档 (CN)
│   ├── PROTOCOL.md                                    # 主机-FPGA 通讯、双累加调度与文件协议 (EN)
│   ├── PROTOCOL_CN.md                                 # 主机-FPGA 通讯、双累加调度与文件协议 (CN)
│   ├── XCKU5PMini_GRAPE_RTL2C_CycleSim_Guide.md       # RTL2C 周期精确仿真指南
│   ├── XCKU5PMini_GRAPE_v4.0_Technical_Report_EN.pdf  # 完整技术报告 (EN)
│   ├── XCKU5PMini_GRAPE_v4.0_Technical_Report_CN.pdf  # 完整技术报告 (CN)
│   └── images/
│       ├── IMG_20261121_165633.jpg                    # 精能冠 XCKU5PMini 头图实拍
│       ├── IMG_20261121_165128.jpg                    # 精能冠 XCKU5PMini 整板实拍
│       └── IMG_20261128_181800.jpg                    # XCKU5P 芯片与板载 DDR4 特写
├── rtl/                                               # Verilog RTL (双路管线、252-DSP 归约树、32-URAM j_acc、DMA、顶层)
├── scripts/                                           # Vivado 建工程/构建/精调/烧录 TCL、LUT 生成与批处理脚本
├── sim/                                               # Verilog Testbench (tb_grape_top.v / tb_grape_v4_full.v)
├── sw/
│   ├── GrapeHost/                                     # C# 上位机 (GrapeHost.cs / GrapeSim.cs) 与编译脚本
│   └── grape_golden.py                                # Python 参考模型
└── verif/                                             # C++17 RTL2C 验证与 UNISIMS 行为级仿真模型
```

---

## 6. 许可证与声明

本项目基于 [MIT License](LICENSE) 开源发布。

本项目由 **Resbi** 策划监制，**Gemini Neon** 规划实施，**Claude Sonnet 5.5** 参与修改与 debug。
