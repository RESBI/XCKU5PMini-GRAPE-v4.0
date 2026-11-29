# XCKU5PMini-GRAPE 板级 RTL2C 周期级建模与分析实战指南

> **适用平台**：AMD/Xilinx Kintex UltraScale+ `xcku5p-ffvb676-1-e`（Mini PCIe Gen3 x4 + 1 GB DDR4 x16 + 64×URAM288 + 1,824×DSP48E2）  
> **方法论定位**：总结在本项目 `XCKU5PMini-GRAPE-v2.0` 周期级 C++17 / Python 逆向转录验证、实板性能报告校准（误差 `< 0.02%`）以及架构重构预研中沉淀出的可复用工程法则。行为级 RTL2C 仿真用于高速探索微架构与捕获功能/吞吐瓶颈，**不等同于 Vivado `xsim` 门级仿真或布局布线时序签核**。

---

## 1. 两阶段非阻塞赋值（2-Phase NBA）建模铁律

Verilog 硬件中所有 `always @(posedge clk)` 内的 `<=` 在时钟上升沿同时采样旧值并统一更新；若直接用 C++ 按代码顺序覆写变量，会在不经意间引入“组合逻辑直通”或少算 1~2 拍流水线延迟，导致吞吐和排空窗口（`ST_DRAIN`）失真。

1. **严格拆分为 `eval()` 与 `commit()` 两阶段**：
   - 为所有时序状态定义成对结构体 `State cur, nxt;`。
   - `eval()` 仅读取 `cur`，计算组合逻辑与下一拍状态写入 `nxt`；`commit()` 在时钟沿末尾执行 `cur = nxt;`。
2. **精确区分三种片上存储器的读延迟特性**：
   - **`RAM32M`（分布式 RAM）**：异步读（0 拍组合延迟）+ 同步写；若 RTL 在输出端未打拍，读延迟为 0 拍，但会直接把 `T_RAM` 暴露在关键路径上。
   - **`RAMB18E2` / `RAMB36E2`（Block RAM）**：同步读 1 拍；启用输出寄存器 `DOA_REG=1` / `DOB_REG=1` 后为 **2 拍**（本板 v2.0 `S7..S8` 实为 2 拍读延迟）。
   - **`URAM288`（UltraRAM）**：根据 [DS922 数据手册](https://www.scribd.com/document/864336212/Ds922-Kintex-Ultrascale-Plus)，开启 `OREG_B = TRUE` 时 `-1` 级最高可达 `575 MHz`，需按实际配置精确建模 2~3 拍读延迟。
3. **不要轻信 RTL 头部注释的流水线深度**：
   - 实战踩坑：`grape_dsp_pipe.v` 文件头注释写着 `16-cycle`，但逐行核对寄存器后实际存在 **20 级寄存器**（`S1a/S1b`、`S6a/S6b`、`S9a/S9b`、`S10a/S10b`、`S11a/S11b` 均曾为修时序拆分过）外加 `grape_pipe_array.v` 的 **2 级广播树（`b1_*` → `cl_*`）**，总计 **22 拍**。RTL2C 必须以实际 `always @(posedge clk)` 级数为准。

---

## 2. 针对本板 DDR4 MIG + AXI SmartConnect 的延迟校准法则

在本板（PCIe XDMA + SmartConnect + DDR4-2400 x16 MIG）上，最容易导致周期级仿真严重失真的错误是**使用理想 `1-cycle` 内存响应模型**——这会使小粒子数（$N=1\text{K}\sim 8\text{K}$）的仿真吞吐虚高 **40%~100%**。

### 2.1 双参数等效突发握手延迟模型
将 DDR4 MIG + AXI SmartConnect 的读通道与写通道抽象为两个物理常量：
- `r_lat`：从 `ARVALID & ARREADY` 到首个 `RVALID` 返回的等效等待拍数；
- `w_lat`：从 `WLAST` 发出到 `BVALID` 响应返回的等效等待拍数。

通过与实板报告（`XCKU5PMiniGRAPEv2.0TechnicalReport.pdf`）在 $N=16\text{K}, 64\text{K}, 128\text{K}, 256\text{K}$ 四个采样点最小二乘拟合，得到本板在 **300 MHz** 下的校准参数为 **`r_lat = 88` 拍（~293.3 ns）、`w_lat = 76` 拍（~253.3 ns）**：

| 规模 $N$ | 实板实测总周期 | 校准 NBA 仿真周期 | 相对误差 |
|---|---|---|---|
| **16K** | 3,880,084 | 3,880,876 | `-0.020%` |
| **64K** | 55,890,461 | 55,895,647 | `-0.009%` |
| **128K**（2 J-blocks） | 221,644,822 | 221,623,372 | `+0.010%` |
| **256K**（4 J-blocks） | 884,842,576 | 884,673,683 | `+0.019%` |
| **4K 样本外验证**（30,001 步） | 14.47 Gpps | 14.49 Gpps | `+0.14%` |

### 2.2 跨主频探索时的物理纳秒缩放法则
当探索 250 MHz、333 MHz 或 350 MHz 新架构时，DDR4 颗粒本身的行激活/预充电与 MIG PHY 延迟在**纳秒尺度上近似恒定**，因此必须按主频比例缩放等效拍数，而非固定拍数不变：
- **250 MHz**（4.000 ns）：`r_lat ≈ 74`，`w_lat ≈ 64`；
- **300 MHz**（3.333 ns）：`r_lat = 88`，`w_lat = 76`；
- **333.3 MHz**（3.000 ns）：`r_lat ≈ 98`，`w_lat ≈ 84`。

---

## 3. 位精确算术建模与“软件掩盖硬件 Bug”防范

C++ 的 `int32_t` / `int64_t` 与 Verilog 的任意位宽向量（如 `18-bit`、`24-bit`、`36-bit`、`48-bit`）存在语义鸿沟，若直接用原生类型运算会漏掉关键溢出缺陷。

1. **强制使用显式掩码 `mask_u(bits)` 与符号扩展 `sext(val, bits)`**：
   - 每一次乘法、加减、移位与位切片后，必须立即按 RTL 声明的位宽截断并重新符号扩展，严禁让 C++ 64 位寄存器“顺带保留高位”。
2. **警惕“宿主机软件边界保护掩盖硬件 Bug”的假象**：
   - 本项目实测捕获的 **`BUG-01`**（`grape_dsp_pipe.v:466-468` `s11a_fx_full[34:11]` 丢弃符号位）之所以在实板测试中未暴露，仅因上位机 `GrapeSim.cs:633` 将 `mScale` 封顶在 `131072.0 / maxM`，使 `j_m18` 永远不超 $2^{17}$。一旦独立硬件验证输入 `j_m18 = 200,000`，Plummer 力场误差立刻从 `0.00165%` 炸裂至 `17.60%`。
   - 同样，**`BUG-02`**（`grape_dsp_pipe.v:444` 8-bit 有符号加法在 `scale_shift >= 50` 时回绕为负）在默认 `scale_shift = 0` 下完全隐身，只有通过全范围参数扫描（`0..63`）才能触发。
3. **四轴独立验证组合（推荐标配）**：
   - **轴 1（算术核）**：百万随机对 + 极端边界（`0`、`±1`、`INT32_MIN/MAX`、`j_m18 > 2^17`、`scale_shift=0..63`）+ Plummer 物理球与 FP64 牛顿真值比对。
   - **轴 2（系统 NBA）**：全状态机 + DMA + 流水线两阶段周期精确仿真，输出逐阶段周期占比（`Comp%`、`LoadJ%`、`ExposedIO%`、`Drain%`）。
   - **轴 3（AXI 协议模糊测试）**：专门针对非对齐长度、4 KB 边界切分、随机 `AWREADY/WREADY/ARREADY/RVALID` 背压与突发中段软复位做随机压力测试。
   - **轴 4（静态 RTL Linter）**：自动扫描同一 `always` 块重复 NBA（如 `LINT-01` `grape_top.v:406,411`）、隐式位宽截断与陈旧测试平台参数（如 `LINT-04`）。

---

## 4. 利用率拆解公式与瓶颈定位方法

在评估任何流水线改写或重构方案时，不应只看单一“总 Gpps”，而必须将总运行周期 $T_{\text{total}}$ 分解为四项正交分量：

$$
T_{\text{total}} = T_{\text{comp}} + T_{\text{load-j}} + T_{\text{exposed-io}} + T_{\text{drain}}
$$

- **有效流水线利用率**：$\eta = \dfrac{N^2}{P \cdot T_{\text{total}}}$，其中 $P$ 为物理流水线数。
- **有效计算占比**：$\eta_{\text{comp}} = \dfrac{T_{\text{comp}}}{T_{\text{total}}}$。
- **尾批填充效率（Batch Quantization Efficiency）**：$\eta_{\text{batch}} = \dfrac{N}{\lceil N / B \rceil \cdot B}$，其中 $B = P \times \text{VMP}$ 为单批并行 I 粒子数。

> **关键经验**：$\eta = \eta_{\text{comp}} \times \eta_{\text{batch}}$。当 $N$ 较小（如 1K~4K）时，盲目增大 $\text{VMP}$ 会拉大单批粒度 $B$，导致 $\eta_{\text{batch}}$ 暴跌（例如 80p×8-VMP 在 $N=2048$ 时需 4 批，尾批仅填满 20%）；而采用 **低 VMP（甚至 VMP=1）+ 零气泡连续流** 可同时把 $\eta_{\text{batch}}$ 和 $\eta_{\text{comp}}$ 推近 100%。

---

## 5. 从 RTL2C 反向约束物理资源与时序（KU5P `-1` 实战红线）

周期级仿真算出的峰值吞吐若无法在 `xcku5p-ffvb676-1-e` 上布通正 WNS，就毫无工程价值。在 RTL2C 架构探索阶段必须同步纳入四条物理红线：

| 物理约束维度 | KU5P `-1` 实测/手册红线 | 架构阶段避坑指南 |
|---|---|---|
| **LUT / DSP 黄金配比** | 整片 `216,960 LUT / 1,824 DSP` = **`118.9 LUT/DSP`** | v2.0 单管达 `184.8 LUT/DSP`，导致 80 管即撞 82.7% LUT / 97.5% CLB 触达墙；新架构应压至 **`≤ 80~100 LUT/DSP`**，优先吃满富余 DSP 与 BRAM |
| **LUT 与布线拥塞红线** | 建议全片 CLB LUT **`≤ 75%~80%`**，避免触发 [UG1292](https://docs.amd.com/api/khub/documents/zt_m~Kk8RO_0S6Nafnrwkg/content) Global Congestion Level 5+ | 外围固定壳（XDMA + DDR4 MIG + SmartConnect + URAM JBUF）已占 `~31,567 LUT`（14.55%），估算容量时必须先扣除固定壳 |
| **控制集与高扇出复位** | 参考 [UG949《Reducing Control Sets》](https://docs.amd.com/r/en-US/ug949-vivado-design-methodology/Reducing-Control-Sets)，UltraScale+ FF 原生高有效同步复位 | v2.0 Top-1 违例风险路径（`WNS=+0.028 ns`）92.14% 延迟来自低有效 `rstn` 的 118k 扇出与 `LUT1` 反相；**纯数据流水级严禁接复位** |
| **硬核 FMAX 与级联约束** | `-1 @ 0.85V` 下 BRAM `FMAX_WF_NC = 645 MHz`（[DS922](https://datasheet.lcsc.com/datasheet/pdf/a28692365bfddcbca2c994ac1c926f9d.pdf?productCode=C3278066)）、URAM `575 MHz`（[DS922](https://www.scribd.com/document/864336212/Ds922-Kintex-Ultrascale-Plus)） | DSP48E2 必须开启 `MREG=1, PREG=1`；每时钟区 DSP 列高仅 24 颗（[UG579](https://docs.amd.com/api/khub/documents/pTysoma4TYgNH95BrY1Sbw/content)），**严禁长链跨时钟区级联**（参考 [DS922 PDF](https://www.mouser.lt/pdfDocs/ds922-kintex-ultrascale-plus.pdf) 跨时钟区中心警告） |
