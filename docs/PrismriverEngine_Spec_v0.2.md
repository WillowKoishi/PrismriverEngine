# PrismriverEngine 架构与声学技术文档（v0.2 工程落地版）

**适用代码基线**：`prismriver-core` / `prismriver-openal` / `prismriver-studio` / `prismriver-bench`（Gradle `0.2.0-SNAPSHOT`，构建 JDK 21，编译目标 **Java 17 字节码**）  
**音频规格**：48 kHz 立体声 Float32，默认 DSP 块大小 `256 frames`（每块实时预算 `5.333 ms`）  
**首个校准车型**：CRH380AL-6041L（参考 PWM 模板 `crh380a_2501_2513_reference`，`transferability: unverified`）

---

## 1. 设计原则与硬性约束

1. **引擎泛用、数据驱动**：`prismriver-core` 不依赖 Minecraft、NeoForge、LWJGL 或 Swing，也不在核心 DSP 中写死特定车型分支；车型差异全部由 JSON `VehiclePreset` 与运行时物理快照驱动。
2. **硬实时与零分配**：稳态音频回调路径严禁 `new`、装箱、阻塞锁与文件 I/O，全链路实测堆内存分配为 **0 bytes / 100 blocks**。
3. **近似诚实与数据溯源**：定位为“小而美、可参数化、可复现的实时声场近似”，所有估算参数保留 `ESTIMATED` / `TUNED` 与 `unverified` 溯源标记，不将主观调音听感标称为物理实测认证。

---

## 2. 七大声源总线与程序化 DSP 模型

所有声源归入 `SourceBus` 7 条独立总线，支持独立静音（Mute）、独奏（Solo）与增益覆盖：

| 总线枚举 | 中文名 | 核心合成类 | 声学实现要点 |
|---|---|---|---|
| `ELECTROMAGNETIC` | VVVF 电磁 | `ElectromagneticSource` | 异步电机 `MotorState` 解耦机械转速与定子基频（含转差率），支持 `OFF / HOLD_EXCITED / TRACTION / COASTING / REGEN_BRAKING`；4 阶段 PWM 状态机（`async_400 → async_1000 → sync_3 → sync_1`）带滞回与等功率淡变，叠加基频谐波、边带表、3 阶连续 Biquad 结构共振峰与 Nyquist 软截断 |
| `MOTOR_MECHANICAL` | 电机机械 | `MotorMechanicalSource` + `TransientEventSource` | 转子不平衡、轴承阶次、空气弹簧低频悬挂共鸣、牵引冷却风机、空压机启停脉动与卸荷排气声、过道岔双轮对金属冲击 |
| `GEARBOX` | 牵引齿轮箱 | `GearboxSource` | 按齿轮齿数与传动比生成 1/2/3 次啮合谐波，随转矩负载缩放并通过连续 Biquad 箱体共振峰滤波 |
| `WHEEL_RAIL` | 轮轨滚动 | `WheelRailSource` | 低/中/高三频段速度幂次滚动噪声、带 ±3.5% 随机轨距与力度抖动的钢轨接头冲击、曲线轮缘粘滑啸叫（3 模态非谐振振荡器 + 摩擦带通） |
| `AERODYNAMIC` | 气动风噪 | `AerodynamicSource` | 车体 / 转向架舱 / 车顶受电弓（含涡脱斯特劳哈尔窄带）三套独立参数化气动；采用 **3 路互不相关二阶 Ornstein-Uhlenbeck 随机游走涡旋** 独立调制低/中/高频段 + 块级中心频率呼吸，彻底消除周期 LFO 规律感 |
| `AUXILIARY` | 客室空调 | `AuxiliarySource` | 客室/驾驶室常驻空调风道与辅助设备低频底噪 |
| `AMBIENT` | 环境声景 | `AmbientSource` + `TransientEventSource` | 非周期双尺度随机自然阵风、高架箱梁低频共鸣、声屏障中高频反射、站台雨棚混响、隧道封闭轰鸣；车外静止听音时列车诱发环境层按 $(10/(d+10))^2$ 随距离衰减，防止远处高速车抬高站台底噪；进出隧道按 $(v/90)^{2.5}$ 触发平滑压力波与客室瞬时耳压低通阻尼 |

---

## 3. 四大声场路由与多车混音架构

### 3.1 客室局部路由（`CabinTransfer`）
- 通过 `LocalSourceResolver` 按 **「拓扑跳数 ≤ 1 + 物理距离上限」** 解析本车厢与相邻连挂车厢，实现 **O(1)** 复杂度（16 节与 128 节耗时一致），动态解编/重联实时更新邻接。
- 每节车厢可独立配置 `CarbodyAcousticProfile`：区分本车 VVVF 衰减（`cabinVvvfGain`）、地板结构传声、车底空气传声、车体激励与贯通道邻车传声。
- 后级接入连续状态 **低/中/高三段可调 EQ** 与 **能量归一化立体声混响器（`StereoReverb`）**（`sqrt(1 - fb²)` 反馈增益补偿 + 恒功率干湿平衡 + 关断淡出自动清残尾），最终通过 **平滑包络防削波限幅器（`SoftLimiter`）** 输出。

### 3.2 独立驾驶室路由（`DriverCabTransfer`）
- 使用独立的高通/低通牵引滤波器与前风挡气动带通平衡，不复用客室链路，反映 1 号车头更直接的鼻尖风噪与牵引声感。

### 3.3 车外有限移动线声源（`FiniteLineSource`）
- **弯道几何与固定锚点 LOD**：
  - 最近距离逐车厢遍历实际车体中心线段，彻底解决 90° 大弯道或折返线用首尾直线弦误判 LOD 的问题。
  - 8 个声源槽使用按各车实际长度累计弧长映射的**固定纵向锚点**，在 `LOD 8 ↔ 4 ↔ 1 ↔ 0` 切换（带 10 m 滞回）时锚点永不瞬移，经平滑权重与连续 RMS 归一化实现无爆音切换。
- **牵引簇聚合（`TractionClusterAggregator`）**：按 `(bogieProfileId, tractionMode, frequencyCluster)` 聚类（3% 容差），保留混装转向架与空转打滑独立频谱，中远距按主导占比三档策略（≥80% / 50–80% / <50%）自动折叠。
- **三种可热切换多普勒策略**：`HYBRID`（默认：谐波振荡器 + 宽带 4 点 Cubic Hermite 延迟线）、`OSCILLATOR_DOPPLER`、`DELAY_LINE_DOPPLER`。后 4 段宽带读头施加 `2833 样本 (~59 ms)` 质数去相关偏移，消除段间梳状条纹；循环回绕/脱离裁剪时清空延迟线并平滑淡入。
- **车外分速域听感平衡**：`0–35 km/h` 低速由 VVVF 与机械声清晰主导；`35–85 km/h` 按余弦平方陡峭衰减；`> 80 km/h` VVVF 降至底限（默认 `0.008`，约 `-42 dB`），完全让位于气动风噪与轮轨滚动声。

### 3.4 统一接口、多车混音与车内两车交会
- **统一渲染接口 `AudioBlockRenderer`**：`PrismriverEngine`、`MultiVehicleAudioMixer`、`TrainMeetingCoupler` 统一实现该接口，可直接驱动 `OpenAlStreamingOutput` 与 `JavaSoundOutput`。
- **多车线性混音（`MultiVehicleAudioMixer`）**：线性振幅域累加 + 单一主限幅器；构造/注册时校验采样率/块长一致性并拒绝重复实例；自动仅在主车辆启用共享自然风/旷野底噪，避免多车底噪叠加；配合 `PrismriverEngine(..., long instanceSeed)` 实现同种子可复现、不同列车自动去相关。
- **车内两车交会耦合器（`TrainMeetingCoupler`）**：将本车客室/驾驶室引擎与对向车外引擎（以听者为原点的相对坐标系 + 真实双向多普勒）在线性域耦合；对向车外声经 24 dB/oct 隔声窗低通滤波与左右窗声像偏置进入车内，并叠加 48 kHz 音频时钟驱动的无爆音头/尾交会压力波、非周期侧壁湍流、车厢间距脉动（$f_{\text{gap}} = v_{\text{rel}}/L_{\text{car}}$）以及常驻干湿交叉淡化瞬时耳压阻尼。

---

## 4. 实时并发与 OpenAL 生命周期

- **物理快照交换**：`TripleBufferSnapshotExchange` 无锁 3 槽三缓冲，配合最高 `150 ms` 航位推算外推，平滑吸收 Minecraft 20 TPS 刷新与短时主线程卡顿。
- **总线控制并发**：`PrismriverEngine` 的总线静音/独奏/增益采用不可变 `BusControlSnapshot` 原子发布，音频线程每块单次读取，严格满足 Java 内存模型（JMM）且零堆分配。
- **OpenAL 线程所有权（`OpenAlStreamingOutput`）**：
  - `HOST_MANAGED`（默认，Minecraft/NeoForge 推荐）：所有 AL 调用严格在宿主音频线程同步执行，跨线程调用显式抛出异常。
  - `DEDICATED_THREAD`（独立后端）：单一工作线程全权执行 `ContextBinder` 绑定、初始化、推流、销毁与解绑。
  - 具备幂等启停、部分初始化失败零泄漏回滚、暂停/恢复、设备重载、安全退出（join 超时不跨线程删缓冲）与限频错误诊断。

---

## 5. CRH380AL-6041L 当前默认参数摘要

完整配置见 [crh380al_6041l.json](prismriver-core/src/main/resources/presets/crh380al_6041l.json)，所有工程估算值均保留 `ESTIMATED` 标记，调音参数标注为 `TUNED`：

| 分类 | 关键默认参数 |
|---|---|
| **默认环境与编组** | 16 编组（14M2T，56 台牵引电机，25 m/节），默认环境与出隧道环境均为 `VIADUCT`（高架桥） |
| **客室隔声与混响** | `cabinVvvfGain=0.05`、结构传声 `0.27`、空气传声 `0.40`、邻车 `0.05`；三段 EQ `Low +5.2 dB @ 185 Hz`；混响 `Wet=0.85 / Room=0.70 / Damp=0.80 / Width=0.98` |
| **气动与环境** | 车体 `K=0.71`（低 `0.88`/中 `0.64`/高 `0.16`/压力波 `0.62`），转向架 `0.29`，受电弓 `0.22`（涡脱 `6.4`）；自然风 `0.15`、高架 `0.35`、声屏障 `0.35`、隧道轰鸣 `0.30`、洞口冲击 `1.04`、耳压深度 `0.57`（恢复 `1.18 s`）、电弧 `0.04` |
| **机械与轮轨** | 齿轮箱总增益 `0.21`（箱体共振 `1088 Hz / 5.6 dB`）；空气弹簧 `0.29`、风机 `0.09`、道岔 `0.62`；轮轨粗糙度 `0.48`、接头 `0.08`、啸叫 `0.36 @ 2680 Hz` |
| **车外站台算法** | 默认站台距离 `5.0 m`；低速 VVVF `1.02`，`35→85 km/h` 衰减至底限 `0.008`；多普勒强度 `0.25`、车外气动 `5.00`、车外轮轨 `4.00`、车厢节拍 `0.11` |

---

## 6. 实测验证与性能数据

> 测试环境：Windows / JDK 21（目标 Java 17 字节码），命令 `.\gradlew.bat :prismriver-bench:run`，48 kHz / 256 samples（实时预算 `5.333 ms`）。

- **自动化验收**：**88 / 88 项全部 PASS**。
- **稳态堆内存分配**：客室（RAW/TUNED）、驾驶室（RAW/TUNED）、车外（RAW/TUNED）、两车交会耦合器共 7 条路径均为 **0 bytes / 100 blocks**。
- **关键声学实测**：
  - 站台 VVVF 80 km/h+ 衰减：`35 km/h` `RMS = 0.0134` → `90 km/h` `RMS = 0.00011`（`-41 dB`）。
  - 350+350 km/h 60 Hz 抖动全流程交会无爆音：`maxDelta = 0.0245`，全场景削波数 `0`。
  - 90° 弯道 16 编组：首尾弦距 `138 m` 时实测最近车厢 `8.5 m`，正确维持 `LOD = 8`。
  - 混响关断残尾清除：静音重启峰值 `0.0000000`。

### 实时 DSP 耗时基准（2000 块预热后实测）

| 场景 | Avg | P95 | P99 | 占 5.333 ms 预算（P95） |
|---|---:|---:|---:|---:|
| 16 节客室（14M2T） | `0.165 ms` | `0.267 ms` | `0.389 ms` | 5.0% |
| 64 节客室（O(1) 校验） | `0.163 ms` | `0.279 ms` | `0.474 ms` | 5.2% |
| 128 节客室（O(1) 校验） | `0.152 ms` | `0.228 ms` | `0.339 ms` | 4.3% |
| 16 节驾驶室 | `0.084 ms` | `0.140 ms` | `0.234 ms` | 2.6% |
| 车外近景 LOD=8（`HYBRID`） | `0.355 ms` | `0.544 ms` | `0.742 ms` | 10.2% |
| 车外近景 LOD=8（`OSCILLATOR`） | `0.227 ms` | `0.343 ms` | `0.412 ms` | 6.4% |
| 车外近景 LOD=8（`DELAY_LINE`） | `0.364 ms` | `0.578 ms` | `0.779 ms` | 10.8% |
| 双列 16 节并发通过（`MultiVehicleAudioMixer`） | — | `1.046 ms` | `1.406 ms` | 19.6% |

### 实机验证边界说明

| 验证维度 | 当前状态 |
|---|---|
| Gradle 全模块编译与 88 项自动化回归 | **PASS** |
| OpenAL 线程所有权 / 故障回滚 / 重载 Mock 验证 | **PASS** |
| Studio 桌面端 JavaSound 实时交互与 WAV 导出 | **PASS** |
| 真实 Minecraft / NeoForge 客户端实机运行 | **NOT VERIFIED**（待模组端集成联调后实测） |
