# PrismriverEngine 参数化列车音频引擎开发文档（v0.2 工程落地版）

**文档版本**　核心库 v0.2，Studio v0.3

**目标平台**　独立 Java 17 JAR 核心库、NeoForge 1.20.x / 1.21.x OpenAL 适配层和 macOS/Windows 桌面调试 Studio GUI

**配置格式**　JSON，预设中的 `provenance` 标记参数来源。

**样车**　[CRH380A 与 CRH380AL](CRH380A.md) 共用声音参数，分别提供 8 辆、16 辆布局。项目沿用 PWM 参考基线 `crh380a_2501_2513_reference`，迁移精度尚未实测。

---

## 相比 v0.1 的核心增量与工程固化

1. **多模块独立 JAR 交付形态**
   - `prismriver-core`：纯 Java 17 字节码、零第三方运行时依赖、零 Minecraft/LWJGL 依赖。
   - `prismriver-openal`：面向 NeoForge 1.20 / 1.21 的 OpenAL Streaming Source 适配层，通过 `MethodHandle` 桥接游戏内自带的 `org.lwjgl.openal.AL10`，无需重复打包 LWJGL，并支持 `AL_EXT_FLOAT32` 自动降级 `AL_FORMAT_STEREO16`。
   - `prismriver-studio` 提供跨平台单 JAR Swing 调试台，含 60 FPS 2D 轨道可视化、2048 点 FFT 实时频谱和瀑布语谱图、8 总线混音台、RAW/TUNED 对比、三种多普勒模式热切换、JSON 读写与 48 kHz WAV 导出。
   - `prismriver-bench`：全自动验收场景（含 16/128 节 O(1) 验证、486.1 km/h 多普勒解析校验、OpenAL Mock、离线 WAV 生成与耗时分位数压测）。

2. **异步电机物理状态与 4 阶段 PWM 合成模型**
   - `MotorState` 解耦 `mechanicalRpm` 与 `statorFreqHz`（含转差率 `slipHz`），原生支持 `OFF`、`HOLD_EXCITED`（零速建立转矩）、`TRACTION`、`COASTING`（逆变器关断而齿轮卸载滑行）、`REGEN_BRAKING`（负转差再生制动）。
   - 数据驱动多阶段 PWM 调制状态机（内置 `async_400` → `async_1000` → `sync_3` → `sync_1`），带滞回区间（`enterFreqHz`/`exitFreqHz`）与等功率平滑交叉淡化。
   - 完整实现：基频 + 有限次电磁谐波 + 异步/同步 PWM 边带表 + 2~3 个连续状态 Biquad 结构共振峰 + 防非规格化浮点（Denormal flush）+ Nyquist 抗混叠软截断。

3. **v0.2 拓扑、车厢隔声与车外聚合增强**
   - 客室 VVVF 局部范围升级为 **「拓扑跳数上限 + 物理距离上限」双约束**（`LocalSourceResolver`），兼顾 128 节超长编组 O(1) 开销与短车厢自由建造。
   - 新增车厢级 **`CarbodyAcousticProfile`**，使车厢地板/空气/贯通道隔声及独立驾驶室滤波器随车厢自由混编。
   - 车外聚合升级为 **`(BogieProfileId, TractionMode, FrequencyCluster)`** 聚类，防止单单元空转打滑或部分动力切除被错误平均成虚假频率。
   - 车外有限移动线声源同时实现并开放运行时热切换三种多普勒策略：
     - `OSCILLATOR_DOPPLER`：各动力转向架独立振荡器，宽带信号保留直达和地面反射之间的相对延迟
     - `DELAY_LINE_DOPPLER`：分部位干声和牵引聚类信号经 4 点 Cubic Hermite 可变延迟线重采样
     - `HYBRID`（默认）：确定性谐波走 `OSCILLATOR_DOPPLER`，宽带噪声（轮轨/气动）走 `DELAY_LINE_DOPPLER`。
   - 锁无关零分配 **3 槽 Triple Buffer（`TripleBufferSnapshotExchange`）** 交换物理快照；OpenAL 输出缓冲深度（默认 4 × 512 frames ≈ 42.6 ms）与内部 DSP 块大小（256 samples = 5.333 ms）解耦，兜底客户端 GC 停顿。
