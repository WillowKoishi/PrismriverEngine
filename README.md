# PrismriverEngine — 参数化列车声学引擎

**PrismriverEngine** 是一套轻量、泛用、实时、零堆分配的 **纯 Java 参数化列车程序化音频引擎**。它面向 Minecraft（NeoForge 1.20.x / 1.21.x OpenAL）及桌面端试听调音设计，用物理参数与程序化 DSP 实时合成列车从起步到极速运行、进出隧道、站台飞站与高速两车交会的完整声场，不依赖预录音频切片拼接。

> **当前版本定位**：通用独立车辆声学引擎；首个校准与调音基线车型为 **CRH380AL-6041L**（PWM 调制结构参考 `crh380a_2501_2513_reference`，`transferability: unverified`，未知实测项均标注为 `ESTIMATED`）。

---

## 核心亮点

- **全参数化程序合成（7 大独立总线）**：VVVF 电磁（4 阶段异步/同步 PWM）、电机机械（含冷却风机/空压机/过道岔）、斜齿齿轮箱、轮轨滚动（含钢轨接头抖动与曲线轮缘啸叫）、非周期随机湍流气动风噪、客室空调辅助、环境声景（高架桥/旷野/声屏障/站台雨棚/隧道与耳压阻尼）。
- **四套独立声场场景**：
  1. **客室车内**：基于拓扑跳数 + 距离双约束的 O(1) 局部声源解析（128 节超长编组与 16 节耗时相当），含地板结构/车底空气/贯通道隔声、三段可调 EQ 与能量归一化立体声混响。
  2. **独立驾驶室**：独立风挡气动与牵引滤波链路，不复用客室滤波器。
  3. **车外站台静止听音**：8 锚点有限移动线声源（LOD `8 ↔ 4 ↔ 1 ↔ 0` 无爆音平滑切换）、支持 90° 弯道逐车厢最近距离、35→85 km/h 陡峭 VVVF 衰减（80 km/h 以上基本由气动与轮轨主导）。
  4. **车内两车高速交会**：真双引擎相对多普勒 + 双层隔声窗低通透传 + 车头/车尾交会压力波冲击 + 侧壁湍流与车厢间距节拍脉动 + 瞬时耳压感。
- **硬实时零分配架构**：48 kHz / 256 采样块（5.333 ms 预算），稳态音频线程 **0 bytes** 堆内存分配，单列客室 P95 约 `0.27 ms`，车外 LOD=8 约 `0.54 ms`。
- **开箱即用的全中文桌面调试台（Studio GUI）**：支持 Windows & macOS，内置轨道俯视图、站台测试专场、两车交会专场、实时 FFT 频谱 + 瀑布语谱图、左下角 CPU/内存/DSP 负荷监视器、参数实时滑块、JSON 读写与 8 秒 WAV 导出。

---

## 模块结构

| 模块 | 产物 JAR | 作用说明 |
|---|---|---|
| `prismriver-core` | `prismriver-core/build/libs/prismriver-core-0.2.0-SNAPSHOT.jar` | 核心 DSP 与声学引擎（Java 17 字节码，**零第三方依赖**，不依赖 MC/LWJGL/Swing） |
| `prismriver-openal` | `prismriver-openal/build/libs/prismriver-openal-0.2.0-SNAPSHOT.jar` | NeoForge 1.20/1.21 OpenAL 流式输出适配层（`HOST_MANAGED` / `DEDICATED_THREAD` 双线程模型） |
| `prismriver-studio` | `prismriver-studio/build/libs/prismriver-studio-0.2.0-SNAPSHOT.jar` | 跨平台中文桌面声学调试台（单 JAR 运行，无需装额外运行库） |
| `prismriver-bench` | 自动化验证与压测套件 | 88 项自动化验收测试（零分配、多普勒解析、弯道 LOD、OpenAL Mock、P95/P99 耗时基准、WAV 导出） |

---

## 整体数据流

```mermaid
flowchart LR
    Game["游戏/模拟器线程 (20~60 Hz)<br/>物理快照 + 事件触发"] -->|"零分配三缓冲<br/>TripleBufferSnapshotExchange"| Engine["PrismriverEngine<br/>(AudioBlockRenderer)"]
    Profile["JSON 预设<br/>crh380al_6041l.json"] --> Engine
    Engine -->|"单车渲染"| Out["输出后端<br/>OpenAlStreamingOutput / JavaSoundOutput / WAV"]
    Engine -->|"多车线性混音"| Mixer["MultiVehicleAudioMixer<br/>(自动底噪去重 + 单一限幅)"] --> Out
    Engine -->|"双车车内交会"| Meet["TrainMeetingCoupler<br/>(隔声透传 + 压力波 + 侧壁湍流)"] --> Out
```

---

## 快速开始

### 环境要求
- **运行 Studio 调试台**：Java 17 或更高版本（推荐 JDK 21）。
- **从源码构建**：Gradle Wrapper 9.6.0（需 **JDK 21** 执行构建，产出兼容 **Java 17** 字节码）。

### 1. 启动中文桌面声学调试台（最简单）
- **Windows**：直接双击根目录的 [run-prismriver-studio.bat](run-prismriver-studio.bat)（会自动探测已安装的 JDK 21）。
- **macOS**：首次运行 `chmod +x run-prismriver-studio.command`，之后双击启动。
- **命令行启动**：
  ```bash
  java -jar prismriver-studio/build/libs/prismriver-studio-0.2.0-SNAPSHOT.jar
  ```

### 2. 编译全模块并运行 88 项自动化验证
Windows PowerShell 示例：
```powershell
$env:JAVA_HOME = "C:\Program Files\Microsoft\jdk-21.0.9.10-hotspot"
.\gradlew.bat build :prismriver-bench:run
```
执行完成后，会在 `prismriver-bench/build/wav-samples/` 下生成离线试听 WAV 样本，并在终端打印 88 项功能检查与耗时分位数（Avg / P95 / P99 / Max）。

---

## 文档导航

| 文档 | 适合谁看 | 内容简介 |
|---|---|---|
| **[Studio 中文调试台使用指南](docs/STUDIO_GUIDE.md)** | 调音师、玩家、策划 | 界面分区图解、三大测试专场玩法、调音参数速查、JSON/WAV 导出 |
| **[架构与声学技术文档](docs/PrismriverEngine_Spec_v0.2.md)** | 引擎开发者、音频工程师 | 7 大声源物理模型、客室/驾驶室/车外/交会路由、并发零分配机制、实测性能数据 |
| **[MC 模组完整接入指南](docs/MC_MOD_INTEGRATION_GUIDE.md)** | Minecraft 模组开发者 | 从 Gradle 打包、单位/坐标系约定、零分配快照、OpenAL 宿主线程到多车交会与实机验收全流程 |
| **[NeoForge 快速接入速查](docs/NEOFORGE_INTEGRATION.md)** | Minecraft 模组开发者 | 精简版 Jar-in-Jar 与 OpenAL `HOST_MANAGED` 速查代码片段 |
| **[CRH380AL-6041L 内置预设](prismriver-core/src/main/resources/presets/crh380al_6041l.json)** | 车型配置维护者 | 完整 JSON 预设范例与 `provenance` 溯源标注 |

## 轮轨冲击与制动声接入

真实轮对事件、摩擦制动与阀门状态的单位、线程约束、旧预设迁移及已知限制见[轮轨冲击与制动声接入说明](docs/WHEEL_RAIL_BRAKE_AUDIO.md)。
