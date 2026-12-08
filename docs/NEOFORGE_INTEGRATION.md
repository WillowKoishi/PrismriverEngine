# NeoForge 1.20.x / 1.21.x 接入指南

> **验证状态说明**：`prismriver-core`、`prismriver-openal` 与 `OpenAlStreamingOutput` 的线程所有权、幂等启停、故障回滚、暂停恢复、欠载恢复及设备重载均已通过 Mock 自动化测试；**真实 Minecraft / NeoForge 实机运行验证目前为 `NOT VERIFIED`**，待模组端联调时完成实机验收。

## 1. Gradle 打包引入（Jar-in-Jar）

`prismriver-core` 与 `prismriver-openal` 均编译为 **Java 17 字节码**且**零第三方依赖**，可直接用于 NeoForge 1.20.x（JDK 17）与 NeoForge 1.21.x（JDK 21）。

在模组 `build.gradle` 中加入：

```groovy
dependencies {
    implementation files("libs/prismriver-core-0.2.0-SNAPSHOT.jar")
    implementation files("libs/prismriver-openal-0.2.0-SNAPSHOT.jar")

    jarJar(files("libs/prismriver-core-0.2.0-SNAPSHOT.jar"))
    jarJar(files("libs/prismriver-openal-0.2.0-SNAPSHOT.jar"))
}
```

## 2. OpenAL 线程所有权模型（关键！）

`OpenAlStreamingOutput` 接受任意 `AudioBlockRenderer`（单车 `PrismriverEngine`、多车 `MultiVehicleAudioMixer` 或交会 `TrainMeetingCoupler`），并提供两种显式线程模型：

1. **`HOST_MANAGED`（默认，Minecraft / NeoForge 强烈推荐）**：
   - 宿主（Minecraft SoundEngine）拥有共享 OpenAL 上下文。
   - **所有 AL 调用**（`initOpenAlResources()`、`serviceOnce()`、`reloadOpenAlResources()`、`disposeOpenAlResources()` / `close()`）均在宿主授权的同一个 OpenAL 音频线程上同步调用，避免跨线程访问线程局部 OpenAL Context / LWJGL `ALCapabilities`。
2. **`DEDICATED_THREAD`（独立后端模式）**：
   - 若独立程序需由专用后台线程管理自己的 OpenAL 上下文，传入 `ThreadOwnershipMode.DEDICATED_THREAD` 及 `ContextBinder`（负责在该线程内绑定/解绑 ALC 上下文与 `AL.createCapabilities`），调用 `start()` / `close()`。所有初始化、推流与资源销毁都在该同一线程完成。

### 推荐接入示例（`HOST_MANAGED` 模式）

```java
VehiclePreset preset = ProfileLoader.loadBuiltin("crh380al_6041l");
VehicleAcousticGraph graph = new VehicleAcousticGraph();
// 按实际车厢拓扑填充 carriages / bogies / coupleCarriages(...)

PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, graph, /*instanceSeed=*/ 1001L);
OpenAlStreamingOutput openAlOutput = new OpenAlStreamingOutput(
        engine, // 或 MultiVehicleAudioMixer / TrainMeetingCoupler
        LwjglOpenAlBindings.create(),
        4, // 4 buffers x 512 frames (~42.6 ms cushion against MC GC pauses)
        2, // 2 x 256-sample DSP blocks per OpenAL buffer
        OpenAlStreamingOutput.ThreadOwnershipMode.HOST_MANAGED,
        OpenAlStreamingOutput.ContextBinder.NO_OP
);
openAlOutput.setDiagnosticListener(msg -> LOGGER.warn("[PrismriverOpenAL] {}", msg));

// 在 Minecraft SoundEngine 的音频线程上初始化：
soundEngineExecutor.execute(openAlOutput::initOpenAlResources);

// 每帧/定期在同一个音频线程上服务队列（零堆分配）：
soundEngineExecutor.execute(openAlOutput::serviceOnce);
```

## 3. 在 ClientTickEvent 中发布物理快照（零分配）

```java
// 仅在客户端游戏线程调用；不要把 Minecraft Entity/Level 引用传入音频线程
AudioSnapshot snap = engine.beginSnapshotWrite();
snap.carriageCount = train.getCarriageCount();
snap.bogieCount = train.getBogieCount();
snap.topologyVersion = graph.getVersion();
snap.timestampNanos = System.nanoTime();
snap.trainSpeedMps = train.getSpeedMps();

// 填充 snap.carriages[c] 与 snap.bogies[b]（直接复用数组对象，禁止 new）
// 填充 snap.listener（位置、速度、朝向、PASSENGER_CABIN / DRIVER_CAB / EXTERIOR）
engine.commitSnapshotWrite();

// 同步 Minecraft 音频设置
openAlOutput.setPaused(Minecraft.getInstance().isPaused());
openAlOutput.setOutputGain(Minecraft.getInstance().options.getSoundSourceVolume(SoundSource.MASTER));
```

## 4. 卸载 / 退出世界 / 音频设备重载

- 退出世界时，在同一个宿主音频线程上调用 `openAlOutput.close()`（幂等，释放 Source 与 Buffers）。
- 监听到 Minecraft 重载 `SoundManager` / 切换音频输出设备时，在宿主音频线程上调用 `openAlOutput.reloadOpenAlResources()` 重建 OpenAL 资源。

## 5. 多列列车混音与场景底噪去重

使用 `MultiVehicleAudioMixer`（同样实现 `AudioBlockRenderer`，可直接交给 `OpenAlStreamingOutput`）在线性 PCM 域混音并共用单一安全限幅器；不同列车实例传入不同 `instanceSeed` 即可自动去相关，且混音器会自动保证共享自然风/旷野底噪仅渲染一次，不随列车数量叠加：

```java
PrismriverEngine trainA = new PrismriverEngine(AudioConfig.defaults(), preset, graphA, 1001L);
PrismriverEngine trainB = new PrismriverEngine(AudioConfig.defaults(), preset, graphB, 2002L);

MultiVehicleAudioMixer sceneMixer = new MultiVehicleAudioMixer(AudioConfig.defaults(), 0.92f);
sceneMixer.setEngines(trainA, trainB); // 自动去重共享环境底噪并校验配置一致性

OpenAlStreamingOutput openAlOutput = new OpenAlStreamingOutput(sceneMixer, LwjglOpenAlBindings.create());
```

## 轮轨冲击与制动声接入

真实轮对事件、摩擦制动与阀门状态的单位、线程约束、旧预设迁移及已知限制见[轮轨冲击与制动声接入说明](WHEEL_RAIL_BRAKE_AUDIO.md)。
