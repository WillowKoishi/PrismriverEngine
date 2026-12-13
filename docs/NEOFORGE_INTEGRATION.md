# NeoForge 1.20.x / 1.21.x 接入指南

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

## 2. 客户端初始化与 OpenAL 流式输出

默认的 `HOST_MANAGED` 模式使用 Minecraft 提供的 OpenAL 上下文。初始化、定期服务、重载和释放都在同一个持有上下文的音频线程上执行。下例的 `soundEngineExecutor` 代表宿主提供的调度器。独立后端可选 `DEDICATED_THREAD`，传入负责绑定上下文的 `ContextBinder` 后调用 `start()`。

```java
VehiclePreset preset = ProfileLoader.loadBuiltin("crh380a"); // 16 辆可选 "crh380al" 或 "crh380al_6041l"
// 或从资源包加载: ProfileLoader.fromJson(jsonString)

VehicleAcousticGraph graph = VehicleAcousticGraph.buildFormation(preset);
// 自定义车辆也可以自行填充车厢、转向架和真实连接拓扑。

PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, graph);
OpenAlStreamingOutput openAlOutput = new OpenAlStreamingOutput(
        engine,
        LwjglOpenAlBindings.create(),
        4, // 4 buffers x 512 frames (~42.6 ms cushion against MC GC pauses)
        2  // 2 x 256-sample DSP blocks per OpenAL buffer
);
soundEngineExecutor.execute(openAlOutput::initOpenAlResources);

// 在音频线程定期调用，间隔应小于队列可播放时长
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

车外按快照中的实际转向架和车厢坐标发声。车体参考点约为轨面上 1.5 m，转向架参考点约为轨面上 0.5 m，位置单位为米，速度用 m/s。每个转向架需填写 active、powered、carriageIndex、bogieProfileId 及完整运动状态。roofEquipmentActive 表示当前升弓。编组或耦合变化后调用 engine.updateTopology(graph)，同时更新快照计数。车体和转向架数须在 AudioConfig 配置容量内。

getActiveLodSegments() 现在返回有效传播位置数。遍历 vizSegX、vizSegZ、vizSegKind 等数组时读取一次这个数量即可。旧 JSON 的 lodNearSegments、lodMediumSegments 和 lodFarSegments 字段仅保留读写兼容性。传播裁剪由距离控制。详见[样车说明](CRH380A.md)。

## 4. 卸载 / 退出世界 / 音频设备重载

- 退出世界时在宿主音频线程上调用 `openAlOutput.close()` 释放 OpenAL Source 与 Buffers。
- 设备切换前调用 `disposeOpenAlResources()`，新上下文就绪后调用 `initOpenAlResources()`。在同一上下文中重建资源可用 `reloadOpenAlResources()`。

## 5. 环境状态与特殊声学事件开关 / 触发接口

默认 `snap.listener.environmentType` 表示听音位当前环境。宿主若只知道车头所在环境，可以在每次发布快照前设 `snap.environmentAtTrainHead = true`。引擎会根据走行距离和客室所在车厢推算洞内反射与底声切换，驾驶室按车头处理。播放器可读取 `engine.getStats().activeEnvironmentType` 查看当前听音位的实际环境。传送或换向重建编组时更新 `snap.sessionEpoch`，避免沿用旧洞口位置。

可在 `AudioSnapshot` 中直接写入，或通过 `PrismriverEngine` 的锁无关快捷方法触发：

```java
// 1. 环境声学状态（切入/切出 TUNNEL 时自动触发隧道压力波与客室耳压感）
snap.listener.environmentType = EnvironmentType.TUNNEL; // OPEN_FIELD / VIADUCT / NOISE_BARRIER / STATION_PLATFORM / TUNNEL
snap.listener.setAmbientWind(windX, 0.0f, windZ);

// 2. 连续开关与强度接口
engine.setAirCompressorEnabled(true);   // 开启：拉起 + 脉动运行；关闭：自动触发卸荷泄气声
engine.setTractionBlowerEnabled(true);  // 牵引冷却风机开关
engine.setCurveFlangeIntensity(0.65f);  // 曲线轮缘啸叫强度 [0.0 .. 1.0]，按轨道曲率传入

// 3. 瞬态事件触发接口（零分配、线程安全）
engine.triggerSwitchImpact(1.0f);             // 在听音位触发一次演示冲击
engine.triggerPantographArc(0.9f);            // 受电弓离线高压电弧滋啪声
engine.triggerTunnelPortal(true, speedMps);   // 手动触发进/出隧道压力波与耳压阻尼恢复
```

## 6. 多列列车同时经过（线性 PCM 混音）

当场景中同时存在多列列车（例如双车高速交会）时，可使用零分配 `MultiVehicleAudioMixer` 在线性振幅域混音并共用一个防削波安全限幅器：

```java
MultiVehicleAudioMixer sceneMixer = new MultiVehicleAudioMixer(AudioConfig.defaults(), 0.92f);
sceneMixer.setEngines(trainEngineA, trainEngineB);
// 音频线程调用 sceneMixer.renderBlock(stereoOut, 256)
```

为每列车传入不同的 `instanceSeed` 可以避免随机声源完全同步。真实轮对过岔的事件时序、摩擦制动及阀门状态见[轮轨冲击与制动声接入说明](WHEEL_RAIL_BRAKE_AUDIO.md)。车内交会可用 `TrainMeetingCoupler`，详见[完整接入指南](MC_MOD_INTEGRATION_GUIDE.md)。
