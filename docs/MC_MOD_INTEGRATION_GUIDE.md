# PrismriverEngine Minecraft 模组接入开发指南

> **适用范围**：Minecraft 1.20.x / 1.21.x（NeoForge 优先，同样适用于使用 LWJGL3 OpenAL 的 Forge / Fabric 客户端）  
> **字节码与依赖**：`prismriver-core` 与 `prismriver-openal` 均为 **Java 17 字节码、零第三方依赖**，可直接 Jar-in-Jar 打包进模组。  
> **验证边界说明**：引擎核心、OpenAL 线程所有权与故障回滚已通过 88 项自动化测试与 Mock 验收；**真实 Minecraft / NeoForge 客户端实机运行目前标为 `NOT VERIFIED`**，请按文末「第 8 节 实机联调验收清单」在模组环境中完成实机验证。

---

## 目录

1. [接入前必读：坐标系、单位与线程铁律](#1-接入前必读坐标系单位与线程铁律)
2. [第 1 步：引入 JAR 与 Jar-in-Jar 配置](#2-第-1-步引入-jar-与-jar-in-jar-配置)
3. [第 2 步：加载预设与资源包自定义车型](#3-第-2-步加载预设与资源包自定义车型)
4. [第 3 步：构建与更新列车声学拓扑图](#4-第-3-步构建与更新列车声学拓扑图)
5. [第 4 步：每 Tick 零分配发布物理快照](#5-第-4-步每-tick-零分配发布物理快照)
6. [第 5 步：接入 Minecraft OpenAL 音频生命周期](#6-第-5-步接入-minecraft-openal-音频生命周期)
7. [第 6 步：多列列车混音与车内两车交会](#7-第-6-步多列列车混音与车内两车交会)
8. [第 7 步：MC 环境识别与特殊声学事件接线](#8-第-7-步mc-环境识别与特殊声学事件接线)
9. [第 8 步：常见坑位排查与实机验收清单](#9-第-8-步常见坑位排查与实机验收清单)

---

## 1. 接入前必读：坐标系、单位与线程铁律

在写第一行接入代码之前，先确认 4 条关键约定：

| 项目 | 约定说明 | 常见误区 |
|---|---|---|
| **只在客户端运行** | 音频引擎与 OpenAL 适配层**只能**在 `Dist.CLIENT` 侧加载和初始化 | 绝不要在专用服务端（Dedicated Server）实例化 `OpenAlStreamingOutput` 或 `LwjglOpenAlBindings` |
| **坐标系与长度单位** | 与 Minecraft 一致：右手坐标系、`+Y` 朝上、`1 block = 1.0 meter` | 无需做坐标轴翻转；注意列车朝向 `forward` 与听者 `forward`/`up` 需为单位向量 |
| **速度单位（极易踩坑！）** | 引擎全部速度字段均为 **`m/s`（米/秒）** | Minecraft 实体速度通常是 `blocks/tick`（20 TPS），传入引擎前**必须乘以 `20.0f`**！例如 `350 km/h = 97.22 m/s = 4.86 blocks/tick` |
| **线程所有权铁律** | ① 游戏线程（`ClientTickEvent`）：写快照、更新拓扑、触发事件、调音量/暂停<br>② 宿主 OpenAL 音频线程：执行 `initOpenAlResources` / `serviceOnce` / `reloadOpenAlResources` / `close` | 绝不要把 MC 的 `Entity`/`Level`/`BlockPos` 传进音频线程；也不要让同一个 `PrismriverEngine` 同时被两个音频线程渲染 |

---

## 2. 第 1 步：引入 JAR 与 Jar-in-Jar 配置

先在 `PrismriverEngine` 仓库构建出产物 JAR：
```powershell
$env:JAVA_HOME = "C:\Program Files\Microsoft\jdk-21.0.9.10-hotspot"
.\gradlew.bat :prismriver-core:jar :prismriver-openal:jar
```
拷贝以下两个文件到你的模组工程 `libs/` 目录（不要拷 `prismriver-studio` 或 `prismriver-bench`）：
- `prismriver-core/build/libs/prismriver-core-0.2.0-SNAPSHOT.jar`
- `prismriver-openal/build/libs/prismriver-openal-0.2.0-SNAPSHOT.jar`

### NeoForge `build.gradle` 配置示例

```groovy
dependencies {
    implementation files("libs/prismriver-core-0.2.0-SNAPSHOT.jar")
    implementation files("libs/prismriver-openal-0.2.0-SNAPSHOT.jar")

    // Jar-in-Jar 打进最终模组 JAR，玩家无需单独安装前置
    jarJar(files("libs/prismriver-core-0.2.0-SNAPSHOT.jar"))
    jarJar(files("libs/prismriver-openal-0.2.0-SNAPSHOT.jar"))
}
```

> `prismriver-openal` 通过 `MethodHandle` 在运行时动态桥接 Minecraft 自带的 `org.lwjgl.openal.AL10`，不会重复打包 LWJGL，也不会与游戏版本冲突。

---

## 3. 第 2 步：加载预设与资源包自定义车型

### 方式 A：直接加载内置 CRH380AL 预设
```java
VehiclePreset preset = ProfileLoader.loadBuiltin("crh380al_6041l");
```

### 方式 B：从 Minecraft 资源包加载（推荐，支持多车型 & 资源包覆盖）
把 Studio 导出的 `.json` 放到 `assets/<modid>/prismriver/presets/crh380al_6041l.json`，在客户端 `ResourceManagerReloadListener` 中读取并缓存：

```java
public final class ModPresetRegistry {
    private static final Map<ResourceLocation, VehiclePreset> PRESETS = new ConcurrentHashMap<>();

    public static void reload(ResourceManager resourceManager) {
        PRESETS.clear();
        Map<ResourceLocation, Resource> found = resourceManager.listResources(
                "prismriver/presets", path -> path.getPath().endsWith(".json"));
        for (Map.Entry<ResourceLocation, Resource> entry : found.entrySet()) {
            try (InputStream is = entry.getValue().open()) {
                String json = new String(is.readAllBytes(), StandardCharsets.UTF_8);
                VehiclePreset preset = ProfileLoader.fromJson(json);
                PRESETS.put(entry.getKey(), preset);
            } catch (Exception e) {
                LOGGER.error("加载 Prismriver 预设失败: {}", entry.getKey(), e);
            }
        }
    }

    public static VehiclePreset getOrDefault(ResourceLocation id) throws IOException {
        VehiclePreset p = PRESETS.get(id);
        return p != null ? p : ProfileLoader.loadBuiltin("crh380al_6041l");
    }
}
```

---

## 4. 第 3 步：构建与更新列车声学拓扑图

每列列车维护一个 `VehicleAcousticGraph`，**仅在列车组装、解编、重联或更换转向架时修改并调用 `engine.updateTopology(graph)`**（切勿每 tick 重建）。

### 方式 A：标准动车组快速编组
```java
VehicleAcousticGraph graph = VehicleAcousticGraph.buildLinearFormation(
        16,                                     // 车厢总数
        preset.defaultCarbodyProfileRef,        // 默认车体隔声配置
        25.0f,                                  // 单节车厢长度（米/方块）
        preset.defaultPoweredBogieProfileRef,   // 动车转向架配置
        preset.defaultTrailerBogieProfileRef,   // 拖车转向架配置
        true                                    // 头尾车为拖车，中间为动车
);
```

### 方式 B：自由混编 / 非对称编组（Create 火车等场景）
```java
VehicleAcousticGraph graph = new VehicleAcousticGraph();
for (int i = 0; i < train.carriages.size(); i++) {
    MyCarriage car = train.carriages.get(i);
    graph.addCarriage(
            "car_" + car.id,
            car.carbodyProfileId(),     // 例如 "crh380al_coach_body"
            car.lengthBlocks(),         // 支持不同长度车厢混编
            car.hasPantograph()         // 仅受电弓车厢产生弓网气动与电弧
    );

    // 挂载该车厢的前后转向架
    graph.addBogie("b_" + i + "_f", i, +car.bogieOffset(),
            car.bogieProfileId(), car.powerUnitId(), car.isPowered());
    graph.addBogie("b_" + i + "_r", i, -car.bogieOffset(),
            car.bogieProfileId(), car.powerUnitId(), car.isPowered());

    // 连接相邻车厢（客室 O(1) 局部邻接路由依赖该连挂边）
    if (i > 0) {
        graph.coupleCarriages(i - 1, i);
    }
}

// 运行中若发生解编 / 重联：
graph.decoupleCarriages(7, 8);
engine.updateTopology(graph); // 发布不可变 TopologySnapshot 到音频线程
```

---

## 5. 第 4 步：每 Tick 零分配发布物理快照

在 `ClientTickEvent.Post`（20 TPS）中把列车与玩家相机状态写入三缓冲快照。**不要在循环内 `new` 对象**，直接复用 `snap.carriages[c]` 与 `snap.bogies[b]`：

```java
public static void publishTrainSnapshot(PrismriverEngine engine,
                                        VehiclePreset preset,
                                        VehicleAcousticGraph graph,
                                        MyClientTrain train,
                                        Camera camera,
                                        EnvironmentType envType) {
    AudioSnapshot snap = engine.beginSnapshotWrite();
    int carCount = Math.min(train.carriages.size(), snap.carriages.length);
    int bogieCount = Math.min(graph.getBogies().size(), snap.bogies.length);

    float trainSpeedMps = Math.abs(train.speedBlocksPerTick()) * 20.0f; // blocks/tick -> m/s!
    snap.carriageCount = carCount;
    snap.bogieCount = bogieCount;
    snap.topologyVersion = graph.getVersion();
    snap.timestampNanos = System.nanoTime(); // 用于音频线程最高 150 ms 航位推算外推
    snap.trainSpeedMps = trainSpeedMps;

    // 1. 填充每节车厢世界坐标、速度与朝向
    for (int c = 0; c < carCount; c++) {
        MyCarriage mcCar = train.carriages.get(c);
        CarriageRuntimeState cs = snap.carriages[c];
        cs.carriageIndex = c;
        cs.carriageId = "car_" + mcCar.id;
        cs.carbodyProfileId = mcCar.carbodyProfileId();
        cs.lengthMeters = mcCar.lengthBlocks();
        cs.roofEquipmentActive = mcCar.hasPantographRaised();

        cs.x = (float) mcCar.worldX();
        cs.y = (float) mcCar.worldY();
        cs.z = (float) mcCar.worldZ();
        cs.vx = (float) mcCar.velXBlocksPerTick() * 20.0f;
        cs.vy = (float) mcCar.velYBlocksPerTick() * 20.0f;
        cs.vz = (float) mcCar.velZBlocksPerTick() * 20.0f;
        cs.forwardX = mcCar.forwardX();
        cs.forwardY = mcCar.forwardY();
        cs.forwardZ = mcCar.forwardZ();
    }

    // 2. 填充每个转向架与牵引电机物理状态
    TractionMode mode = train.resolveTractionMode(); // OFF / HOLD_EXCITED / TRACTION / COASTING / REGEN_BRAKING
    float torqueNorm = train.torqueNormalized();     // [-1.0 .. +1.0]，再生制动为负
    float fluxNorm = train.fluxNormalized();         // [0.0 .. 1.0]，通常 0.85

    for (int b = 0; b < bogieCount; b++) {
        VehicleAcousticGraph.BogieNode bn = graph.getBogies().get(b);
        BogieRuntimeState bs = snap.bogies[b];
        CarriageRuntimeState parent = snap.carriages[bn.carriageIndex];
        bs.bogieIndex = b;
        bs.carriageIndex = bn.carriageIndex;
        bs.bogieProfileId = bn.bogieProfileId;
        bs.driveGroupId = bn.driveGroupId;
        bs.powered = bn.powered;
        bs.active = true;

        bs.x = parent.x + parent.forwardX * bn.localOffsetMeters;
        bs.y = parent.y - 1.0f;
        bs.z = parent.z + parent.forwardZ * bn.localOffsetMeters;
        bs.vx = parent.vx;
        bs.vy = parent.vy;
        bs.vz = parent.vz;

        BogieAcousticProfile bp = preset.getBogie(bn.bogieProfileId);
        MotorAcousticProfile mp = bp != null ? preset.getMotor(bp.motorProfileRef) : null;
        GearboxAcousticProfile gp = bp != null ? preset.getGearbox(bp.gearboxProfileRef) : null;
        WheelRailAcousticProfile wp = bp != null ? preset.getWheelRail(bp.wheelRailProfileRef) : null;

        float wheelD = wp != null ? wp.wheelDiameterMeters : 0.86f;
        float gearRatio = gp != null ? gp.gearRatio : 3.0345f;
        int polePairs = mp != null ? mp.polePairs : 2;
        float nomSlip = mp != null ? mp.nominalSlipHz : 1.65f;

        // 支持单转向架空转打滑：将局部轮周速度传入即可，引擎会自动按频率分簇
        float bogieWheelSpeedMps = trainSpeedMps * train.bogieSlipMultiplier(b);
        bs.motor.deriveFromKinematics(
                bogieWheelSpeedMps, wheelD, gearRatio, polePairs, nomSlip,
                torqueNorm, fluxNorm, bn.powered ? mode : TractionMode.OFF
        );
    }

    // 3. 填充玩家听音者状态（区分客室 / 驾驶室 / 车外）
    ListenerContext lis = snap.listener;
    lis.environmentType = envType;
    lis.setAmbientWind(train.weatherWindX(), 0.0f, train.weatherWindZ());

    if (train.isPlayerInDriverCab()) {
        lis.type = ListenerType.DRIVER_CAB;
        lis.carriageIndex = train.playerCarriageIndex();
    } else if (train.isPlayerInsideCabin()) {
        lis.type = ListenerType.PASSENGER_CABIN;
        lis.carriageIndex = train.playerCarriageIndex();
    } else {
        lis.type = ListenerType.EXTERIOR;
        lis.carriageIndex = 0;
    }

    Vec3 camPos = camera.getPosition();
    Vector3f look = camera.getLookVector();
    Vector3f up = camera.getUpVector();
    lis.setPosition((float) camPos.x, (float) camPos.y, (float) camPos.z);
    if (lis.type == ListenerType.EXTERIOR) {
        LocalPlayer player = Minecraft.getInstance().player;
        Vec3 pv = player != null ? player.getDeltaMovement() : Vec3.ZERO;
        lis.setVelocity((float) pv.x * 20.0f, (float) pv.y * 20.0f, (float) pv.z * 20.0f);
    } else {
        CarriageRuntimeState hostCar = snap.carriages[Math.min(lis.carriageIndex, carCount - 1)];
        lis.setVelocity(hostCar.vx, hostCar.vy, hostCar.vz);
    }
    lis.setOrientation(look.x, look.y, look.z, up.x, up.y, up.z);

    // 4. 原子发布（零阻塞）
    engine.commitSnapshotWrite();
}
```

---

## 6. 第 5 步：接入 Minecraft OpenAL 音频生命周期

### 推荐方案：`HOST_MANAGED`（由 Minecraft 音频线程统一执行 AL 调用）

Minecraft 客户端自带共享的 OpenAL 上下文（由 `SoundEngine` / `SoundEngineExecutor` 管理）。强烈建议使用 **`ThreadOwnershipMode.HOST_MANAGED`**，确保所有 OpenAL 调用都在 Minecraft 的同一个音频线程执行，绝不跨线程抢占上下文：

```java
public final class PrismriverClientAudioHost {

    private final MultiVehicleAudioMixer sceneMixer =
            new MultiVehicleAudioMixer(AudioConfig.defaults(), 0.92f);
    private OpenAlStreamingOutput openAlOutput;

    /** 在进入世界且 Minecraft SoundEngine 已就绪时，投递到 MC 音频线程调用 */
    public void initOnSoundThread() {
        if (!LwjglOpenAlBindings.isAvailable()) {
            LOGGER.warn("当前环境未检测到 LWJGL3 OpenAL，跳过 Prismriver 音频初始化");
            return;
        }
        if (openAlOutput == null) {
            openAlOutput = new OpenAlStreamingOutput(
                    sceneMixer,
                    LwjglOpenAlBindings.create(),
                    4, // 4 个缓冲 x 512 帧 ≈ 42.6 ms 抗 GC 缓冲垫
                    2, // 每个 AL 缓冲包含 2 个 256 采样 DSP 块
                    OpenAlStreamingOutput.ThreadOwnershipMode.HOST_MANAGED,
                    OpenAlStreamingOutput.ContextBinder.NO_OP
            );
            openAlOutput.setDiagnosticListener(msg -> LOGGER.warn("[PrismriverOpenAL] {}", msg));
        }
        openAlOutput.initOpenAlResources();
    }

    /** 每次 SoundEngine tick（或在客户端音频执行器定时调度）调用 */
    public void serviceOnSoundThread() {
        if (openAlOutput != null && openAlOutput.isInitialized()) {
            openAlOutput.serviceOnce();
        }
    }

    /** 游戏线程同步暂停与音量（线程安全，无需切线程） */
    public void syncMinecraftSettings(Minecraft mc) {
        if (openAlOutput == null) return;
        openAlOutput.setPaused(mc.isPaused());
        float master = mc.options.getSoundSourceVolume(SoundSource.MASTER);
        float vehicle = mc.options.getSoundSourceVolume(SoundSource.AMBIENT); // 或模组自定义音量滑块
        openAlOutput.setOutputGain(master * vehicle);
    }

    /** 监听到 Minecraft SoundManager 重载 / 玩家切换耳机输出设备时，在音频线程调用 */
    public void onSoundEngineReloadOnSoundThread() {
        if (openAlOutput != null) {
            openAlOutput.reloadOpenAlResources();
        }
    }

    /** 退出世界 / 客户端关闭时，在音频线程调用（幂等安全） */
    public void shutdownOnSoundThread() {
        if (openAlOutput != null) {
            openAlOutput.close();
            openAlOutput = null;
        }
    }
}
```

> **关于 `SoundEngineExecutor` 调度频率**：OpenAL 默认队列缓冲深度为 `4 × 512 frames = 42.6 ms`。只要宿主音频线程每 **10–15 ms**（例如挂在客户端渲染帧或定时投递到 `SoundEngine` 的 `SoundEngineExecutor`）调用一次 `serviceOnce()`，即可稳定防欠载；若你的模组想使用 MC 20 TPS（50 ms）调度，请把 OpenAL 队列改为 `6` 个缓冲 × `4` 块（约 `128 ms` 缓冲垫），避免 50 ms 间隔把 42.6 ms 队列吃空。

---

## 7. 第 6 步：多列列车混音与车内两车交会

### 场景 A：多列列车同场线性混音（常规场景）
每列进入渲染范围（建议 `< 400 m`）的列车创建一个独立的 `PrismriverEngine`，传入不同的 `instanceSeed`（如列车 UUID 哈希）保证噪声去相关，再注册给 `MultiVehicleAudioMixer`：

```java
// 列车进入客户端视野时创建（非音频线程）
long seed = train.uuid().getMostSignificantBits() ^ train.uuid().getLeastSignificantBits();
PrismriverEngine eng = new PrismriverEngine(AudioConfig.defaults(), preset, graph, seed);
activeEngines.put(train.uuid(), eng);
sceneMixer.setEngines(activeEngines.values().toArray(new PrismriverEngine[0]));

// 列车离开视野或销毁时移除（非音频线程）
activeEngines.remove(train.uuid());
sceneMixer.setEngines(activeEngines.values().toArray(new PrismriverEngine[0]));
```
`MultiVehicleAudioMixer` 会自动：
1. 校验所有引擎的采样率与块长一致，拒绝重复实例；
2. 仅保留第 1 台引擎渲染共享自然风/旷野底噪，确保 1/2/4/8 列车同场不叠加环境底噪；
3. 在线性振幅域叠加全部列车并通过唯一主 `SoftLimiter` 输出，避免二次限幅失真。

### 场景 B：车内两车高速交会增强（`TrainMeetingCoupler`）
当玩家坐在列车 A 车内，且检测到对向列车 B 在邻线高速接近（例如距离 `< 500 m`、夹角 > 150°、横向线距 `< 12 m`）时，可用 `TrainMeetingCoupler(hostEngine, oncomingEngine)` 替代普通混合，以获得：
- 双层隔声窗 24 dB/oct 低通透传；
- 车头/车尾气动交会压力波冲击 + 侧壁湍流与车厢间距节拍脉动；
- 瞬时车内耳压阻尼感与左/右窗定向定位。

每 tick 更新其几何字段即可（均为无锁 `volatile`）：
```java
coupler.hostSpeedMps = hostSpeedMps;
coupler.oncomingSpeedMps = oncomingSpeedMps;
coupler.oncomingHeadRelX = signedAheadMeters;   // >0 在前方接近，<=0 已过本车窗
coupler.oncomingLengthMeters = oncomingTotalLen;
coupler.trackSpacingMeters = lateralDistMeters; // 通常 4.5 ~ 6.0 m
coupler.passingSideSign = isOnLeftTrack ? -1.0f : 1.0f;
coupler.environmentType = currentEnv;
coupler.enabled = true;
```

---

## 8. 第 7 步：MC 环境识别与特殊声学事件接线

### 轻量环境识别建议（每 5~10 tick 采样一次，不要每帧扫描大量方块！）

| 目标 `EnvironmentType` | Minecraft 推荐判定启发式 |
|---|---|
| `TUNNEL` | 列车/听者头顶 1~6 格内有不透明实心顶盖 **且** 左右两侧 2~5 格内有墙体封闭 |
| `STATION_PLATFORM` | 附近存在站台方块标签 / 站台雨棚结构，或列车处于停站/进出站信号区间 |
| `NOISE_BARRIER` | 轨道左右 2~4 格存在 2~4 格高侧墙，但头顶露天可见天空 |
| `VIADUCT` | 轨枕正下方悬空（向下 4~15 格为空气）或命中高架桥结构标签 |
| `OPEN_FIELD` | 以上均不满足时的露天路基默认环境 |

> **自动隧道压力波**：只要 `snap.listener.environmentType` 从非 `TUNNEL` 切入 `TUNNEL`（或从 `TUNNEL` 切出），引擎会自动按当前车速触发平滑洞口压力波与耳压阻尼（低速 `< 45 km/h` 自动保持温和无冲击），也可手动调用 `engine.triggerTunnelPortal(entering, speedMps)`。

### 特殊声学事件 API 一览（全部零分配、可在游戏线程直接调用）

| 玩法事件 | 调用方法 | 说明 |
|---|---|---|
| 空压机启停 | `engine.setAirCompressorEnabled(boolean)` | 开启产生打风脉动；关闭自动触发气动卸荷泄气声 |
| 牵引冷却风机 | `engine.setTractionBlowerEnabled(boolean)` | 停车或运行时控制风机低鸣 |
| 曲线轮缘啸叫 | `engine.setCurveFlangeIntensity(float 0..1)` | 按当前轨道曲率半径映射强度，直线传 `0.0f` |
| 过道岔冲击 | `engine.triggerSwitchImpact(float 0.2..1.5)` | 车轮经过道岔辙叉节点时触发双轮对金属撞击声 |
| 受电弓离线电弧 | `engine.triggerPantographArc(float 0.25..1.5)` | 仅在带受电弓车厢上触发瞬态高压滋啪声（雨雪/过分相适用） |
| 隧道洞口冲击 | `engine.triggerTunnelPortal(boolean entering, float speedMps)` | 手动补发进/出隧道压力波与客室耳压感 |

---

## 9. 第 8 步：常见坑位排查与实机验收清单

### 常见问题排查

1. **进游戏完全没声音**：
   - 检查 `openAlOutput.getErrorCount()`、`getLastErrorMessage()` 与 `getLastAlErrorCode()`。
   - 检查是否误在游戏主线程调用 `initOpenAlResources()` 而 OpenAL 上下文仅绑定在 MC 音频线程（`HOST_MANAGED` 跨线程会直接抛出 `IllegalStateException` 提示线程 ID 不一致）。
   - 检查 `sceneMixer.getEngineCount() > 0` 以及 `snap.valid` 是否已提交过至少一次快照。
2. **声音全是炒豆 / 断续卡顿**：
   - 先看 `openAlOutput.getUnderrunCount()`：若持续增长，说明 `serviceOnce()` 调度间隔超过缓冲队列时长（例如 50 ms 才调一次但队列只有 42.6 ms），调大 `bufferCount` 或提高调度频率即可。
   - 核对速度单位：忘记把 `blocks/tick × 20` 会导致速度小 20 倍；反过来误把 `km/h` 直接当 `m/s` 会让马赫数爆表触发限幅。
3. **车外多普勒方向反了或左右声道反了**：
   - 检查 `lis.setOrientation(look.x, look.y, look.z, up.x, up.y, up.z)` 传的是 MC 的相机朝向 `look` 与上向量 `up`（引擎右耳向量定义为 `forward × up`，与 MC 右手系完全一致）。

### 真实 Minecraft / NeoForge 实机联调验收清单

首次将引擎接入模组后，建议按以下 8 项实机逐一打勾验证：

- [ ] **进世界初始化**：加载世界无报错，`openAlOutput.getErrorCount() == 0`，确认 `isUsingFloat32()` 日志正常（Float32 或 Int16 降级均清晰无杂音）。
- [ ] **单车客室全速域**：`0 → 350 km/h` 加速、惰行、再生制动，四阶段 PWM 连续平滑，无爆音与削波。
- [ ] **站台车外听感**：站台静止，列车 `35 km/h` 进出站 VVVF 清晰；`> 80 km/h` VVVF 迅速隐没，高速飞站以气动与轮轨为主。
- [ ] **90° 大弯道列车**：列车走大弯道时站于弯道内外侧，声音距离与左右声像贴合实际车厢位置，不提前静音。
- [ ] **隧道进出与耳压**：`350 km/h` 进隧道有自然洞口压迫感与耳压恢复，`45 km/h` 进隧道柔和无突兀巨响。
- [ ] **双车并发与交会**：两列 16 编组列车同时经过时静止风噪不叠加，车内高速交会左/右窗方向清晰、无爆音。
- [ ] **暂停与音量联动**：按 `ESC` 暂停时立即静音暂停，恢复后无缝续播；拖动游戏主音量滑块即时生效。
- [ ] **设备重载与退服零泄漏**：按 `F3+T` 重载资源、拔插耳机切换设备、退出世界并重新进入，均无崩溃、无重音残留、无 AL 句柄泄漏。

## 轮轨冲击与制动声接入

真实轮对事件、摩擦制动与阀门状态的单位、线程约束、旧预设迁移及已知限制见[轮轨冲击与制动声接入说明](WHEEL_RAIL_BRAKE_AUDIO.md)。
