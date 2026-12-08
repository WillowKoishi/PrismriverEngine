# 轮轨冲击与制动声：宿主接入

本页描述当前实现和它的边界。所有内置声学参数为 **ESTIMATED**，不是 CRH380AL 实测值；听感与实车一致性仍须使用有权使用的参考录音和人工试听确认。PrismriverEngine 只接受宿主提供的状态和事件，不查询 Minecraft、轨道区块或权威制动控制。

## 快照：实际制动状态

每次 `beginSnapshotWrite()` 返回可复用的三缓冲槽。新字段会清空，因此宿主必须在每次提交时完整填充实际有效的数据，不能依赖前一个槽保留的数据。`AudioSnapshot.timestampNanos` 和事件时间必须在同一个单调的模拟时钟域；`topologyVersion` 与当前 `VehicleAcousticGraph` 版本一致。世界切换、瞬移、时钟重置时递增 `sessionEpoch`；epoch 必须单调递增。暂停时设置 `simulationPaused` 并停止生产事件。

```java
AudioSnapshot s = engine.beginSnapshotWrite();
s.sessionEpoch = sessionEpoch;
s.topologyVersion = graph.getVersion();
s.timestampNanos = simulationTimeNanos;
s.simulationPaused = paused;
// 还需按已有接口填充车厢、转向架、监听器和数量。
BogieRuntimeState b = s.bogies[bogieIndex];
b.stableId = stableBogieId; // 非零且在本车辆身份内稳定；零表示按 topologyVersion+bogieIndex 回退
b.brake.valid = true;
b.brake.validMask = BrakeRuntimeState.FORCE | BrakeRuntimeState.WHEEL_ANGULAR_SPEED;
b.brake.frictionBrakeForceN = actualFrictionForceN; // N，转向架合计，不含电制动
b.brake.wheelAngularSpeedRadS = actualWheelAngularSpeed; // rad/s，可带方向
b.brake.wheelSlideProtectionActive = wspActive;
engine.commitSnapshotWrite();
```

有效掩码支持 `FORCE`、`TORQUE`、`NORMALIZED`、`WHEEL_ANGULAR_SPEED` 和 `TEMPERATURE`。有力矩与轮角速度时优先按 `T × ω` 估计激励；只有力时使用 `F × |ω| × R`。未知轮速只有在宿主明确设置 `ASSUME_PURE_ROLLING` 且 WSP 未激活时，才用列车速度近似。`NORMALIZED` 是实际摩擦制动强度的显式回退，不是制动手柄开度。输入缺失时新摩擦声静默。电制动继续使用原有电机状态，拖车也可提交摩擦状态。

阀门/气路按实际设备位置填写车厢级 `CarriageRuntimeState.brakeActuator`，避免把一个阀门重复挂在两个转向架上：

```java
var valve = s.carriages[carriageIndex].brakeActuator;
valve.valid = true;
valve.brakeProfileId = "estimated_disc_brake";
valve.validMask = BrakeActuatorRuntimeState.EXHAUST_FLOW;
valve.exhaustFlowNormalized = actualFlow01; // 无流动时明确填 0
```

`INTAKE_FLOW`、`EXHAUST_FLOW` 分别代表进气与排气。无流量但压力有效时可提供 `CYLINDER_PRESSURE`（Pa 表压），实现会用压力变化生成短时、有上限的近似代理；它不能唯一反推出真实气路。当前仅 `PNEUMATIC` 执行器合成气流声，其他执行器类型不会被误当成压缩空气。停车持闸不产生持续摩擦声，显式排气可在静止时发生。

## 离散事件：真实轮对与轨道

**只有一个生产者**可向 `offerWheelRailImpact()` 或队列写入；UI 等其他来源应先汇入宿主游戏/模拟线程。可复用事件对象：队列在 `offer` 时复制字段。每个 epoch 的 `eventId` 必须唯一，事件按模拟时间递增送入。队列默认容量 1024，满时拒绝新事件并增加 `droppedCount()`，不会覆盖未消费的事件；`outOfOrderCount()`、`highWaterMark()` 可检查输入与容量。音频线程只记住最近 256 个事件 ID 用于防重复，宿主仍需保证 ID 唯一。

```java
WheelRailImpactEvent event = reusableEvent;
event.sessionEpoch = sessionEpoch;
event.eventId = nextUniqueEventId++;
event.timestampNanos = exactCrossingSimulationNanos;
event.topologyRevision = graph.getVersion();
event.bogieId = stableBogieId;
event.carriageIndex = carriageIndex;
event.axleIndex = axleIndex;
event.railSideMask = 3; // 双轨合并为一个轮对事件；1=左，2=右
event.type = TrackImpactType.INSULATED_JOINT;
event.speedMps = axleSpeedMps;
event.severity = 0.6f;
event.x = worldX; event.y = worldY; event.z = worldZ; // double 世界坐标
event.vx = velocityX; event.vy = velocityY; event.vz = velocityZ;
boolean accepted = engine.offerWheelRailImpact(event);
```

`effectiveUnsprungMassKg`、`discontinuityHeightM`、`discontinuityLengthM` 未知时保留 `NaN`。已知高度为零意味着没有此不平顺激励。`trackProfileRef` 可引用预设 `trackAcoustics`，轨道类型及其强度与车辆 `wheelRailImpact` 调音独立。冲量是经验声学强度，不是接触力求解。

`TrackCrossingCollector` 帮助宿主按每个轮对的起止里程扫描真实接头、倒车与多交点，按时间排序后统一入队；`addWheelFlat` 以实际未回绕轮角的整转交点生成扁疤事件。`relocated=true` 时不会扫过中间整条线路。真实轨道拓扑、轮对位置、速度及不连续物仍须由宿主提供，不能把所有轨道图节点当接头。Studio 的 25 m 有缝轨演示默认关闭，只有显式启用才产生虚拟接头。

## 时间、空间和旧接口

事件时间以音频块内采样点调度；44.1/48 kHz 的理想输入在自动测试中均达到 ≤1 个采样误差。该数字不包括宿主 20 Hz 位置插值误差，也不是设备端同步精度。JavaSound / OpenAL 后端向渲染器提供队列时长上界及 50 ms 生产者余量，防止音频预缓冲把新事件误判过期；这会增加事件的可听延迟。OpenAL 的 `getQueuedAudioUpperBoundMs()` 是已排队采样时长上界，不包括设备延迟和当前缓冲播放偏移。迟到超过 50 ms 的事件被丢弃；少量迟到事件从当前块淡入，历史不会倒放。长时间停止后依据新快照重新锚定时钟。

冲击归入 `WHEEL_RAIL`，新增 `BRAKE` 在总线枚举尾部；两个总线均可独奏、静音及调增益。车内仅处理本车和邻车，车外按位置、距离与声像播放，钢轨与轮/转向架响应分别定位；声部不足时近处冲击优先，旧声部淡出。`RenderStats` 暴露事件、裁剪、声部超限与替换计数。轨道声源不经过整列车线源的移动多普勒。当前车外传播延迟在触发时按距离估计，移动轮源没有完整连续多普勒求解。

旧 `railJointSpacingMeters` 和 `railJointStrength` 仍可读写，但不再在连续滚动声里自动合成假接头；需要模拟有缝线路时显式使用宿主事件或 Studio 虚拟轨道。旧 `triggerSwitchImpact(float)` / 快照序号仍可用作单次演示，无法还原原本未记录的多个事件时间或强度，也不再自动编造第二轴。没有 `wheelRailImpact` 时，沿用旧 `switchImpactGain` 作为主增益；旧预设没有制动 profile/state 时静默，不影响既有 VVVF。

## 验证与当前限制

- `bash ./gradlew :prismriver-bench:verifyAcoustics`：隔离声源、时序、队列、暂停/重启、制动、声像和热路径分配检查；`check` 也会执行。
- `bash ./gradlew :prismriver-bench:run`：原有综合验证及性能场景。
- `bash ./gradlew :prismriver-bench:benchmarkAcoustics`：合成压力场景，报告 P50/P95/P99/max、分配、声部和队列统计；离线运行的 underrun 计数不能代表真实设备表现。
- Studio 提供纯摩擦、混合、WSP 脉冲和静止缓解演示，以及撞击总增益和可选有缝轨。完整的分层冲击/制动实验室、可编辑模态、频谱及逐层 stem 导出尚未完成。
- 当前实现尚未包含真实 CRH-HeXie 轮对/制动力接线、阀机械点击和闸片接触的独立事件、完整设备类型专属 DSP、现场录音标定或人体听感验收。负载测试不等于对全部 1/2/4/8 列、8/16/128 辆组合和真实 OpenAL 设备的全面测量。

轮轨冲击的轮、轨、轨枕/支承可分别贡献辐射声，实际强度与速度和不连续几何有关；具体车型仍需测量标定。参考：[铁路综合技术研究所的接头冲击源贡献研究](https://www.jstage.jst.go.jp/article/jsmeenv/2013.23/0/2013.23_66/_article/-char/en)、[Wu 与 Thompson 的轮轨接头冲击模型](https://www.sciencedirect.com/science/article/pii/S0022460X03007090)。
