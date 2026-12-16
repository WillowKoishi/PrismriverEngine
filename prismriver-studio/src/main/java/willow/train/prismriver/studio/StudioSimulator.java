package willow.train.prismriver.studio;

import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.api.TractionMode;
import willow.train.prismriver.api.TrackCrossingCollector;
import willow.train.prismriver.api.TrackImpactType;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.BogieRuntimeState;
import willow.train.prismriver.physics.BrakeRuntimeState;
import willow.train.prismriver.physics.BrakeActuatorRuntimeState;
import willow.train.prismriver.physics.CarriageRuntimeState;
import willow.train.prismriver.profile.BogieAcousticProfile;
import willow.train.prismriver.profile.GearboxAcousticProfile;
import willow.train.prismriver.profile.MotorAcousticProfile;
import willow.train.prismriver.profile.VehiclePreset;
import willow.train.prismriver.profile.WheelRailAcousticProfile;
import willow.train.prismriver.runtime.PrismriverEngine;

/**
 * Interactive CRH train kinematics & scenario simulator feeding {@link PrismriverEngine}
 * at 60 Hz via the lock-free triple-buffer snapshot API.
 */
public final class StudioSimulator {

    public enum Scenario {
        MANUAL("手动控制"),
        FULL_ACCEL_486("测试：0 → 486.1 km/h 加速扫频（时间压缩）"),
        STATION_DEPART("自动：车内发车 (0 → 180 km/h)"),
        FLYBY_350("自动：350 km/h 通过 · 25 m / 3.5 m"),
        FLYBY_486("自动：486.1 km/h 极速车外通过"),
        REGEN_BRAKE("自动：再生制动 (350 → 0 km/h)"),
        FRICTION_BRAKE("制动实验：纯摩擦 (80 → 0 km/h)"),
        MIXED_BRAKE("制动实验：混合制动 (80 → 0 km/h，估算曲线)"),
        WSP_BRAKE("制动实验：低速防滑排气脉冲"),
        STATIC_BRAKE_RELEASE("制动实验：静止缓解排气"),
        ZERO_SPEED_HOLD("测试：零速励磁转矩保持"),
        MIXED_WHEEL_SLIP("测试：混装转向架 + 1单元空转打滑"),
        PLATFORM_SERVICE_DEPART("站台：正常出站（车头旁起步至整列驶离）"),
        PLATFORM_DEPART("站台：出站起步加速 (0 → 160 km/h，时间压缩)"),
        PLATFORM_SERVICE_ARRIVAL("站台：常用制动进站 (72 → 0 km/h，400 m 参考工况)"),
        PLATFORM_ARRIVE("站台：混合制动停靠 (160 → 0 km/h，时间压缩)"),
        PLATFORM_SLOW_ARRIVAL("站台：缓速进站 (40 → 0 km/h，约 75 秒)"),
        PLATFORM_BRAKE_PREVIEW("站台：刹车试听 (16 → 0 km/h，30 秒)"),
        PLATFORM_PASS_270("站台：270 km/h 通过 · 15 m（估速）"),
        PLATFORM_LOW_PASS("站台：低速 45 km/h 缓慢通过"),
        PLATFORM_MID_PASS("站台：中速 180 km/h 过渡通过"),
        PLATFORM_HIGH_FLYBY("站台：350 km/h 正线高速飞站"),
        PLATFORM_RECORD_FLYBY("站台：486.1 km/h 极速飞站");

        public final String label;
        Scenario(String label) { this.label = label; }
        @Override public String toString() { return label; }

        boolean isDeparture() {
            return this == PLATFORM_SERVICE_DEPART || this == PLATFORM_DEPART;
        }

        boolean isSlowArrival() {
            return this == PLATFORM_SLOW_ARRIVAL || this == PLATFORM_BRAKE_PREVIEW;
        }

        boolean isArrival() {
            return this == PLATFORM_ARRIVE || isSlowArrival() || this == PLATFORM_SERVICE_ARRIVAL;
        }

        boolean isConstantSpeedPass() {
            return switch (this) {
                case FLYBY_350, FLYBY_486, PLATFORM_LOW_PASS, PLATFORM_MID_PASS,
                        PLATFORM_PASS_270, PLATFORM_HIGH_FLYBY, PLATFORM_RECORD_FLYBY -> true;
                default -> false;
            };
        }
    }

    private volatile StationRun station;
    private final PrismriverEngine engine;
    private volatile VehicleAcousticGraph graph;

    // Interactive state
    public volatile Scenario scenario = Scenario.MANUAL;
    public volatile ListenerType listenerType = ListenerType.PASSENGER_CABIN;
    public volatile willow.train.prismriver.api.EnvironmentType environmentType = willow.train.prismriver.api.EnvironmentType.VIADUCT;
    public volatile float ambientWindMps = 4.5f;
    public volatile int listenerCarriageIndex = 4;
    public volatile float listenerExtX = 0.0f;
    public volatile float listenerHeight = 1.7f;
    public volatile float listenerExtZ = 14.0f; // meters lateral offset from track centerline

    public volatile float speedKmh = 45.0f;
    /** Studio demonstration inputs, not inferred from acceleration or traction command. */
    public volatile boolean virtualJointTrackEnabled = false;
    public volatile boolean manualFrictionEnabled = false;
    public volatile float manualFrictionForceN = 30000.0f;
    public volatile float manualWheelSpeedScale = 1.0f;
    public volatile float manualValveExhaust = 0.0f;
    public volatile float manualAccelMps2 = 0.0f; // manual acceleration in m/s^2 (-2.0 .. +2.0)
    public volatile float manualSpeedLimitKmh = 486.1f; // target upper speed clamp for manual acceleration
    public volatile boolean autoCoupleTraction = true; // couple traction/regen mode to manual acceleration sign
    public volatile TractionMode tractionMode = TractionMode.TRACTION;
    public volatile float torqueNormalized = 0.72f;
    public volatile float fluxNormalized = 0.85f;
    public volatile boolean mixedBogiesEnabled = false;
    public volatile boolean wheelSlipUnit1Enabled = false;
    public volatile boolean roofPantographsEnabled = true;
    public volatile boolean decoupledAtMid = false;

    public volatile float trainHeadX = 180.0f; // longitudinal train head world X (meters)
    private double scenarioTimeSec = 0.0;
    private float stopElapsed = Float.POSITIVE_INFINITY;
    private static final float PLATFORM_DECEL = 1.62f; // compressed station demonstration
    private static final float PLATFORM_ENTRY_SPEED = 160f / 3.6f;
    // A separate uncompressed service approach. Average net deceleration ~0.15 m/s².
    private static final float SLOW_ENTRY_MPS = 40 / 3.6f;
    static final int SLOW_STOP_SECONDS = 75;
    static final int BRAKE_PREVIEW_SECONDS = 30;

    private int slowStopSeconds() {
        return scenario == Scenario.PLATFORM_BRAKE_PREVIEW ? BRAKE_PREVIEW_SECONDS : SLOW_STOP_SECONDS;
    }

    // The preview starts within the same approach. Integrate backwards from
    // the platform stop so both eight- and sixteen-car trains stop alongside.
    private double slowTimeLeft() {
        return Math.max(0, slowStopSeconds() - scenarioTimeSec);
    }

    private float slowHeadX() {
        double remaining = slowTimeLeft();
        return graph.getSnapshot().trainLength * .46f
                - (float) (.5 * SLOW_ENTRY_MPS / SLOW_STOP_SECONDS * remaining * remaining);
    }

    private final TrackCrossingCollector crossingCollector = new TrackCrossingCollector(1024);
    private final TrackCrossingCollector.AxleSweep axleSweep = new TrackCrossingCollector.AxleSweep();
    private double previousHeadX = Double.NaN;
    private long previousTimeNanos, previousTopology = Long.MIN_VALUE, studioEpoch, nextImpactId = 1;

    public StudioSimulator(PrismriverEngine engine, VehicleAcousticGraph graph) {
        this.engine = engine;
        this.graph = graph;
        station = new StationRun(graph.getSnapshot());
    }

    public VehicleAcousticGraph getGraph() {
        return graph;
    }

    StudioSimulator copyForPlatformExport(PrismriverEngine renderer) {
        StudioSimulator scene = new StudioSimulator(renderer, graph);
        scene.setScenario(scenario);
        scene.environmentType = environmentType;
        scene.ambientWindMps = ambientWindMps;
        if (scenario.isConstantSpeedPass()) {
            scene.tractionMode = tractionMode;
            scene.torqueNormalized = torqueNormalized;
            scene.fluxNormalized = fluxNormalized;
        }
        if (scenario.isArrival()) scene.listenerExtX = listenerExtX;
        scene.listenerExtZ = listenerExtZ;
        scene.listenerHeight = listenerHeight;
        if (scenario.isConstantSpeedPass() && scenario != Scenario.PLATFORM_PASS_270) scene.trainHeadX = -320;
        scene.virtualJointTrackEnabled = virtualJointTrackEnabled;
        scene.roofPantographsEnabled = roofPantographsEnabled;
        scene.wheelSlipUnit1Enabled = wheelSlipUnit1Enabled;
        return scene;
    }

    int platformFrames(int sampleRate) {
        if (scenario.isSlowArrival()) return (slowStopSeconds() + 3) * sampleRate;
        if (scenario == Scenario.PLATFORM_ARRIVE) return 31 * sampleRate;
        if (scenario == Scenario.PLATFORM_SERVICE_ARRIVAL) return (StationRun.STOP_SECONDS + 3) * sampleRate;
        if (scenario.isDeparture()) {
            float range = Math.min(engine.getPreset().exterior.cullDistMeters, engine.getConfig().maxDelayDistanceMeters);
            float distance = graph.getSnapshot().trainLength - trainHeadX + range;
            if (scenario == Scenario.PLATFORM_SERVICE_DEPART)
                return new StationRun(graph.getSnapshot()).departureSeconds(distance,
                        engine.getConfig().speedOfSoundMps, range) * sampleRate;
            float accel = 5.8f / 3.6f;
            float top = 160 / 3.6f;
            float ramp = Math.min(top / accel, (float) Math.sqrt(2 * distance / accel));
            float cruise = Math.max(0, distance - .5f * accel * ramp * ramp) / top;
            return (int) Math.ceil(ramp + cruise + 2 + range / engine.getConfig().speedOfSoundMps) * sampleRate;
        }
        if (scenario == Scenario.PLATFORM_PASS_270) {
            // Allow the last reflected field to recede before the next pass.
            float end = Math.min(engine.getPreset().exterior.cullDistMeters, engine.getConfig().maxDelayDistanceMeters);
            float seconds = (graph.getSnapshot().trainLength - trainHeadX + end) / (speedKmh / 3.6f)
                    + end / engine.getConfig().speedOfSoundMps + 1;
            return (int) Math.floor(seconds) * sampleRate;
        }
        return Math.round(sampleRate * (graph.getSnapshot().trainLength + 320 - trainHeadX)
                / (speedKmh / 3.6f));
    }

    public void setScenario(Scenario next) {
        stopElapsed = Float.POSITIVE_INFINITY;
        if (scenario == Scenario.MIXED_WHEEL_SLIP && next != Scenario.MANUAL) {
            wheelSlipUnit1Enabled = false;
            setMixedBogiesEnabled(false);
        }
        this.scenario = next;
        this.scenarioTimeSec = 0.0;
        if (next != Scenario.MANUAL) {
            this.manualAccelMps2 = 0.0f;
            studioEpoch++;
            previousHeadX = Double.NaN;
            if (next.name().startsWith("PLATFORM_")) listenerHeight = 1.7f;
            if (listenerType == ListenerType.EXTERIOR) trainHeadX = listenerExtX + graph.getSnapshot().trainLength * .46f;
        }
        switch (next) {
            case FULL_ACCEL_486 -> {
                speedKmh = 0.0f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.90f;
                fluxNormalized = 0.92f;
            }
            case STATION_DEPART -> {
                if (listenerType == ListenerType.EXTERIOR) listenerType = ListenerType.PASSENGER_CABIN;
                prepareDeparture(StationRun.RELEASE_END);
                fluxNormalized = 0.88f;
            }
            case FLYBY_350 -> {
                listenerType = ListenerType.EXTERIOR;
                speedKmh = 350.0f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.55f;
                fluxNormalized = 0.85f;
                listenerExtX = 0.0f;
                environmentType = willow.train.prismriver.api.EnvironmentType.OPEN_FIELD;
                ambientWindMps = 0;
                listenerExtZ = 25.0f;
                listenerHeight = 3.5f;
                trainHeadX = -320.0f;
            }
            case FLYBY_486 -> {
                listenerType = ListenerType.EXTERIOR;
                speedKmh = 486.1f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.95f;
                fluxNormalized = 0.85f;
                listenerExtX = 0.0f;
                listenerExtZ = 14.0f;
                listenerHeight = 1.7f;
                trainHeadX = -380.0f;
            }
            case REGEN_BRAKE -> {
                speedKmh = 350.0f;
                tractionMode = TractionMode.REGEN_BRAKING;
                torqueNormalized = -0.75f;
                fluxNormalized = 0.85f;
            }
            case FRICTION_BRAKE, MIXED_BRAKE -> {
                speedKmh = 80.0f;
                tractionMode = next == Scenario.MIXED_BRAKE ? TractionMode.REGEN_BRAKING : TractionMode.OFF;
                torqueNormalized = next == Scenario.MIXED_BRAKE ? -.65f : 0;
            }
            case WSP_BRAKE -> { speedKmh = 20.0f; tractionMode = TractionMode.OFF; torqueNormalized = 0; }
            case STATIC_BRAKE_RELEASE -> { speedKmh = 0; tractionMode = TractionMode.OFF; torqueNormalized = 0; }
            case ZERO_SPEED_HOLD -> {
                speedKmh = 0.0f;
                tractionMode = TractionMode.HOLD_EXCITED;
                torqueNormalized = 0.65f;
                fluxNormalized = 0.95f;
            }
            case MIXED_WHEEL_SLIP -> {
                speedKmh = 95.0f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.80f;
                mixedBogiesEnabled = true;
                wheelSlipUnit1Enabled = true;
                rebuildFormationIfNeeded();
            }
            case PLATFORM_SERVICE_DEPART, PLATFORM_DEPART -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                prepareDeparture(next == Scenario.PLATFORM_DEPART ? 1.5f : StationRun.RELEASE_END);
                fluxNormalized = .88f;
                listenerExtX = 0.0f;
                listenerExtZ = 4.5f;
                // Stand near the leading cab for the full-length departure.
                trainHeadX = next == Scenario.PLATFORM_SERVICE_DEPART ? 12 : graph.getSnapshot().trainLength * .46f;
            }
            case PLATFORM_SERVICE_ARRIVAL -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                listenerExtX = 0;
                listenerExtZ = 4.5f;
                trainHeadX = graph.getSnapshot().trainLength * .46f - StationRun.STOP_DISTANCE;
                fluxNormalized = .84f;
                updateServiceBrake();
            }
            case PLATFORM_SLOW_ARRIVAL, PLATFORM_BRAKE_PREVIEW -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                listenerExtX = 0;
                listenerExtZ = 7;
                trainHeadX = slowHeadX();
                fluxNormalized = .84f;
                updateServiceBrake();
            }
            case PLATFORM_ARRIVE -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                fluxNormalized = .84f;
                updateServiceBrake();
                listenerExtX = 0.0f;
                listenerExtZ = 4.5f;
                trainHeadX = graph.getSnapshot().trainLength * .46f
                        - PLATFORM_ENTRY_SPEED * PLATFORM_ENTRY_SPEED / (2 * PLATFORM_DECEL);
            }
            case PLATFORM_LOW_PASS -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                speedKmh = 45.0f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.65f;
                fluxNormalized = 0.88f;
                listenerExtX = 0.0f;
                listenerExtZ = 4.5f;
                trainHeadX = -110.0f;
            }
            case PLATFORM_MID_PASS -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                speedKmh = 180.0f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.60f;
                fluxNormalized = 0.85f;
                listenerExtX = 0.0f;
                listenerExtZ = 5.5f;
                trainHeadX = -260.0f;
            }
            case PLATFORM_PASS_270, PLATFORM_HIGH_FLYBY -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                speedKmh = next == Scenario.PLATFORM_PASS_270 ? 270 : 350;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.62f;
                fluxNormalized = 0.85f;
                listenerExtX = 0.0f;
                listenerExtZ = next == Scenario.PLATFORM_PASS_270 ? 15 : 6.5f;
                trainHeadX = next == Scenario.PLATFORM_PASS_270 ? -480 : -340;
            }
            case PLATFORM_RECORD_FLYBY -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                speedKmh = 486.1f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.92f;
                fluxNormalized = 0.90f;
                listenerExtX = 0.0f;
                listenerExtZ = 7.5f;
                trainHeadX = -380.0f;
            }
            default -> {}
        }
    }

    public void setMixedBogiesEnabled(boolean enabled) {
        if (this.mixedBogiesEnabled != enabled) {
            this.mixedBogiesEnabled = enabled;
            rebuildFormationIfNeeded();
        }
    }

    public void setDecoupledAtMid(boolean decoupled) {
        if (this.decoupledAtMid != decoupled) {
            this.decoupledAtMid = decoupled;
            if (graph != null && graph.getCarriages().size() > 5) {
                if (decoupled) {
                    graph.decoupleCarriages(4, 5);
                } else {
                    graph.coupleCarriages(4, 5);
                }
                engine.updateTopology(graph);
            }
        }
    }

    public void rebuildFormationIfNeeded() {
        VehiclePreset preset = engine.getPreset();
        if (preset == null) return;
        int cars = preset.defaultCars;
        VehicleAcousticGraph g = VehicleAcousticGraph.buildFormation(preset);

        if (mixedBogiesEnabled && preset.bogies.containsKey("mixed_alt_powered_bogie")) {
            // Replace both powered bogies on cars 4–6 (zero-based indices 3–5).
            for (int b = 0; b < g.getBogies().size(); b++) {
                VehicleAcousticGraph.BogieNode bn = g.getBogies().get(b);
                if (bn.powered && (bn.carriageIndex == 3 || bn.carriageIndex == 4 || bn.carriageIndex == 5)) {
                    g.setBogieProfile(b, "mixed_alt_powered_bogie", true);
                }
            }
        }
        if (decoupledAtMid && cars > 5) {
            g.decoupleCarriages(4, 5);
        }
        this.graph = g;
        station = new StationRun(g.getSnapshot());
        engine.updateTopology(g);
    }

    /**
     * Advances simulation by {@code dtSec} and publishes a zero-allocation snapshot to the audio engine.
     */
    public void stepAndPublish(float dtSec) {
        scenarioTimeSec += dtSec;
        float oldSpeed = speedKmh;
        updateScenarioKinematics(dtSec);
        if (speedKmh == 0 && oldSpeed > 0) stopElapsed = 0;
        else if (speedKmh > 0) stopElapsed = Float.POSITIVE_INFINITY;
        else stopElapsed += dtSec;

        VehiclePreset preset = engine.getPreset();
        if (preset == null || graph == null) return;

        float speedMps = Math.max(0.0f, speedKmh / 3.6f);
        VehicleAcousticGraph.TopologySnapshot topology = graph.getSnapshot();
        int carCount = graph.getCarriages().size();
        float totalLen = topology.trainLength;

        // Advance train position along +X track; wrap cleanly for continuous flyby testing
        if (scenario == Scenario.PLATFORM_SERVICE_ARRIVAL) {
            trainHeadX = totalLen * .46f - StationRun.STOP_DISTANCE + station.arrivalDistance;
        } else if (scenario.isSlowArrival()) {
            trainHeadX = slowHeadX();
        } else {
            trainHeadX += (speedMps + oldSpeed / 3.6f) * .5f * dtSec;
        }
        if (listenerType == ListenerType.EXTERIOR) {
            float clear = Math.min(preset.exterior.cullDistMeters, engine.getConfig().maxDelayDistanceMeters)
                    * (1 + speedMps / engine.getConfig().speedOfSoundMps) + 120;
            if (!scenario.isDeparture() && scenario != Scenario.STATION_DEPART
                    && trainHeadX - totalLen > listenerExtX + clear) {
                trainHeadX = listenerExtX - clear;
            }
        } else {
            if (trainHeadX > 10000.0f) trainHeadX -= 10000.0f;
        }

        AudioSnapshot snap = engine.beginSnapshotWrite();
        snap.carriageCount = carCount;
        snap.bogieCount = graph.getBogies().size();
        snap.topologyVersion = graph.getVersion();
        // Keep axle sweeps on the simulated timeline, including faster-than-real-time exports.
        snap.timestampNanos = previousTimeNanos == 0 ? 1L
                : previousTimeNanos + Math.round(dtSec * 1_000_000_000.0);
        boolean relocated = Double.isFinite(previousHeadX)
                && (Math.abs(trainHeadX - previousHeadX) > Math.max(15.0, speedMps * dtSec * 4.0 + 2.0)
                    || previousTopology != snap.topologyVersion);
        if (relocated) studioEpoch++;
        snap.sessionEpoch = studioEpoch;
        snap.trainSpeedMps = speedMps;

        for (int c = 0; c < carCount; c++) {
            VehicleAcousticGraph.CarriageNode cn = graph.getCarriages().get(c);
            CarriageRuntimeState cs = snap.carriages[c];
            cs.carriageIndex = c;
            cs.carriageId = cn.carriageId;
            cs.carbodyProfileId = cn.carbodyProfileId;
            cs.lengthMeters = cn.lengthMeters;
            cs.roofEquipmentActive = roofPantographsEnabled && cn.roofRaised;
            cs.x = trainHeadX - topology.centerFromHead[c];
            cs.y = 1.5f;
            cs.z = 0.0f;
            cs.vx = speedMps;
            cs.vy = 0.0f;
            cs.vz = 0.0f;
            cs.forwardX = 1.0f;
            cs.forwardY = 0.0f;
            cs.forwardZ = 0.0f;
            if (!cn.bogieIndices.isEmpty()) {
                VehicleAcousticGraph.BogieNode valveBogie = graph.getBogies().get(cn.bogieIndices.get(0));
                BogieAcousticProfile valveProfile = preset.getBogie(valveBogie.bogieProfileId);
                if (valveProfile != null && valveProfile.brakeProfileRef != null) {
                    float valveTime = (float) scenarioTimeSec - (c % 4) * .032f;
                    float exhaust = switch (scenario) {
                        case STATIC_BRAKE_RELEASE -> releaseFlow(valveTime);
                        case STATION_DEPART, PLATFORM_DEPART, PLATFORM_SERVICE_DEPART ->
                                .065f * releaseFlow((float) scenarioTimeSec - .22f - c * .033f);
                        case WSP_BRAKE -> speedMps > .1f && valveTime > 0
                                ? .72f * releaseFlow((valveTime % .54f) * 3) : 0;
                        case MIXED_BRAKE, FRICTION_BRAKE, PLATFORM_ARRIVE, PLATFORM_SERVICE_ARRIVAL,
                                PLATFORM_SLOW_ARRIVAL, PLATFORM_BRAKE_PREVIEW ->
                                (scenario.isArrival() ? .23f : .53f) * releaseFlow(stopElapsed - .19f - .022f * c);
                        case MANUAL -> manualValveExhaust;
                        default -> 0;
                    };
                    if (exhaust > 0) {
                        cs.brakeActuator.valid = true;
                        cs.brakeActuator.validMask = BrakeActuatorRuntimeState.EXHAUST_FLOW;
                        cs.brakeActuator.brakeProfileId = valveProfile.brakeProfileRef;
                        cs.brakeActuator.exhaustFlowNormalized = exhaust;
                    }
                }
            }
        }

        for (int b = 0; b < snap.bogieCount; b++) {
            VehicleAcousticGraph.BogieNode bn = graph.getBogies().get(b);
            BogieRuntimeState bs = snap.bogies[b];
            CarriageRuntimeState parent = snap.carriages[bn.carriageIndex];
            bs.stableId = b + 1L;
            bs.bogieIndex = b;
            bs.carriageIndex = bn.carriageIndex;
            bs.bogieProfileId = bn.bogieProfileId;
            bs.driveGroupId = bn.driveGroupId;
            bs.powered = bn.powered;
            bs.active = true;
            bs.x = parent.x + bn.localOffsetMeters;
            bs.y = 0.5f;
            bs.z = 0.0f;
            bs.vx = speedMps;
            bs.vy = 0.0f;
            bs.vz = 0.0f;

            // Explicit example forces only for these demonstration modes; ordinary regen remains friction-free.
            boolean blended = scenario == Scenario.MIXED_BRAKE || scenario.isArrival();
            boolean demoFriction = scenario == Scenario.FRICTION_BRAKE || blended || scenario == Scenario.WSP_BRAKE;
            if (demoFriction || (scenario == Scenario.MANUAL && manualFrictionEnabled)) {
                float force = scenario == Scenario.MANUAL ? manualFrictionForceN
                        : blended ? 5000 + 30000 * (1 - electricShare()) : 40000;
                if (scenario.isArrival()) {
                    force = bn.powered ? station.residualPerBogie : station.frictionPerTrailerBogie;
                } else if (demoFriction) force *= Math.min(1, (float) scenarioTimeSec / .36f);
                bs.brake.valid = true;
                bs.brake.validMask = BrakeRuntimeState.FORCE | BrakeRuntimeState.WHEEL_ANGULAR_SPEED;
                bs.brake.frictionBrakeForceN = force;
                bs.brake.wheelAngularSpeedRadS = speedMps / .43f * (scenario == Scenario.MANUAL ? manualWheelSpeedScale : scenario == Scenario.WSP_BRAKE ? .65f : 1);
                bs.brake.wheelSlideProtectionActive = scenario == Scenario.WSP_BRAKE;
            }

            // Derive motor electrical/mechanical kinematics from actual profile parameters
            BogieAcousticProfile bp = preset.getBogie(bn.bogieProfileId);
            MotorAcousticProfile mp = bp != null ? preset.getMotor(bp.motorProfileRef) : null;
            GearboxAcousticProfile gp = bp != null ? preset.getGearbox(bp.gearboxProfileRef) : null;
            WheelRailAcousticProfile wp = bp != null ? preset.getWheelRail(bp.wheelRailProfileRef) : null;

            float wheelD = wp != null ? wp.wheelDiameterMeters : 0.86f;
            float gearRatio = gp != null ? gp.gearRatio : 69f / 29;
            int polePairs = mp != null ? mp.polePairs : 2;
            float nomSlip = mp != null ? mp.nominalSlipHz : 1.6f;

            float effSpeed = speedMps;
            if (wheelSlipUnit1Enabled && bn.powered && (bn.carriageIndex == 1 || bn.carriageIndex == 2)) {
                // Simulate 18% wheel slip on power unit 1 to verify traction clustering separates frequencies!
                effSpeed = speedMps * 1.18f;
            }
            bs.motor.deriveFromKinematics(effSpeed, wheelD, gearRatio, polePairs, nomSlip,
                    torqueNormalized, fluxNormalized,
                    bn.powered ? tractionMode : TractionMode.OFF);
        }

        // Opt-in jointed-track demonstration. All axles are collected and sorted on this producer thread.
        if (virtualJointTrackEnabled && Double.isFinite(previousHeadX) && !relocated && previousTimeNanos < snap.timestampNanos) {
            crossingCollector.begin(studioEpoch, snap.topologyVersion, nextImpactId);
            double headDelta = trainHeadX - previousHeadX;
            for (int b = 0; b < snap.bogieCount; b++) {
                BogieRuntimeState bs = snap.bogies[b];
                for (int axle = 0; axle < 2; axle++) {
                    double axleX = bs.x + (axle == 0 ? -1.25 : 1.25);
                    axleSweep.s0 = axleX - headDelta; axleSweep.s1 = axleX;
                    axleSweep.x0 = axleSweep.s0; axleSweep.x1 = axleX;
                    axleSweep.y0 = axleSweep.y1 = bs.y; axleSweep.z0 = axleSweep.z1 = bs.z;
                    axleSweep.time0Nanos = previousTimeNanos; axleSweep.time1Nanos = snap.timestampNanos;
                    axleSweep.relocated = false;
                    axleSweep.template.bogieId = bs.stableId; axleSweep.template.carriageIndex = bs.carriageIndex;
                    axleSweep.template.axleIndex = axle; axleSweep.template.type = TrackImpactType.JOINT;
                    axleSweep.template.speedMps = speedMps; axleSweep.template.severity = .6f;
                    axleSweep.template.vx = speedMps; axleSweep.template.vy = axleSweep.template.vz = 0;
                    crossingCollector.addUniformJoints(axleSweep, 25.0);
                }
            }
            crossingCollector.drainTo(engine.getImpactEventQueue());
            nextImpactId = crossingCollector.nextEventId();
        }
        previousHeadX = trainHeadX; previousTimeNanos = snap.timestampNanos; previousTopology = snap.topologyVersion;

        // Update ListenerContext (including EnvironmentType & Ambient Wind)
        snap.listener.type = listenerType;
        snap.listener.environmentType = environmentType;
        snap.environmentAtTrainHead = listenerType != ListenerType.EXTERIOR;
        snap.listener.setAmbientWind(-ambientWindMps * 0.7f, 0.0f, ambientWindMps * 0.7f);
        int clampedCar = Math.max(0, Math.min(carCount - 1, listenerCarriageIndex));
        snap.listener.carriageIndex = clampedCar;
        snap.listener.carriageId = snap.carriages[clampedCar].carriageId;
        if (listenerType == ListenerType.EXTERIOR) {
            snap.listener.setPosition(listenerExtX, listenerHeight, listenerExtZ);
            snap.listener.setVelocity(0.0f, 0.0f, 0.0f);
            float lookZ = listenerExtZ >= 0.0f ? -1.0f : 1.0f;
            snap.listener.setOrientation(0.0f, 0.0f, lookZ, 0.0f, 1.0f, 0.0f);
        } else {
            int carIdx = (listenerType == ListenerType.DRIVER_CAB) ? 0 : clampedCar;
            snap.listener.carriageIndex = carIdx;
            snap.listener.carriageId = snap.carriages[carIdx].carriageId;
            CarriageRuntimeState host = snap.carriages[carIdx];
            snap.listener.setPosition(host.x, host.y + 0.8f, host.z);
            snap.listener.setVelocity(host.vx, host.vy, host.vz);
            snap.listener.setOrientation(1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
        }

        engine.commitSnapshotWrite();
    }

    private static float releaseFlow(float seconds) {
        if (seconds <= 0 || seconds >= 1.4f) return 0;
        return Math.min(1, seconds / .026f) * (float) Math.exp(-seconds / .28f);
    }

    private void updateServiceBrake() {
        if (scenario == Scenario.PLATFORM_SERVICE_ARRIVAL) {
            station.approach(scenarioTimeSec);
            speedKmh = 3.6f * station.arrivalMps;
        } else if (scenario == Scenario.PLATFORM_ARRIVE) {
            // Only compress the demonstration clock. Do not request emergency braking.
            speedKmh = (float) Math.max(0, 160 - PLATFORM_DECEL * 3.6 * scenarioTimeSec);
            station.brake(speedKmh, StationRun.ENTRY_MPS / StationRun.STOP_SECONDS);
        } else {
            speedKmh = (float) (40 * slowTimeLeft() / SLOW_STOP_SECONDS);
            station.brake(speedKmh, SLOW_ENTRY_MPS / SLOW_STOP_SECONDS);
        }
        torqueNormalized = station.torque;
        tractionMode = torqueNormalized < 0 ? TractionMode.REGEN_BRAKING
                : speedKmh > 0 ? TractionMode.COASTING : TractionMode.OFF;
    }

    private float electricShare() {
        float t = Math.max(0, Math.min(1, (speedKmh - 4) / 28));
        return t * t * (3 - 2 * t);
    }

    private void prepareDeparture(float departureTime) {
        speedKmh = 0;
        float build = Math.max(0, Math.min(1, 1 + ((float) scenarioTimeSec - departureTime) / .61f));
        tractionMode = build > 0 ? TractionMode.HOLD_EXCITED : TractionMode.OFF;
        station.depart(0, 0);
        torqueNormalized = station.torque * build * build * (3 - 2 * build);
    }

    private void updateScenarioKinematics(float dtSec) {
        switch (scenario) {
            case FULL_ACCEL_486 -> {
                if (speedKmh < 486.1f) {
                    tractionMode = TractionMode.TRACTION;
                    // Deliberately time-compressed to exercise every modulation stage.
                    float accelKmhPerSec = speedKmh < 120 ? 18.0f : (speedKmh < 300 ? 14.0f : 10.0f);
                    speedKmh = Math.min(486.1f, speedKmh + accelKmhPerSec * dtSec);
                    torqueNormalized = speedKmh < 240 ? 0.90f : 0.72f;
                } else {
                    torqueNormalized = 0.65f;
                }
            }
            case STATION_DEPART, PLATFORM_SERVICE_DEPART, PLATFORM_DEPART -> {
                boolean preview = scenario == Scenario.PLATFORM_DEPART;
                float release = preview ? 1.5f : StationRun.RELEASE_END;
                float limit = preview ? 160 : 180;
                if (scenarioTimeSec < release) {
                    prepareDeparture(release);
                } else if (speedKmh < limit) {
                    double elapsed = (scenarioTimeSec - release - .5 * dtSec) * (preview ? 3 : 1);
                    station.depart(speedKmh, StationRun.RELEASE_END + elapsed);
                    float increase = preview ? 5.8f : 3.6f * station.acceleration;
                    speedKmh = Math.min(limit, speedKmh + increase * dtSec);
                    torqueNormalized = station.torque;
                    tractionMode = torqueNormalized > 0 ? TractionMode.TRACTION : TractionMode.OFF;
                } else {
                    tractionMode = TractionMode.COASTING;
                    torqueNormalized = 0.0f;
                }
            }
            case REGEN_BRAKE -> {
                if (speedKmh > 0.5f) {
                    tractionMode = TractionMode.REGEN_BRAKING;
                    speedKmh = Math.max(0.0f, speedKmh - 2.16f * dtSec);
                    torqueNormalized = -0.78f * Math.min(1, speedKmh / 15);
                } else {
                    speedKmh = 0.0f;
                    tractionMode = TractionMode.OFF;
                    torqueNormalized = 0.0f;
                }
            }
            case FRICTION_BRAKE, MIXED_BRAKE -> {
                speedKmh = Math.max(0, speedKmh - 2.95f * dtSec);
                boolean electric = scenario == Scenario.MIXED_BRAKE && electricShare() > 0;
                tractionMode = electric ? TractionMode.REGEN_BRAKING : TractionMode.OFF;
                torqueNormalized = electric ? -.65f * electricShare() : 0;
            }
            case WSP_BRAKE -> speedKmh = Math.max(0, speedKmh - 2.0f * dtSec);
            case PLATFORM_SERVICE_ARRIVAL, PLATFORM_SLOW_ARRIVAL, PLATFORM_BRAKE_PREVIEW, PLATFORM_ARRIVE -> updateServiceBrake();
            case MANUAL -> {
                float a = manualAccelMps2;
                if (Math.abs(a) > 0.005f) {
                    float nextKmh = speedKmh + (a * 3.6f) * dtSec;
                    float cap = Math.max(10.0f, Math.min(500.0f, manualSpeedLimitKmh));
                    if (a > 0.0f && nextKmh >= cap) {
                        speedKmh = cap;
                        manualAccelMps2 = 0.0f;
                        if (autoCoupleTraction) {
                            tractionMode = TractionMode.TRACTION;
                            torqueNormalized = 0.45f;
                        }
                    } else if (a < 0.0f && nextKmh <= 0.0f) {
                        speedKmh = 0.0f;
                        manualAccelMps2 = 0.0f;
                        if (autoCoupleTraction) {
                            tractionMode = TractionMode.OFF;
                            torqueNormalized = 0.0f;
                        }
                    } else {
                        speedKmh = Math.max(0.0f, Math.min(500.0f, nextKmh));
                        if (autoCoupleTraction) {
                            if (a > 0.02f) {
                                tractionMode = TractionMode.TRACTION;
                                torqueNormalized = Math.min(1.0f, Math.max(0.25f, a / 1.0f));
                            } else if (a < -0.02f && speedKmh > 0.2f) {
                                tractionMode = TractionMode.REGEN_BRAKING;
                                torqueNormalized = -Math.min(1.0f, Math.max(0.25f, -a / 1.2f));
                            }
                        }
                    }
                }
            }
            default -> {}
        }
    }
}
