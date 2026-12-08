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
 * Interactive 16-car CRH train kinematics & scenario simulator feeding {@link PrismriverEngine}
 * at 60 Hz via the lock-free triple-buffer snapshot API.
 */
public final class StudioSimulator {

    public enum Scenario {
        MANUAL("手动控制"),
        FULL_ACCEL_486("自动：0 → 486.1 km/h 极速冲刺"),
        STATION_DEPART("自动：车站发车 (0 → 180 km/h)"),
        FLYBY_350("自动：350 km/h 车外通过"),
        FLYBY_486("自动：486.1 km/h 极速车外通过"),
        REGEN_BRAKE("自动：再生制动 (350 → 0 km/h)"),
        FRICTION_BRAKE("制动实验：纯摩擦 (80 → 0 km/h)"),
        MIXED_BRAKE("制动实验：混合制动 (80 → 0 km/h，估算曲线)"),
        WSP_BRAKE("制动实验：低速防滑排气脉冲"),
        STATIC_BRAKE_RELEASE("制动实验：静止缓解排气"),
        ZERO_SPEED_HOLD("测试：零速励磁转矩保持"),
        MIXED_WHEEL_SLIP("测试：混装转向架 + 1单元空转打滑"),
        PLATFORM_DEPART("站台：出站起步加速 (0 → 160 km/h)"),
        PLATFORM_ARRIVE("站台：进站再生制动停靠 (160 → 0 km/h)"),
        PLATFORM_LOW_PASS("站台：低速 45 km/h 缓慢通过"),
        PLATFORM_MID_PASS("站台：中速 180 km/h 过渡通过"),
        PLATFORM_HIGH_FLYBY("站台：350 km/h 正线高速飞站"),
        PLATFORM_RECORD_FLYBY("站台：486.1 km/h 极速飞站");

        public final String label;
        Scenario(String label) { this.label = label; }
        @Override public String toString() { return label; }
    }

    private final PrismriverEngine engine;
    private VehicleAcousticGraph graph;

    // Interactive state
    public volatile Scenario scenario = Scenario.MANUAL;
    public volatile ListenerType listenerType = ListenerType.PASSENGER_CABIN;
    public volatile willow.train.prismriver.api.EnvironmentType environmentType = willow.train.prismriver.api.EnvironmentType.VIADUCT;
    public volatile float ambientWindMps = 4.5f;
    public volatile int listenerCarriageIndex = 4;
    public volatile float listenerExtX = 0.0f;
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
    private final TrackCrossingCollector crossingCollector = new TrackCrossingCollector(1024);
    private final TrackCrossingCollector.AxleSweep axleSweep = new TrackCrossingCollector.AxleSweep();
    private double previousHeadX = Double.NaN;
    private long previousTimeNanos, previousTopology = Long.MIN_VALUE, studioEpoch, nextImpactId = 1;

    public StudioSimulator(PrismriverEngine engine, VehicleAcousticGraph graph) {
        this.engine = engine;
        this.graph = graph;
    }

    public VehicleAcousticGraph getGraph() {
        return graph;
    }

    public void setScenario(Scenario next) {
        this.scenario = next;
        this.scenarioTimeSec = 0.0;
        if (next != Scenario.MANUAL) {
            this.manualAccelMps2 = 0.0f;
        }
        switch (next) {
            case FULL_ACCEL_486 -> {
                speedKmh = 0.0f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.90f;
                fluxNormalized = 0.92f;
            }
            case STATION_DEPART -> {
                speedKmh = 0.0f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.78f;
                fluxNormalized = 0.88f;
            }
            case FLYBY_350 -> {
                listenerType = ListenerType.EXTERIOR;
                speedKmh = 350.0f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.55f;
                listenerExtX = 0.0f;
                listenerExtZ = 12.0f;
                trainHeadX = -320.0f;
            }
            case FLYBY_486 -> {
                listenerType = ListenerType.EXTERIOR;
                speedKmh = 486.1f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.95f;
                listenerExtX = 0.0f;
                listenerExtZ = 14.0f;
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
            case PLATFORM_DEPART -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                speedKmh = 0.0f;
                tractionMode = TractionMode.HOLD_EXCITED;
                torqueNormalized = 0.72f;
                fluxNormalized = 0.92f;
                listenerExtX = 0.0f;
                listenerExtZ = 4.5f;
                trainHeadX = 165.0f; // train stopped right alongside the platform
            }
            case PLATFORM_ARRIVE -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                speedKmh = 160.0f;
                tractionMode = TractionMode.REGEN_BRAKING;
                torqueNormalized = -0.78f;
                fluxNormalized = 0.88f;
                listenerExtX = 0.0f;
                listenerExtZ = 4.5f;
                trainHeadX = -260.0f;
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
            case PLATFORM_HIGH_FLYBY -> {
                listenerType = ListenerType.EXTERIOR;
                environmentType = willow.train.prismriver.api.EnvironmentType.STATION_PLATFORM;
                speedKmh = 350.0f;
                tractionMode = TractionMode.TRACTION;
                torqueNormalized = 0.62f;
                fluxNormalized = 0.85f;
                listenerExtX = 0.0f;
                listenerExtZ = 6.5f;
                trainHeadX = -340.0f;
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
        int cars = Math.max(2, preset.defaultCars);
        String bodyId = preset.defaultCarbodyProfileRef != null
                ? preset.defaultCarbodyProfileRef
                : preset.carbodies.keySet().iterator().next();
        String powId = preset.defaultPoweredBogieProfileRef != null
                ? preset.defaultPoweredBogieProfileRef
                : preset.bogies.keySet().iterator().next();
        String trlId = preset.defaultTrailerBogieProfileRef != null
                ? preset.defaultTrailerBogieProfileRef
                : powId;

        VehicleAcousticGraph g = VehicleAcousticGraph.buildLinearFormation(
                cars, bodyId, 25.0f, powId, trlId, true);

        if (mixedBogiesEnabled && preset.bogies.containsKey("mixed_alt_powered_bogie")) {
            // Replace bogies on cars 3, 4, 5 (6 out of 28 powered bogies ~21%) with alternative profile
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
        engine.updateTopology(g);
    }

    /**
     * Advances simulation by {@code dtSec} and publishes a zero-allocation snapshot to the audio engine.
     */
    public void stepAndPublish(float dtSec) {
        scenarioTimeSec += dtSec;
        updateScenarioKinematics(dtSec);

        VehiclePreset preset = engine.getPreset();
        if (preset == null || graph == null) return;

        float speedMps = Math.max(0.0f, speedKmh / 3.6f);
        float carLen = 25.0f;
        int carCount = graph.getCarriages().size();
        float totalLen = carCount * carLen;

        // Advance train position along +X track; wrap cleanly for continuous flyby testing
        trainHeadX += speedMps * dtSec;
        if (listenerType == ListenerType.EXTERIOR) {
            if (trainHeadX - totalLen > listenerExtX + 360.0f) {
                trainHeadX = listenerExtX - 360.0f;
            }
        } else {
            if (trainHeadX > 10000.0f) trainHeadX -= 10000.0f;
        }

        AudioSnapshot snap = engine.beginSnapshotWrite();
        snap.carriageCount = carCount;
        snap.bogieCount = graph.getBogies().size();
        snap.topologyVersion = graph.getVersion();
        snap.timestampNanos = System.nanoTime();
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
            cs.roofEquipmentActive = roofPantographsEnabled && cn.hasRoofEquipment;
            cs.x = trainHeadX - (c + 0.5f) * cn.lengthMeters;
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
                    float exhaust = scenario == Scenario.STATIC_BRAKE_RELEASE && scenarioTimeSec < .7 ? 1.0f
                            : scenario == Scenario.WSP_BRAKE && ((int) (scenarioTimeSec * 4) % 2 == 0) ? .7f
                            : scenario == Scenario.MANUAL ? manualValveExhaust : 0;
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
            boolean demoFriction = scenario == Scenario.FRICTION_BRAKE || scenario == Scenario.MIXED_BRAKE || scenario == Scenario.WSP_BRAKE;
            if (demoFriction || (scenario == Scenario.MANUAL && manualFrictionEnabled)) {
                float force = scenario == Scenario.MANUAL ? manualFrictionForceN
                        : scenario == Scenario.MIXED_BRAKE ? 12000.0f + 28000.0f * Math.max(0, 1 - speedKmh / 35.0f) : 40000.0f;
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
            float gearRatio = gp != null ? gp.gearRatio : 3.0345f;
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
        snap.listener.setAmbientWind(-ambientWindMps * 0.7f, 0.0f, ambientWindMps * 0.7f);
        int clampedCar = Math.max(0, Math.min(carCount - 1, listenerCarriageIndex));
        snap.listener.carriageIndex = clampedCar;
        snap.listener.carriageId = snap.carriages[clampedCar].carriageId;
        if (listenerType == ListenerType.EXTERIOR) {
            snap.listener.setPosition(listenerExtX, 1.7f, listenerExtZ);
            snap.listener.setVelocity(0.0f, 0.0f, 0.0f);
            float lookZ = listenerExtZ >= 0.0f ? -1.0f : 1.0f;
            snap.listener.setOrientation(0.0f, 0.0f, lookZ, 0.0f, 1.0f, 0.0f);
        } else {
            int carIdx = (listenerType == ListenerType.DRIVER_CAB) ? 0 : clampedCar;
            snap.listener.carriageIndex = carIdx;
            CarriageRuntimeState host = snap.carriages[carIdx];
            snap.listener.setPosition(host.x, host.y + 0.8f, host.z);
            snap.listener.setVelocity(host.vx, host.vy, host.vz);
            snap.listener.setOrientation(1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
        }

        engine.commitSnapshotWrite();
    }

    private void updateScenarioKinematics(float dtSec) {
        switch (scenario) {
            case FULL_ACCEL_486 -> {
                if (speedKmh < 486.1f) {
                    tractionMode = TractionMode.TRACTION;
                    // Realistic tapering acceleration curve (faster at low speed, gradual near 486.1)
                    float accelKmhPerSec = speedKmh < 120 ? 18.0f : (speedKmh < 300 ? 14.0f : 10.0f);
                    speedKmh = Math.min(486.1f, speedKmh + accelKmhPerSec * dtSec);
                    torqueNormalized = speedKmh < 240 ? 0.90f : 0.72f;
                } else {
                    torqueNormalized = 0.65f;
                }
            }
            case STATION_DEPART -> {
                if (scenarioTimeSec < 1.2) {
                    speedKmh = 0.0f;
                    tractionMode = TractionMode.HOLD_EXCITED;
                    torqueNormalized = 0.65f;
                } else if (speedKmh < 180.0f) {
                    tractionMode = TractionMode.TRACTION;
                    speedKmh = Math.min(180.0f, speedKmh + 10.5f * dtSec);
                    torqueNormalized = 0.82f;
                } else {
                    tractionMode = TractionMode.COASTING;
                    torqueNormalized = 0.0f;
                }
            }
            case REGEN_BRAKE -> {
                if (speedKmh > 0.5f) {
                    tractionMode = TractionMode.REGEN_BRAKING;
                    speedKmh = Math.max(0.0f, speedKmh - 14.0f * dtSec);
                    torqueNormalized = -0.78f;
                } else {
                    speedKmh = 0.0f;
                    tractionMode = TractionMode.OFF;
                    torqueNormalized = 0.0f;
                }
            }
            case FRICTION_BRAKE, MIXED_BRAKE -> {
                speedKmh = Math.max(0, speedKmh - 9.0f * dtSec);
                boolean electric = scenario == Scenario.MIXED_BRAKE && speedKmh > 8;
                tractionMode = electric ? TractionMode.REGEN_BRAKING : TractionMode.OFF;
                torqueNormalized = electric ? -.65f : 0;
            }
            case WSP_BRAKE -> speedKmh = Math.max(0, speedKmh - 2.0f * dtSec);
            case PLATFORM_DEPART -> {
                if (scenarioTimeSec < 1.5) {
                    speedKmh = 0.0f;
                    tractionMode = TractionMode.HOLD_EXCITED;
                    torqueNormalized = 0.70f;
                } else if (speedKmh < 160.0f) {
                    tractionMode = TractionMode.TRACTION;
                    // Realistic EMU station departure acceleration (~0.55 m/s^2 = ~2.0 km/h/s)
                    speedKmh = Math.min(160.0f, speedKmh + 5.8f * dtSec);
                    torqueNormalized = 0.84f;
                } else {
                    tractionMode = TractionMode.TRACTION;
                    torqueNormalized = 0.45f;
                }
            }
            case PLATFORM_ARRIVE -> {
                if (speedKmh > 0.4f) {
                    tractionMode = TractionMode.REGEN_BRAKING;
                    float decelKmhPerSec = speedKmh > 40.0f ? 6.8f : 4.2f;
                    speedKmh = Math.max(0.0f, speedKmh - decelKmhPerSec * dtSec);
                    torqueNormalized = speedKmh > 8.0f ? -0.76f : -0.45f;
                } else {
                    speedKmh = 0.0f;
                    tractionMode = TractionMode.OFF;
                    torqueNormalized = 0.0f;
                }
            }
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
