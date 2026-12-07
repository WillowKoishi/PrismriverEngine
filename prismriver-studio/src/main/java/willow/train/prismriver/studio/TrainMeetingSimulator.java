package willow.train.prismriver.studio;

import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.api.TractionMode;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.BogieRuntimeState;
import willow.train.prismriver.physics.CarriageRuntimeState;
import willow.train.prismriver.profile.BogieAcousticProfile;
import willow.train.prismriver.profile.GearboxAcousticProfile;
import willow.train.prismriver.profile.MotorAcousticProfile;
import willow.train.prismriver.profile.VehiclePreset;
import willow.train.prismriver.profile.WheelRailAcousticProfile;
import willow.train.prismriver.runtime.PrismriverEngine;
import willow.train.prismriver.runtime.TrainMeetingCoupler;

/**
 * Kinematics & snapshot simulator for the oncoming train in the dedicated
 * "两车交会专场 (车内听音)" test mode.
 *
 * Publishes lock-free snapshots to {@code oncomingEngine} (EXTERIOR mode, moving -X on adjacent track)
 * anchored seamlessly to the host train listener's exact world position & velocity so relative Doppler
 * and head/tail passing pressure waves remain continuous even across long runs.
 */
public final class TrainMeetingSimulator {

    public enum MeetingPreset {
        STANDARD_300("标准300+300", 300.0f, 300.0f, 16, 5.0f, EnvironmentType.VIADUCT, ListenerType.PASSENGER_CABIN),
        HIGH_350("高速350+350", 350.0f, 350.0f, 16, 5.0f, EnvironmentType.VIADUCT, ListenerType.PASSENGER_CABIN),
        TUNNEL_350("隧道350+350", 350.0f, 350.0f, 16, 5.0f, EnvironmentType.TUNNEL, ListenerType.PASSENGER_CABIN),
        RECORD_486("极速486+350", 486.1f, 350.0f, 16, 5.0f, EnvironmentType.VIADUCT, ListenerType.PASSENGER_CABIN),
        CAB_350("驾驶室350+350", 350.0f, 350.0f, 16, 5.0f, EnvironmentType.VIADUCT, ListenerType.DRIVER_CAB),
        STATION_PASS("待避0+350", 0.0f, 350.0f, 8, 5.2f, EnvironmentType.STATION_PLATFORM, ListenerType.PASSENGER_CABIN);

        public final String label;
        public final float hostSpeedKmh;
        public final float oncomingSpeedKmh;
        public final int oncomingCars;
        public final float trackSpacingMeters;
        public final EnvironmentType env;
        public final ListenerType listenerType;

        MeetingPreset(String label, float hostSpeedKmh, float oncomingSpeedKmh, int oncomingCars,
                      float trackSpacingMeters, EnvironmentType env, ListenerType listenerType) {
            this.label = label;
            this.hostSpeedKmh = hostSpeedKmh;
            this.oncomingSpeedKmh = oncomingSpeedKmh;
            this.oncomingCars = oncomingCars;
            this.trackSpacingMeters = trackSpacingMeters;
            this.env = env;
            this.listenerType = listenerType;
        }
    }

    private final StudioSimulator hostSim;
    private final PrismriverEngine oncomingEngine;
    private final TrainMeetingCoupler coupler;
    private VehicleAcousticGraph oncomingGraph;

    // Interactive oncoming train state
    public volatile float oncomingSpeedKmh = 300.0f;
    public volatile int oncomingCarCount = 16;
    public volatile float trackSpacingMeters = 5.0f;
    public volatile float passingSideSign = -1.0f; // -1 = left window (-Z), +1 = right window (+Z)
    public volatile boolean autoLoop = true;
    public volatile float oncomingHeadRelX = 340.0f; // oncoming nose X relative to host listener X (+ ahead, - behind)
    private float waitTimerSec = 0.0f;

    public TrainMeetingSimulator(StudioSimulator hostSim, PrismriverEngine oncomingEngine,
                                 VehicleAcousticGraph initialOncomingGraph, TrainMeetingCoupler coupler) {
        this.hostSim = hostSim;
        this.oncomingEngine = oncomingEngine;
        this.oncomingGraph = initialOncomingGraph;
        this.coupler = coupler;
    }

    public boolean isActive() {
        return coupler.enabled;
    }

    public void setActive(boolean active) {
        if (coupler.enabled != active) {
            coupler.enabled = active;
            if (active) {
                if (hostSim.listenerType == ListenerType.EXTERIOR) {
                    hostSim.listenerType = ListenerType.PASSENGER_CABIN;
                }
                hostSim.scenario = StudioSimulator.Scenario.MANUAL;
                hostSim.manualAccelMps2 = 0.0f;
                triggerPassSoon(1.5f);
            }
        }
    }

    public void applyPreset(MeetingPreset preset) {
        hostSim.scenario = StudioSimulator.Scenario.MANUAL;
        hostSim.manualAccelMps2 = 0.0f;
        hostSim.listenerType = preset.listenerType;
        hostSim.environmentType = preset.env;
        hostSim.speedKmh = preset.hostSpeedKmh;
        if (preset.hostSpeedKmh > 1.0f) {
            hostSim.tractionMode = TractionMode.TRACTION;
            hostSim.torqueNormalized = preset.hostSpeedKmh > 380.0f ? 0.88f : 0.56f;
        } else {
            hostSim.tractionMode = TractionMode.OFF;
            hostSim.torqueNormalized = 0.0f;
        }

        this.oncomingSpeedKmh = preset.oncomingSpeedKmh;
        this.trackSpacingMeters = preset.trackSpacingMeters;
        setOncomingCarCount(preset.oncomingCars);
        coupler.enabled = true;
        triggerPassSoon(1.4f);
    }

    public void setOncomingCarCount(int cars) {
        int clamped = (cars <= 8) ? 8 : 16;
        if (this.oncomingCarCount != clamped || oncomingGraph == null) {
            this.oncomingCarCount = clamped;
            rebuildOncomingFormation();
        }
    }

    public void rebuildOncomingFormation() {
        VehiclePreset preset = oncomingEngine.getPreset();
        if (preset == null) preset = coupler.getHostEngine().getPreset();
        if (preset == null) return;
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
                oncomingCarCount, bodyId, 25.0f, powId, trlId, true);
        this.oncomingGraph = g;
        oncomingEngine.updateTopology(g);
    }

    /** Places the oncoming train nose ~{@code leadSeconds} ahead of the host listener for immediate testing. */
    public void triggerPassSoon(float leadSeconds) {
        float vRel = Math.max(25.0f, (hostSim.speedKmh + oncomingSpeedKmh) / 3.6f);
        oncomingHeadRelX = FastMath.clamp(vRel * leadSeconds, 110.0f, 520.0f);
        waitTimerSec = 0.0f;
        coupler.requestReset();
    }

    public float getRelativeSpeedKmh() {
        return Math.max(0.0f, hostSim.speedKmh) + Math.max(0.0f, oncomingSpeedKmh);
    }

    public float getOncomingLengthMeters() {
        return oncomingCarCount * 25.0f;
    }

    /**
     * Advances oncoming train kinematics and publishes a zero-allocation snapshot to {@code oncomingEngine}.
     * Should be called immediately after {@code hostSim.stepAndPublish(dtSec)} at 60 Hz.
     */
    public void stepAndPublish(float dtSec) {
        if (!coupler.enabled) return;

        VehiclePreset preset = coupler.getHostEngine().getPreset();
        if (preset == null) return;
        if (oncomingEngine.getPreset() != preset) {
            oncomingEngine.setPreset(preset);
        }
        if (oncomingGraph == null) {
            rebuildOncomingFormation();
            if (oncomingGraph == null) return;
        }

        // Keep listener inside train during in-cabin passing test
        if (hostSim.listenerType == ListenerType.EXTERIOR) {
            hostSim.listenerType = ListenerType.PASSENGER_CABIN;
        }

        float hostSpeedMps = Math.max(0.0f, hostSim.speedKmh / 3.6f);
        float oncSpeedMps = Math.max(0.0f, oncomingSpeedKmh / 3.6f);
        float vRelMps = hostSpeedMps + oncSpeedMps;
        float carLen = 25.0f;
        int carCount = oncomingGraph.getCarriages().size();
        float oncLen = carCount * carLen;

        // Integrate relative longitudinal position (oncoming nose approaching from +X toward 0, then receding to -X)
        if (waitTimerSec > 0.0f) {
            waitTimerSec -= dtSec;
            if (waitTimerSec <= 0.0f) {
                triggerPassSoon(1.7f);
            }
        } else {
            oncomingHeadRelX -= vRelMps * dtSec;
            float tailRelX = oncomingHeadRelX + oncLen;
            if (tailRelX < -240.0f) {
                if (autoLoop && vRelMps > 1.0f) {
                    waitTimerSec = 1.6f; // brief realistic breather before next oncoming train appears
                } else {
                    oncomingHeadRelX = -240.0f - oncLen;
                }
            }
        }

        // Anchor oncomingEngine in listener-centered coordinates (listener at x=0, vx=+hostSpeedMps)
        // so hostSim.trainHeadX wrap-arounds (10000 -> 0) can NEVER cause coordinate jumps or clicks!
        float oncHeadX = oncomingHeadRelX;
        float oncZ = (passingSideSign < 0.0f ? -1.0f : 1.0f) * trackSpacingMeters;

        // Publish single atomic relative nose position to TrainMeetingCoupler (zero torn reads!)
        coupler.hostSpeedMps = hostSpeedMps;
        coupler.oncomingSpeedMps = oncSpeedMps;
        coupler.oncomingHeadRelX = oncomingHeadRelX;
        coupler.oncomingLengthMeters = oncLen;
        coupler.trackSpacingMeters = trackSpacingMeters;
        coupler.passingSideSign = passingSideSign;
        coupler.oncomingCarLengthMeters = carLen;
        coupler.environmentType = hostSim.environmentType;

        // Populate zero-allocation snapshot for oncomingEngine (EXTERIOR mode)
        AudioSnapshot snap = oncomingEngine.beginSnapshotWrite();
        snap.carriageCount = carCount;
        snap.bogieCount = oncomingGraph.getBogies().size();
        snap.topologyVersion = oncomingGraph.getVersion();
        snap.timestampNanos = System.nanoTime();
        snap.trainSpeedMps = oncSpeedMps;

        for (int c = 0; c < carCount; c++) {
            VehicleAcousticGraph.CarriageNode cn = oncomingGraph.getCarriages().get(c);
            CarriageRuntimeState cs = snap.carriages[c];
            cs.carriageIndex = c;
            cs.carriageId = cn.carriageId;
            cs.carbodyProfileId = cn.carbodyProfileId;
            cs.lengthMeters = cn.lengthMeters;
            cs.roofEquipmentActive = cn.hasRoofEquipment;
            // Oncoming train faces -X, so car 0 (nose) is at oncHeadX + 0.5*L, trailing cars extend +X
            cs.x = oncHeadX + (c + 0.5f) * cn.lengthMeters;
            cs.y = 1.5f;
            cs.z = oncZ;
            cs.vx = -oncSpeedMps;
            cs.vy = 0.0f;
            cs.vz = 0.0f;
            cs.forwardX = -1.0f;
            cs.forwardY = 0.0f;
            cs.forwardZ = 0.0f;
        }

        TractionMode oncMode = oncSpeedMps > 1.0f ? TractionMode.TRACTION : TractionMode.OFF;
        float oncTorque = oncSpeedMps > 1.0f ? 0.58f : 0.0f;
        for (int b = 0; b < snap.bogieCount; b++) {
            VehicleAcousticGraph.BogieNode bn = oncomingGraph.getBogies().get(b);
            BogieRuntimeState bs = snap.bogies[b];
            CarriageRuntimeState parent = snap.carriages[bn.carriageIndex];
            bs.bogieIndex = b;
            bs.carriageIndex = bn.carriageIndex;
            bs.bogieProfileId = bn.bogieProfileId;
            bs.driveGroupId = bn.driveGroupId;
            bs.powered = bn.powered;
            bs.active = true;
            bs.x = parent.x - bn.localOffsetMeters;
            bs.y = 0.5f;
            bs.z = oncZ;
            bs.vx = -oncSpeedMps;
            bs.vy = 0.0f;
            bs.vz = 0.0f;

            BogieAcousticProfile bp = preset.getBogie(bn.bogieProfileId);
            MotorAcousticProfile mp = bp != null ? preset.getMotor(bp.motorProfileRef) : null;
            GearboxAcousticProfile gp = bp != null ? preset.getGearbox(bp.gearboxProfileRef) : null;
            WheelRailAcousticProfile wp = bp != null ? preset.getWheelRail(bp.wheelRailProfileRef) : null;

            float wheelD = wp != null ? wp.wheelDiameterMeters : 0.86f;
            float gearRatio = gp != null ? gp.gearRatio : 3.0345f;
            int polePairs = mp != null ? mp.polePairs : 2;
            float nomSlip = mp != null ? mp.nominalSlipHz : 1.6f;

            bs.motor.deriveFromKinematics(oncSpeedMps, wheelD, gearRatio, polePairs, nomSlip,
                    oncTorque, 0.86f, bn.powered ? oncMode : TractionMode.OFF);
        }

        // Listener inside host train (anchored at x=0, moving +X at hostSpeedMps, facing +X, right = +Z)
        snap.listener.type = ListenerType.EXTERIOR;
        snap.listener.environmentType = hostSim.environmentType;
        snap.listener.setAmbientWind(-hostSim.ambientWindMps * 0.7f, 0.0f, hostSim.ambientWindMps * 0.7f);
        snap.listener.setPosition(0.0f, 2.3f, 0.0f);
        snap.listener.setVelocity(hostSpeedMps, 0.0f, 0.0f);
        snap.listener.setOrientation(1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);

        oncomingEngine.commitSnapshotWrite();
    }
}
