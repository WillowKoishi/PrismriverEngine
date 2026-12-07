package willow.train.prismriver.propagation;

import willow.train.prismriver.aggregation.TractionClusterAggregator;
import willow.train.prismriver.api.DopplerMode;
import willow.train.prismriver.api.ListenerContext;
import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.OscillatorBank;
import willow.train.prismriver.dsp.VariableDelayLine;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.CarriageRuntimeState;
import willow.train.prismriver.profile.AerodynamicAcousticProfile;
import willow.train.prismriver.profile.BogieAcousticProfile;
import willow.train.prismriver.profile.CarbodyAcousticProfile;
import willow.train.prismriver.profile.ExteriorLineSourceConfig;
import willow.train.prismriver.profile.GearboxAcousticProfile;
import willow.train.prismriver.profile.MechanicalAcousticProfile;
import willow.train.prismriver.profile.MotorAcousticProfile;
import willow.train.prismriver.profile.ResonancePeakProfile;
import willow.train.prismriver.profile.VehiclePreset;
import willow.train.prismriver.profile.WheelRailAcousticProfile;
import willow.train.prismriver.source.AerodynamicSource;
import willow.train.prismriver.source.ElectromagneticSource;
import willow.train.prismriver.source.GearboxSource;
import willow.train.prismriver.source.MotorMechanicalSource;
import willow.train.prismriver.source.SpectralFrame;
import willow.train.prismriver.source.WheelRailSource;

import java.util.List;

/**
 * Exterior finite moving line source router (Sections 7 & 8).
 * Features:
 * - Dominant bogie profile + (profile, mode, freq) traction cluster aggregation
 * - Smooth LOD 8 / 4 / 1 / 0 segment discretization with hysteresis & 1/sqrt(N) energy conservation
 * - Switchable Doppler strategies: OSCILLATOR_DOPPLER, DELAY_LINE_DOPPLER, and HYBRID
 * - Exact retarded emission time, radial velocity Doppler, distance attenuation, air absorption,
 *   basic carbody occlusion, and stereo panning per segment.
 * Zero heap allocation on the render path.
 */
public final class FiniteLineSource {

    public static final int MAX_SEGMENTS = 8;
    // 4 independent tonal & broadband streams; segments 4..7 read with a 2833-sample (~59 ms) prime decorrelation
    // offset so broadband noise taps are 100% uncorrelated (zero comb stripes) at half the CPU cost!
    private static final int BROADBAND_STREAMS = 4;
    private static final int TONAL_STREAMS = 4;
    private static final float UPPER_SEGMENT_DECORR_SAMPLES = 2833.0f;

    private final TractionClusterAggregator clusterAggregator = new TractionClusterAggregator();

    // Per-cluster spectral evaluators (shared control layer across all 8 segments)
    private final ElectromagneticSource[] clusterEmEval = new ElectromagneticSource[TractionClusterAggregator.MAX_CLUSTERS];

    // OSCILLATOR_DOPPLER path: independent-phase oscillator banks per segment (zero comb filtering!)
    private final OscillatorBank[] segmentOscBanks = new OscillatorBank[MAX_SEGMENTS];
    private final GearboxSource[] segmentGearVoices = new GearboxSource[MAX_SEGMENTS];
    private final MotorMechanicalSource[] segmentMechVoices = new MotorMechanicalSource[MAX_SEGMENTS];
    private final BiquadFilter[] segmentAirLp = new BiquadFilter[MAX_SEGMENTS];
    private final BiquadFilter[][] segmentResonances = new BiquadFilter[MAX_SEGMENTS][3];

    // DELAY_LINE_DOPPLER / HYBRID paths: 4 tonal delay streams + 8 dedicated per-segment broadband streams
    private final ElectromagneticSource[][] dryEmStreams =
            new ElectromagneticSource[TONAL_STREAMS][TractionClusterAggregator.MAX_CLUSTERS];
    private final GearboxSource[] dryGearStreams = new GearboxSource[TONAL_STREAMS];
    private final MotorMechanicalSource[] dryMechStreams = new MotorMechanicalSource[TONAL_STREAMS];
    private final WheelRailSource[] dryWheelStreams = new WheelRailSource[BROADBAND_STREAMS];
    private final AerodynamicSource[] dryAeroStreams = new AerodynamicSource[BROADBAND_STREAMS];
    private final AerodynamicSource dryBogieAeroStream;
    private final AerodynamicSource dryRoofAeroStream;

    // Exterior nose/tail aerodynamic pressure wave ("WHOOSH") state with smooth attack/decay
    private final willow.train.prismriver.dsp.NoiseGenerator pressureNoise;
    private final BiquadFilter pressureWaveLp = new BiquadFilter();
    private float prevHeadRelAlong = 0.0f;
    private float prevTailRelAlong = 0.0f;
    private boolean hasPrevRelAlong = false;
    private float pressureWaveTarget = 0.0f;
    private float pressureWaveEnv = 0.0f;
    private float pressureWavePanL = 0.707f;
    private float pressureWavePanR = 0.707f;

    private final VariableDelayLine[] tonalDelayLines = new VariableDelayLine[TONAL_STREAMS];
    private final VariableDelayLine[] broadbandDelayLines = new VariableDelayLine[BROADBAND_STREAMS];

    // Smooth per-segment delay, Doppler & gain tracking (prevents pitch clicks, rollercoaster warble & LOD jumps)
    private final float[] prevDelaySamples = new float[MAX_SEGMENTS];
    private final float[] prevGainL = new float[MAX_SEGMENTS];
    private final float[] prevGainR = new float[MAX_SEGMENTS];
    private final float[] segWeightSmooth = new float[MAX_SEGMENTS];
    private final float[] smoothedDoppler = new float[MAX_SEGMENTS];
    private float lodMasterFade = 1.0f;
    private float carPassModSmooth = 1.0f;
    private boolean initializedDelays = false;
    private boolean wasCulled = false;

    // Telemetry exposed to Studio GUI visualizer (read-only snapshot arrays)
    public final float[] vizSegX = new float[MAX_SEGMENTS];
    public final float[] vizSegZ = new float[MAX_SEGMENTS];
    public final float[] vizSegDoppler = new float[MAX_SEGMENTS];
    public final float[] vizSegWeight = new float[MAX_SEGMENTS];
    public volatile float vizNearestDistanceMeters = 0.0f;
    public volatile float vizExteriorEmSpeedWeight = 1.0f;
    public volatile float vizExteriorEmPeak = 0.0f;
    public volatile float vizExteriorMechGearPeak = 0.0f;
    public volatile float vizExteriorWheelRailPeak = 0.0f;
    public volatile float vizExteriorAeroPeak = 0.0f;
    private int currentLodSegments = 8;
    private String lastActiveStageId = "OFF";

        // Pre-allocated scratch buffers
    private final float[] dryScratch;
    private final float[] segMonoScratch;
    private final float[] extraScratch;
    private final float[] bogieAeroScratch;
    private final float[][] oscBroadbandScratch = new float[BROADBAND_STREAMS][];
    private final RetardedTimeSolver.PropagationResult propResult = new RetardedTimeSolver.PropagationResult();
    private final ListenerContext extrapListener = new ListenerContext();

    public FiniteLineSource(int sampleRate, int maxBlockSamples, float maxDelayDistanceMeters, float speedOfSound) {
        this(sampleRate, maxBlockSamples, maxDelayDistanceMeters, speedOfSound, 0L);
    }

    public FiniteLineSource(int sampleRate, int maxBlockSamples, float maxDelayDistanceMeters,
                            float speedOfSound, long seedOffset) {
        long seedMix = seedOffset * 0x9E3779B97F4A7C15L;
        this.dryBogieAeroStream = new AerodynamicSource(9643L ^ seedMix);
        this.dryRoofAeroStream = new AerodynamicSource(9701L ^ seedMix);
        this.pressureNoise = new willow.train.prismriver.dsp.NoiseGenerator(9817L ^ seedMix);

        int delayCap = (int) Math.ceil((maxDelayDistanceMeters / Math.max(100.0f, speedOfSound)) * sampleRate) + maxBlockSamples * 4;
        for (int c = 0; c < TractionClusterAggregator.MAX_CLUSTERS; c++) {
            clusterEmEval[c] = new ElectromagneticSource((9001L + c * 131L) ^ seedMix);
        }
        for (int s = 0; s < MAX_SEGMENTS; s++) {
            segmentOscBanks[s] = new OscillatorBank(SpectralFrame.MAX_PARTIALS, (11003L + s * 257L) ^ seedMix);
            segmentGearVoices[s] = new GearboxSource((12007L + s * 193L) ^ seedMix);
            segmentMechVoices[s] = new MotorMechanicalSource((13009L + s * 179L) ^ seedMix);
            segmentAirLp[s] = new BiquadFilter();
            for (int r = 0; r < 3; r++) {
                segmentResonances[s][r] = new BiquadFilter();
            }
        }
        for (int d = 0; d < TONAL_STREAMS; d++) {
            for (int c = 0; c < TractionClusterAggregator.MAX_CLUSTERS; c++) {
                dryEmStreams[d][c] = new ElectromagneticSource((14011L + d * 313L + c * 73L) ^ seedMix);
            }
            dryGearStreams[d] = new GearboxSource((15017L + d * 277L) ^ seedMix);
            dryMechStreams[d] = new MotorMechanicalSource((16033L + d * 241L) ^ seedMix);
            tonalDelayLines[d] = new VariableDelayLine(delayCap);
        }
        for (int d = 0; d < BROADBAND_STREAMS; d++) {
            dryWheelStreams[d] = new WheelRailSource((17047L + d * 211L) ^ seedMix);
            dryAeroStreams[d] = new AerodynamicSource((18059L + d * 199L) ^ seedMix);
            broadbandDelayLines[d] = new VariableDelayLine(delayCap);
        }
        this.dryScratch = new float[maxBlockSamples];
        this.segMonoScratch = new float[maxBlockSamples];
        this.extraScratch = new float[maxBlockSamples];
        this.bogieAeroScratch = new float[maxBlockSamples];
        for (int d = 0; d < BROADBAND_STREAMS; d++) {
            this.oscBroadbandScratch[d] = new float[maxBlockSamples];
        }
    }

    public int getActiveLodSegments() { return currentLodSegments; }
    public int getActiveClusterCount() { return clusterAggregator.activeClusterCount; }
    public String getDominantProfileId() { return clusterAggregator.getDominantProfileId(); }
    public float getDominantShare() { return clusterAggregator.getDominantShare(); }
    public String getLastActiveStageId() { return lastActiveStageId; }

    /** Resets transient crossing & delay trackers cleanly without emitting stale ring-buffer bursts. */
    public void resetTransientState() {
        hasPrevRelAlong = false;
        pressureWaveTarget = 0.0f;
        pressureWaveEnv = 0.0f;
        lodMasterFade = 0.0f;
        carPassModSmooth = 1.0f;
        initializedDelays = false;
        wasCulled = false;
        for (int s = 0; s < MAX_SEGMENTS; s++) {
            smoothedDoppler[s] = 1.0f;
            prevGainL[s] = 0.0f;
            prevGainR[s] = 0.0f;
            segWeightSmooth[s] = 0.0f;
        }
        for (int d = 0; d < TONAL_STREAMS; d++) {
            tonalDelayLines[d].clear();
        }
        for (int d = 0; d < BROADBAND_STREAMS; d++) {
            broadbandDelayLines[d].clear();
        }
    }

    public void renderBlock(VehiclePreset preset, VehicleAcousticGraph.TopologySnapshot topo,
                            AudioSnapshot snap, DopplerMode dopplerMode, float speedOfSound,
                            float[] busGains, boolean[] busMuted,
                            float[] outL, float[] outR, float[] busPeaks,
                            int frames, float sampleRate) {
        renderBlock(preset, topo, snap, dopplerMode, speedOfSound, 0.0f,
                busGains, busMuted, outL, outR, busPeaks, frames, sampleRate);
    }

    public void renderBlock(VehiclePreset preset, VehicleAcousticGraph.TopologySnapshot topo,
                            AudioSnapshot snap, DopplerMode dopplerMode, float speedOfSound,
                            float snapshotAgeSec,
                            float[] busGains, boolean[] busMuted,
                            float[] outL, float[] outR, float[] busPeaks,
                            int frames, float sampleRate) {
        if (preset == null || topo == null || snap == null || snap.carriageCount == 0) {
            currentLodSegments = 0;
            return;
        }
        ExteriorLineSourceConfig cfg = preset.exterior;

        // Dead-reckoning extrapolated listener position (smooths 20 TPS Minecraft snapshots)
        extrapListener.copyFrom(snap.listener);
        if (snapshotAgeSec > 0.0f) {
            extrapListener.x += extrapListener.vx * snapshotAgeSec;
            extrapListener.y += extrapListener.vy * snapshotAgeSec;
            extrapListener.z += extrapListener.vz * snapshotAgeSec;
        }

        // 1. Compute train longitudinal endpoints, true cumulative arc length, and curved-track nearest distance
        //    across every carriage segment (fixes 90-degree curve / U-turn chord distance misjudgment!)
        CarriageRuntimeState firstCar = snap.carriages[0];
        CarriageRuntimeState lastCar = snap.carriages[snap.carriageCount - 1];
        float headX = firstCar.x + firstCar.vx * snapshotAgeSec + firstCar.forwardX * (firstCar.lengthMeters * 0.5f);
        float headY = firstCar.y + firstCar.vy * snapshotAgeSec + firstCar.forwardY * (firstCar.lengthMeters * 0.5f);
        float headZ = firstCar.z + firstCar.vz * snapshotAgeSec + firstCar.forwardZ * (firstCar.lengthMeters * 0.5f);
        float tailX = lastCar.x + lastCar.vx * snapshotAgeSec - lastCar.forwardX * (lastCar.lengthMeters * 0.5f);
        float tailY = lastCar.y + lastCar.vy * snapshotAgeSec - lastCar.forwardY * (lastCar.lengthMeters * 0.5f);
        float tailZ = lastCar.z + lastCar.vz * snapshotAgeSec - lastCar.forwardZ * (lastCar.lengthMeters * 0.5f);

        float totalTrainLen = 0.0f;
        float minDist = Float.POSITIVE_INFINITY;
        for (int c = 0; c < snap.carriageCount; c++) {
            CarriageRuntimeState car = snap.carriages[c];
            float cLen = Math.max(1.0f, car.lengthMeters);
            totalTrainLen += cLen;
            float cx = car.x + car.vx * snapshotAgeSec;
            float cy = car.y + car.vy * snapshotAgeSec;
            float cz = car.z + car.vz * snapshotAgeSec;
            float halfL = cLen * 0.5f;
            float dCar = distancePointToSegment(
                    extrapListener.x, extrapListener.y, extrapListener.z,
                    cx + car.forwardX * halfL, cy + car.forwardY * halfL, cz + car.forwardZ * halfL,
                    cx - car.forwardX * halfL, cy - car.forwardY * halfL, cz - car.forwardZ * halfL);
            if (dCar < minDist) {
                minDist = dCar;
            }
        }
        if (!Float.isFinite(minDist)) {
            minDist = distancePointToSegment(extrapListener.x, extrapListener.y, extrapListener.z,
                    headX, headY, headZ, tailX, tailY, tailZ);
        }
        totalTrainLen = Math.max(1.0f, totalTrainLen);
        vizNearestDistanceMeters = minDist;

        // 2. Update LOD 8/4/1/0 with hysteresis (smooth master fade-out on cull to avoid 1->0 hard cut click)
        currentLodSegments = selectLodWithHysteresis(currentLodSegments, minDist, cfg);
        float blockDur = frames / sampleRate;
        float cullFadeAlpha = 1.0f - (float) Math.exp(-blockDur / 0.065f);
        float targetMasterFade = (currentLodSegments > 0) ? 1.0f : 0.0f;
        lodMasterFade += (targetMasterFade - lodMasterFade) * cullFadeAlpha;
        if (currentLodSegments <= 0 && lodMasterFade < 1.0e-4f) {
            lodMasterFade = 0.0f;
            if (!wasCulled) {
                wasCulled = true;
                initializedDelays = false;
                for (int d = 0; d < TONAL_STREAMS; d++) {
                    tonalDelayLines[d].clear();
                }
                for (int d = 0; d < BROADBAND_STREAMS; d++) {
                    broadbandDelayLines[d].clear();
                }
            }
            for (int s = 0; s < MAX_SEGMENTS; s++) {
                segWeightSmooth[s] = 0.0f;
                vizSegWeight[s] = 0.0f;
                prevGainL[s] = 0.0f;
                prevGainR[s] = 0.0f;
            }
            vizExteriorEmPeak = 0.0f;
            vizExteriorMechGearPeak = 0.0f;
            vizExteriorWheelRailPeak = 0.0f;
            vizExteriorAeroPeak = 0.0f;
            lastActiveStageId = "CULLED";
            hasPrevRelAlong = false;
            return;
        }
        wasCulled = false;
        boolean isNearLod = (currentLodSegments >= cfg.lodNearSegments);

        // 3. Aggregate powered bogies into (profileId, tractionMode, freqCluster) groups
        int clusterCount = clusterAggregator.aggregate(topo, snap, cfg, isNearLod);

        // Dedicated exterior stationary-listener speed-regime acoustic balance:
        // Low speed (0-35 km/h): clear VVVF + mechanical/cooling + gearbox radiation.
        // Above 80 km/h: steep cosine-squared VVVF rolloff so VVVF is virtually inaudible behind wheel-rail & aero!
        float speedKmh = snap.trainSpeedMps * 3.6f;
        float rollSpan = Math.max(10.0f, cfg.exteriorEmRolloffEndKmh - cfg.exteriorEmRolloffStartKmh);
        float rollT = FastMath.clamp((speedKmh - cfg.exteriorEmRolloffStartKmh) / rollSpan, 0.0f, 1.0f);
        float cosHalf = 0.5f * (1.0f + (float) Math.cos(FastMath.PI * rollT));
        float lowSpeedFactor = cosHalf * cosHalf; // steeper rolloff: ~3% at 80 km/h, floor above 85 km/h
        float extEmWeight = FastMath.lerp(cfg.exteriorEmHighSpeedFloor, cfg.exteriorEmLowSpeedGain, lowSpeedFactor);
        float extMechWeight = FastMath.lerp(0.32f, cfg.exteriorMechGain, cosHalf);
        float extGearWeight = cfg.exteriorGearboxGain * FastMath.lerp(0.22f, 1.0f, cosHalf);
        vizExteriorEmSpeedWeight = extEmWeight;

        float emG = busMuted[SourceBus.ELECTROMAGNETIC.ordinal()] ? 0.0f : busGains[SourceBus.ELECTROMAGNETIC.ordinal()] * extEmWeight;
        float gbG = busMuted[SourceBus.GEARBOX.ordinal()] ? 0.0f : busGains[SourceBus.GEARBOX.ordinal()] * extGearWeight;
        float mcG = busMuted[SourceBus.MOTOR_MECHANICAL.ordinal()] ? 0.0f : busGains[SourceBus.MOTOR_MECHANICAL.ordinal()] * extMechWeight;
        float wrG = busMuted[SourceBus.WHEEL_RAIL.ordinal()] ? 0.0f : busGains[SourceBus.WHEEL_RAIL.ordinal()] * cfg.exteriorWheelRailGain;
        float aeG = busMuted[SourceBus.AERODYNAMIC.ordinal()] ? 0.0f : busGains[SourceBus.AERODYNAMIC.ordinal()] * cfg.exteriorAeroGain;

        // 4. Evaluate shared spectral frames for each active traction cluster
        lastActiveStageId = "OFF";
        MotorAcousticProfile dominantMotorProf = null;
        GearboxAcousticProfile dominantGearProf = null;
        MechanicalAcousticProfile dominantMechProf = null;
        WheelRailAcousticProfile wrProfile = null;
        AerodynamicAcousticProfile bodyAeroProf = null;
        AerodynamicAcousticProfile bogieAeroProf = null;
        AerodynamicAcousticProfile roofAeroProf = null;
        boolean anyRoofEquipped = false;

        for (int c = 0; c < snap.carriageCount; c++) {
            if (snap.carriages[c].roofEquipmentActive) {
                anyRoofEquipped = true;
                break;
            }
        }

        CarbodyAcousticProfile firstBodyProf = preset.getCarbody(firstCar.carbodyProfileId);
        if (firstBodyProf == null && preset.defaultCarbodyProfileRef != null) {
            firstBodyProf = preset.getCarbody(preset.defaultCarbodyProfileRef);
        }
        if (firstBodyProf != null) {
            bodyAeroProf = preset.getAero(firstBodyProf.carbodyAeroProfileRef);
            if (anyRoofEquipped && firstBodyProf.roofEquipmentAeroProfileRef != null) {
                roofAeroProf = preset.getAero(firstBodyProf.roofEquipmentAeroProfileRef);
            }
        }

        for (int c = 0; c < clusterCount; c++) {
            TractionClusterAggregator.TractionCluster cl = clusterAggregator.clusters[c];
            BogieAcousticProfile bp = preset.getBogie(cl.bogieProfileId);
            if (bp == null) continue;
            MotorAcousticProfile mp = preset.getMotor(bp.motorProfileRef);
            clusterEmEval[c].evaluateSpectrum(mp, cl.representativeMotor, blockDur);
            if (c == 0) {
                lastActiveStageId = clusterEmEval[c].getActiveStageId();
                dominantMotorProf = mp;
                dominantGearProf = preset.getGearbox(bp.gearboxProfileRef);
                dominantMechProf = preset.getMechanical(bp.mechanicalProfileRef);
                wrProfile = preset.getWheelRail(bp.wheelRailProfileRef);
                bogieAeroProf = preset.getAero(bp.aeroProfileRef);
            }
        }
        if (wrProfile == null) {
            wrProfile = preset.getFallbackWheelRail();
        }

        // Relative airflow speed for parametric aero (plus tunnel boost)
        float relVx = firstCar.vx - extrapListener.ambientWindX;
        float relVy = firstCar.vy - extrapListener.ambientWindY;
        float relVz = firstCar.vz - extrapListener.ambientWindZ;
        float vRelAero = (float) Math.sqrt(relVx * relVx + relVy * relVy + relVz * relVz);
        float tunnelMul = (extrapListener.environmentType == willow.train.prismriver.api.EnvironmentType.TUNNEL)
                ? preset.ambient.tunnelAeroBoost : 1.0f;
        float flangeInt = snap.events.curveFlangeIntensity;
        boolean blowerOn = snap.events.tractionBlowerEnabled;

        // Detect high-speed head/tail bow-wave crossing closest point of approach (CPA)
        float headRelAlong = (headX - extrapListener.x) * firstCar.forwardX
                + (headY - extrapListener.y) * firstCar.forwardY
                + (headZ - extrapListener.z) * firstCar.forwardZ;
        float tailRelAlong = (tailX - extrapListener.x) * lastCar.forwardX
                + (tailY - extrapListener.y) * lastCar.forwardY
                + (tailZ - extrapListener.z) * lastCar.forwardZ;

        // Detect teleport / loop wrap-around (sudden longitudinal jump > 22 m in one 5.3ms block)
        boolean teleported = hasPrevRelAlong && Math.abs(headRelAlong - prevHeadRelAlong) > 22.0f;
        if (teleported) {
            initializedDelays = false;
            lodMasterFade = 0.0f; // smooth 65 ms fade-in after loop wrap -> zero burst click!
            pressureWaveTarget = 0.0f;
            pressureWaveEnv = 0.0f;
            for (int s = 0; s < MAX_SEGMENTS; s++) {
                prevGainL[s] = 0.0f;
                prevGainR[s] = 0.0f;
            }
            for (int d = 0; d < TONAL_STREAMS; d++) {
                tonalDelayLines[d].clear();
            }
            for (int d = 0; d < BROADBAND_STREAMS; d++) {
                broadbandDelayLines[d].clear();
            }
        }

        // Only trigger smooth aerodynamic bow-wave whoosh on genuine high-speed flyby (>200 km/h = 55 m/s)
        // Never trigger on station arrival/low speed or teleport wraps!
        float rawAeroBusG = busMuted[SourceBus.AERODYNAMIC.ordinal()] ? 0.0f : busGains[SourceBus.AERODYNAMIC.ordinal()];
        if (hasPrevRelAlong && !teleported && rawAeroBusG > 0.0f && bodyAeroProf != null
                && bodyAeroProf.bowTailPressureWaveGain > 0.01f && vRelAero > 55.0f && minDist < 24.0f) {
            boolean headCrossed = Math.abs(headRelAlong - prevHeadRelAlong) < 18.0f
                    && ((prevHeadRelAlong < 0.0f && headRelAlong >= 0.0f)
                    || (prevHeadRelAlong > 0.0f && headRelAlong <= 0.0f));
            boolean tailCrossed = Math.abs(tailRelAlong - prevTailRelAlong) < 18.0f
                    && ((prevTailRelAlong < 0.0f && tailRelAlong >= 0.0f)
                    || (prevTailRelAlong > 0.0f && tailRelAlong <= 0.0f));
            if (headCrossed || tailCrossed) {
                float speedNorm = FastMath.clamp((vRelAero - 45.0f) / 90.0f, 0.15f, 1.25f);
                float distFactor = 6.0f / Math.max(4.5f, minDist);
                float waveStrength = bodyAeroProf.bowTailPressureWaveGain * 0.34f * speedNorm * speedNorm * distFactor
                        * (headCrossed ? 1.0f : 0.65f);
                pressureWaveTarget = Math.min(0.85f, pressureWaveTarget + waveStrength);
                pressureWavePanL = 0.707f;
                pressureWavePanR = 0.707f;
            }
        }
        prevHeadRelAlong = headRelAlong;
        prevTailRelAlong = tailRelAlong;
        hasPrevRelAlong = true;

        // Render active head/tail pressure wave with smooth rise & fall (zero percussive click/thump!)
        if ((pressureWaveEnv > 1.0e-4f || pressureWaveTarget > 1.0e-4f) && rawAeroBusG > 0.0f) {
            pressureWaveLp.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, 150.0f, 0.70f, 0.0f);
            float invSr = 1.0f / sampleRate;
            float targetDecay = (float) Math.exp(-invSr / 0.12f);
            float envFollow = 1.0f - (float) Math.exp(-invSr / 0.038f); // smooth 38 ms attack/release swell
            float pk = busPeaks[SourceBus.AERODYNAMIC.ordinal()];
            for (int i = 0; i < frames; i++) {
                pressureWaveTarget *= targetDecay;
                pressureWaveEnv += (pressureWaveTarget - pressureWaveEnv) * envFollow;
                float w = pressureWaveLp.processSample(pressureNoise.nextBrown() * 1.4f + pressureNoise.nextPink() * 0.45f);
                float s = w * pressureWaveEnv * rawAeroBusG * tunnelMul;
                outL[i] += s * pressureWavePanL;
                outR[i] += s * pressureWavePanR;
                float a = Math.abs(s);
                if (a > pk) pk = a;
            }
            pressureWaveTarget = FastMath.flushDenormal(pressureWaveTarget);
            pressureWaveEnv = FastMath.flushDenormal(pressureWaveEnv);
            pressureWaveLp.flushState();
            busPeaks[SourceBus.AERODYNAMIC.ordinal()] = pk;
        }

        // 5. Render decorrelated dry streams into variable delay lines when needed by DELAY_LINE or HYBRID
        boolean useDelayForTonal = (dopplerMode == DopplerMode.DELAY_LINE_DOPPLER);
        boolean useDelayForBroadband = (dopplerMode == DopplerMode.DELAY_LINE_DOPPLER || dopplerMode == DopplerMode.HYBRID);
        int tonalBlockStartIdx = 0;
        int broadbandBlockStartIdx = 0;

        if (useDelayForTonal) {
            for (int d = 0; d < TONAL_STREAMS; d++) {
                for (int i = 0; i < frames; i++) dryScratch[i] = 0.0f;
                for (int c = 0; c < clusterCount; c++) {
                    TractionClusterAggregator.TractionCluster cl = clusterAggregator.clusters[c];
                    BogieAcousticProfile bp = preset.getBogie(cl.bogieProfileId);
                    if (bp == null) continue;
                    float w = cl.energyWeight * bp.radiationGain;
                    if (emG > 0.0f && bp.motorProfileRef != null) {
                        dryEmStreams[d][c].renderBlock(preset.getMotor(bp.motorProfileRef), cl.representativeMotor, extraScratch, frames, sampleRate, 1.0f);
                        addScaled(extraScratch, dryScratch, frames, emG * w, busPeaks, SourceBus.ELECTROMAGNETIC.ordinal());
                    }
                    if (gbG > 0.0f && bp.gearboxProfileRef != null && c == 0) {
                        dryGearStreams[d].renderBlock(preset.getGearbox(bp.gearboxProfileRef), cl.representativeMotor, extraScratch, frames, sampleRate, 1.0f);
                        addScaled(extraScratch, dryScratch, frames, gbG * w, busPeaks, SourceBus.GEARBOX.ordinal());
                    }
                    if (mcG > 0.0f && bp.mechanicalProfileRef != null && c == 0) {
                        dryMechStreams[d].renderBlock(preset.getMechanical(bp.mechanicalProfileRef), cl.representativeMotor,
                                blowerOn, extraScratch, frames, sampleRate, 1.0f);
                        addScaled(extraScratch, dryScratch, frames, mcG * w, busPeaks, SourceBus.MOTOR_MECHANICAL.ordinal());
                    }
                }
                tonalDelayLines[d].writeBlock(dryScratch, frames);
            }
            tonalBlockStartIdx = tonalDelayLines[0].blockStartWriteIndex(frames);
        }

        // Smooth rhythmic carriage-gap & bogie passing modulation when consist passes directly abeam of listener
        float targetCarPassMod = 1.0f;
        boolean spanningListener = (headRelAlong >= 0.0f && tailRelAlong <= 0.0f)
                || (headRelAlong <= 0.0f && tailRelAlong >= 0.0f);
        if (spanningListener && minDist < 38.0f && snap.trainSpeedMps > 5.0f && cfg.exteriorCarPassModulationDepth > 0.005f) {
            float prox = FastMath.clamp(1.0f - (minDist / 38.0f), 0.0f, 1.0f);
            float carLen = Math.max(10.0f, firstCar.lengthMeters);
            float alongM = Math.abs(headRelAlong);
            float pulse = 0.62f * FastMath.sinTurns(alongM / carLen)
                    + 0.38f * FastMath.sinTurns(alongM / (carLen * 0.5f));
            targetCarPassMod = 1.0f + cfg.exteriorCarPassModulationDepth * prox * pulse;
        }
        float modAlpha = 1.0f - (float) Math.exp(-blockDur / 0.025f);
        carPassModSmooth += (targetCarPassMod - carPassModSmooth) * modAlpha;
        float wrGMod = wrG * carPassModSmooth;
        float aeGMod = aeG * (0.5f + 0.5f * carPassModSmooth);

        if (useDelayForBroadband) {
            if (aeG > 0.0f && roofAeroProf != null) {
                dryRoofAeroStream.renderBlock(roofAeroProf, vRelAero, extraScratch, frames, sampleRate, false);
            } else {
                for (int i = 0; i < frames; i++) extraScratch[i] = 0.0f;
            }
            if (aeG > 0.0f && bogieAeroProf != null) {
                dryBogieAeroStream.renderBlock(bogieAeroProf, vRelAero, bogieAeroScratch, frames, sampleRate, false);
            } else {
                for (int i = 0; i < frames; i++) bogieAeroScratch[i] = 0.0f;
            }
            for (int d = 0; d < BROADBAND_STREAMS; d++) {
                for (int i = 0; i < frames; i++) dryScratch[i] = 0.0f;
                if (wrG > 0.0f && wrProfile != null) {
                    dryWheelStreams[d].renderBlock(wrProfile, snap.trainSpeedMps, flangeInt, segMonoScratch, frames, sampleRate);
                    addScaled(segMonoScratch, dryScratch, frames, wrGMod, busPeaks, SourceBus.WHEEL_RAIL.ordinal());
                }
                if (aeG > 0.0f && bodyAeroProf != null) {
                    dryAeroStreams[d].renderBlock(bodyAeroProf, vRelAero, segMonoScratch, frames, sampleRate, false);
                    for (int i = 0; i < frames; i++) {
                        segMonoScratch[i] = (segMonoScratch[i] + bogieAeroScratch[i] * 0.55f + extraScratch[i] * 0.45f) * tunnelMul;
                    }
                    addScaled(segMonoScratch, dryScratch, frames, aeGMod, busPeaks, SourceBus.AERODYNAMIC.ordinal());
                }
                broadbandDelayLines[d].writeBlock(dryScratch, frames);
            }
            broadbandBlockStartIdx = broadbandDelayLines[0].blockStartWriteIndex(frames);
        } else {
            // OSCILLATOR_DOPPLER mode: render each of the 4 broadband streams ONCE per block (never double-stepped!)
            for (int d = 0; d < BROADBAND_STREAMS; d++) {
                float[] dst = oscBroadbandScratch[d];
                for (int i = 0; i < frames; i++) dst[i] = 0.0f;
                if (wrG > 0.0f && wrProfile != null) {
                    dryWheelStreams[d].renderBlock(wrProfile, snap.trainSpeedMps, flangeInt, extraScratch, frames, sampleRate);
                    addScaled(extraScratch, dst, frames, wrGMod, busPeaks, SourceBus.WHEEL_RAIL.ordinal());
                }
                if (aeG > 0.0f && bodyAeroProf != null) {
                    dryAeroStreams[d].renderBlock(bodyAeroProf, vRelAero, extraScratch, frames, sampleRate, false);
                    for (int i = 0; i < frames; i++) extraScratch[i] *= tunnelMul;
                    addScaled(extraScratch, dst, frames, aeGMod, busPeaks, SourceBus.AERODYNAMIC.ordinal());
                }
            }
        }

        // 6. Render each active finite line segment using FIXED longitudinal anchor positions u=(s+0.5)/8.
        //    When LOD switches 8 <-> 4 <-> 1 <-> 0, NO segment ever teleports along the train and effective radius
        //    never jumps; inactive slots crossfade smoothly in place while continuous RMS normalization keeps loudness flat!
        float smoothAlpha = 1.0f - (float) Math.exp(-blockDur / 0.075f);
        float dopplerSmoothAlpha = 1.0f - (float) Math.exp(-blockDur / 0.065f);
        float delaySmoothAlpha = 1.0f - (float) Math.exp(-blockDur / 0.032f);
        float gainSmoothAlpha = 1.0f - (float) Math.exp(-blockDur / 0.018f);
        // Fixed distributed segment radius (constant across LOD changes -> zero delay-line jumps on LOD switch!)
        float segEffectiveRadius = Math.max(cfg.minEffectiveRadiusMeters, (Math.max(25.0f, totalTrainLen) / (float) MAX_SEGMENTS) * 0.36f);
        float dopplerStrength = FastMath.clamp(cfg.exteriorDopplerStrength, 0.0f, 1.0f);

        // Update smooth segment activity weights first so energy normalization is 100% continuous (no step jump!)
        float weightSqSum = 0.0f;
        for (int s = 0; s < MAX_SEGMENTS; s++) {
            float targetSegActive = isSegmentSlotActive(s, currentLodSegments, cfg) ? 1.0f : 0.0f;
            if (!initializedDelays) {
                segWeightSmooth[s] = targetSegActive;
            } else {
                segWeightSmooth[s] += (targetSegActive - segWeightSmooth[s]) * smoothAlpha;
                if (segWeightSmooth[s] < 1.0e-4f && targetSegActive == 0.0f) {
                    segWeightSmooth[s] = 0.0f;
                }
            }
            weightSqSum += segWeightSmooth[s] * segWeightSmooth[s];
        }
        float energyNorm = (weightSqSum > 1.0e-5f) ? (lodMasterFade / (float) Math.sqrt(weightSqSum)) : 0.0f;

        for (int s = 0; s < MAX_SEGMENTS; s++) {
            if (segWeightSmooth[s] <= 1.0e-4f) {
                vizSegWeight[s] = 0.0f;
                prevGainL[s] = 0.0f;
                prevGainR[s] = 0.0f;
                continue;
            }
            boolean justWokeUp = (prevGainL[s] == 0.0f && prevGainR[s] == 0.0f && segWeightSmooth[s] < 0.25f);

            // FIXED longitudinal arc-length anchor u=(s+0.5)/8 mapped across actual carriage lengths
            // (handles mixed-length consists accurately while NEVER jumping when LOD switches!)
            float targetArc = ((s + 0.5f) / (float) MAX_SEGMENTS) * totalTrainLen;
            int carIdx = snap.carriageCount - 1;
            float accumArc = 0.0f;
            float localOffset = 0.0f;
            for (int c = 0; c < snap.carriageCount; c++) {
                float cLen = Math.max(1.0f, snap.carriages[c].lengthMeters);
                if (targetArc <= accumArc + cLen || c == snap.carriageCount - 1) {
                    carIdx = c;
                    float within = FastMath.clamp(targetArc - accumArc, 0.0f, cLen);
                    localOffset = (cLen * 0.5f) - within;
                    break;
                }
                accumArc += cLen;
            }
            CarriageRuntimeState segCar = snap.carriages[carIdx];
            float sx = segCar.x + segCar.vx * snapshotAgeSec + segCar.forwardX * localOffset;
            float sy = segCar.y + segCar.vy * snapshotAgeSec + segCar.forwardY * localOffset;
            float sz = segCar.z + segCar.vz * snapshotAgeSec + segCar.forwardZ * localOffset;

            RetardedTimeSolver.solve(sx, sy, sz, segCar.vx, segCar.vy, segCar.vz,
                    extrapListener, speedOfSound,
                    segEffectiveRadius, cfg.referenceDistanceMeters,
                    cfg.airAbsorptionCutoffNearHz, cfg.airAbsorptionCutoffFarHz,
                    propResult);

            // Distributed-segment near-field Doppler softening + user-tunable Doppler strength:
            // Far away -> natural approach/recede shift; passing close abeam -> smooth continuous glide (no S-wave cliff!)
            float dist = propResult.distanceMeters;
            float nearFieldSoften = dist / (float) Math.sqrt(dist * dist + segEffectiveRadius * segEffectiveRadius);
            float targetDoppler = 1.0f + (propResult.dopplerFactor - 1.0f) * nearFieldSoften * dopplerStrength;

            // Simple carbody occlusion when listener is nearly behind/ahead along track axis
            float dx = sx - extrapListener.x;
            float dy = sy - extrapListener.y;
            float dz = sz - extrapListener.z;
            float dLen = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
            float axisDot = dLen > 1e-4f
                    ? Math.abs((dx * segCar.forwardX + dy * segCar.forwardY + dz * segCar.forwardZ) / dLen)
                    : 0.0f;
            float occlusion = FastMath.lerp(1.0f, cfg.occlusionAttenuation, axisDot * axisDot);

            float totalGain = propResult.distanceGain * occlusion * energyNorm * segWeightSmooth[s];
            float targetGainL = totalGain * propResult.panGainL;
            float targetGainR = totalGain * propResult.panGainR;
            // Scale variable-delay propagation distance by effective radius & Doppler strength so delay-line Doppler matches
            float effDelayDist = (float) Math.sqrt(dist * dist + segEffectiveRadius * segEffectiveRadius);
            float targetDelaySamples = (effDelayDist / Math.max(100.0f, speedOfSound)) * sampleRate * (0.35f + 0.65f * dopplerStrength);

            // Snap delay & Doppler on init/wakeup; smooth delay & gains on active segments so
            // 60 Hz UI/game snapshot jitter or OS audio buffer bursts never cause delay-line crackles
            if (!initializedDelays || justWokeUp) {
                prevDelaySamples[s] = targetDelaySamples;
                smoothedDoppler[s] = targetDoppler;
                prevGainL[s] = initializedDelays ? 0.0f : targetGainL;
                prevGainR[s] = initializedDelays ? 0.0f : targetGainR;
            } else {
                float maxSlew = frames * 0.48f;
                float filteredDelta = (targetDelaySamples - prevDelaySamples[s]) * delaySmoothAlpha;
                float deltaDelay = FastMath.clamp(filteredDelta, -maxSlew, maxSlew);
                targetDelaySamples = prevDelaySamples[s] + deltaDelay;
                targetGainL = prevGainL[s] + (targetGainL - prevGainL[s]) * gainSmoothAlpha;
                targetGainR = prevGainR[s] + (targetGainR - prevGainR[s]) * gainSmoothAlpha;
                smoothedDoppler[s] += (targetDoppler - smoothedDoppler[s]) * dopplerSmoothAlpha;
            }
            float segDopplerBase = smoothedDoppler[s];

            // Record telemetry for Studio visualizer
            vizSegX[s] = sx;
            vizSegZ[s] = sz;
            vizSegDoppler[s] = segDopplerBase;
            vizSegWeight[s] = totalGain;

            int tonalIdx = s % TONAL_STREAMS;
            int streamIdx = s % BROADBAND_STREAMS;

            // --- Path A: Tonal VVVF / Gearbox / Mechanical ---
            if (useDelayForTonal) {
                tonalDelayLines[tonalIdx].readTapBlockMono(
                        tonalBlockStartIdx, frames,
                        prevDelaySamples[s], targetDelaySamples,
                        segMonoScratch);
                segmentAirLp[s].configure(BiquadFilter.FilterType.LOWPASS, sampleRate,
                        propResult.airAbsorptionCutoffHz, 0.7f, 0.0f);
                segmentAirLp[s].processBlockInPlace(segMonoScratch, frames);

                float invF = 1.0f / frames;
                float dgl = (targetGainL - prevGainL[s]) * invF;
                float dgr = (targetGainR - prevGainR[s]) * invF;
                float gl = prevGainL[s];
                float gr = prevGainR[s];
                for (int i = 0; i < frames; i++) {
                    float m = segMonoScratch[i];
                    outL[i] += m * gl;
                    outR[i] += m * gr;
                    gl += dgl;
                    gr += dgr;
                }
            } else {
                // OSCILLATOR_DOPPLER (also used for tonal part of HYBRID):
                // Zero comb filtering, smooth distributed-segment Doppler ratio, Nyquist anti-aliasing built in!
                for (int i = 0; i < frames; i++) segMonoScratch[i] = 0.0f;

                if (emG > 0.0f && clusterCount > 0) {
                    OscillatorBank bank = segmentOscBanks[s];
                    bank.clearTargets();
                    int slot = 0;
                    // Micro-detune per segment (+/- 0.12%) simulating real mechanical/inverter tolerances
                    float microDetune = 1.0f + ((s - 3.5f) * 0.00035f);
                    float segDoppler = segDopplerBase * microDetune;

                    for (int c = 0; c < clusterCount; c++) {
                        TractionClusterAggregator.TractionCluster cl = clusterAggregator.clusters[c];
                        SpectralFrame sf = clusterEmEval[c].getLastSpectralFrame();
                        float cw = cl.energyWeight * emG;
                        for (int p = 0; p < sf.count && slot < bank.capacity(); p++) {
                            float pAmp = sf.amps[p] * cw;
                            // Skip inaudible sub-noise-floor partials (< -76 dB) to save CPU at >80 km/h
                            if (pAmp > 1.5e-4f) {
                                bank.setTarget(slot++, sf.freqs[p] * segDoppler, pAmp, sampleRate);
                            }
                        }
                    }
                    bank.renderAdd(segMonoScratch, frames, sampleRate);

                    // Apply dominant motor structural resonances shifted by segment Doppler
                    if (slot > 0 && dominantMotorProf != null && dominantMotorProf.resonanceFilters) {
                        List<ResonancePeakProfile> peaks = dominantMotorProf.resonancePeaks;
                        int rc = Math.min(3, peaks.size());
                        for (int r = 0; r < rc; r++) {
                            ResonancePeakProfile rp = peaks.get(r);
                            segmentResonances[s][r].configure(BiquadFilter.FilterType.PEAKING, sampleRate,
                                    rp.centerFreqHz * segDopplerBase, rp.q, rp.gainDb);
                            segmentResonances[s][r].processBlockInPlace(segMonoScratch, frames);
                        }
                    }
                    updatePeakScaled(segMonoScratch, frames, totalGain, busPeaks, SourceBus.ELECTROMAGNETIC.ordinal());
                }

                if (gbG > 0.0f && dominantGearProf != null && clusterCount > 0) {
                    segmentGearVoices[s].renderBlock(dominantGearProf, clusterAggregator.clusters[0].representativeMotor,
                            extraScratch, frames, sampleRate, segDopplerBase);
                    addScaled(extraScratch, segMonoScratch, frames, gbG, busPeaks, SourceBus.GEARBOX.ordinal());
                }
                if (mcG > 0.0f && dominantMechProf != null && clusterCount > 0) {
                    segmentMechVoices[s].renderBlock(dominantMechProf, clusterAggregator.clusters[0].representativeMotor,
                            blowerOn && s == 0, extraScratch, frames, sampleRate, segDopplerBase);
                    addScaled(extraScratch, segMonoScratch, frames, mcG, busPeaks, SourceBus.MOTOR_MECHANICAL.ordinal());
                }

                // Air absorption lowpass for distance realism
                segmentAirLp[s].configure(BiquadFilter.FilterType.LOWPASS, sampleRate,
                        propResult.airAbsorptionCutoffHz, 0.7f, 0.0f);
                segmentAirLp[s].processBlockInPlace(segMonoScratch, frames);

                // Smooth stereo pan ramp into master exterior mix
                float invF = 1.0f / frames;
                float dgl = (targetGainL - prevGainL[s]) * invF;
                float dgr = (targetGainR - prevGainR[s]) * invF;
                float gl = prevGainL[s];
                float gr = prevGainR[s];
                for (int i = 0; i < frames; i++) {
                    float m = segMonoScratch[i];
                    outL[i] += m * gl;
                    outR[i] += m * gr;
                    gl += dgl;
                    gr += dgr;
                }
            }

            // --- Path B: Broadband Wheel-Rail & Aerodynamic ---
            if (useDelayForBroadband) {
                // Upper segments (4..7) read with a 2833-sample (~59ms) prime decorrelation offset
                // so paired segments sharing a broadband ring buffer NEVER produce comb-filter stripes!
                float bbDecorr = (s >= BROADBAND_STREAMS) ? UPPER_SEGMENT_DECORR_SAMPLES : 0.0f;
                broadbandDelayLines[streamIdx].readTapBlockAddStereo(
                        broadbandBlockStartIdx, frames,
                        prevDelaySamples[s] + bbDecorr, targetDelaySamples + bbDecorr,
                        prevGainL[s], targetGainL,
                        prevGainR[s], targetGainR,
                        outL, outR);
            } else {
                // Pure OSCILLATOR_DOPPLER mode reads pre-rendered broadband buffers (zero double-stepping clicks!)
                float[] bbSrc = oscBroadbandScratch[streamIdx];
                float invF = 1.0f / frames;
                float dgl = (targetGainL - prevGainL[s]) * invF;
                float dgr = (targetGainR - prevGainR[s]) * invF;
                float gl = prevGainL[s];
                float gr = prevGainR[s];
                for (int i = 0; i < frames; i++) {
                    float m = bbSrc[i];
                    outL[i] += m * gl;
                    outR[i] += m * gr;
                    gl += dgl;
                    gr += dgr;
                }
            }

            prevDelaySamples[s] = targetDelaySamples;
            prevGainL[s] = targetGainL;
            prevGainR[s] = targetGainR;
        }
        initializedDelays = true;

        // Smooth exterior source energy telemetry for Platform Test visualizer
        vizExteriorEmPeak = Math.max(busPeaks[SourceBus.ELECTROMAGNETIC.ordinal()], vizExteriorEmPeak * 0.85f);
        float mgPk = Math.max(busPeaks[SourceBus.MOTOR_MECHANICAL.ordinal()], busPeaks[SourceBus.GEARBOX.ordinal()]);
        vizExteriorMechGearPeak = Math.max(mgPk, vizExteriorMechGearPeak * 0.85f);
        vizExteriorWheelRailPeak = Math.max(busPeaks[SourceBus.WHEEL_RAIL.ordinal()], vizExteriorWheelRailPeak * 0.85f);
        vizExteriorAeroPeak = Math.max(busPeaks[SourceBus.AERODYNAMIC.ordinal()], vizExteriorAeroPeak * 0.85f);
    }

    /**
     * Symmetric subset selection of fixed longitudinal slots for LOD 8 / 4 / 1 / 0 so no slot ever teleports.
     */
    private static boolean isSegmentSlotActive(int slot, int lodSegs, ExteriorLineSourceConfig cfg) {
        if (lodSegs <= 0) return false;
        if (lodSegs >= MAX_SEGMENTS) return true;
        if (lodSegs == cfg.lodMediumSegments || lodSegs == 4) {
            return slot == 0 || slot == 2 || slot == 5 || slot == 7;
        }
        if (lodSegs == 1) {
            return slot == 3;
        }
        return slot < lodSegs;
    }

    private static int selectLodWithHysteresis(int currentSegs, float dist, ExteriorLineSourceConfig cfg) {
        float h = cfg.lodHysteresisMeters;
        if (currentSegs == cfg.lodNearSegments) {
            if (dist > cfg.cullDistMeters + h) return 0;
            if (dist > cfg.mediumToFarDistMeters + h) return cfg.lodFarSegments;
            if (dist > cfg.nearToMediumDistMeters + h) return cfg.lodMediumSegments;
            return cfg.lodNearSegments;
        } else if (currentSegs == cfg.lodMediumSegments) {
            if (dist < cfg.nearToMediumDistMeters - h) return cfg.lodNearSegments;
            if (dist > cfg.cullDistMeters + h) return 0;
            if (dist > cfg.mediumToFarDistMeters + h) return cfg.lodFarSegments;
            return cfg.lodMediumSegments;
        } else if (currentSegs == cfg.lodFarSegments) {
            if (dist < cfg.nearToMediumDistMeters - h) return cfg.lodNearSegments;
            if (dist < cfg.mediumToFarDistMeters - h) return cfg.lodMediumSegments;
            if (dist > cfg.cullDistMeters + h) return 0;
            return cfg.lodFarSegments;
        } else {
            if (dist < cfg.nearToMediumDistMeters - h) return cfg.lodNearSegments;
            if (dist < cfg.mediumToFarDistMeters - h) return cfg.lodMediumSegments;
            if (dist < cfg.cullDistMeters - h) return cfg.lodFarSegments;
            return 0;
        }
    }

    private static float distancePointToSegment(float px, float py, float pz,
                                                float ax, float ay, float az,
                                                float bx, float by, float bz) {
        float abx = bx - ax, aby = by - ay, abz = bz - az;
        float apx = px - ax, apy = py - ay, apz = pz - az;
        float abLenSq = abx * abx + aby * aby + abz * abz;
        float t = abLenSq > 1.0e-5f ? FastMath.clamp((apx * abx + apy * aby + apz * abz) / abLenSq, 0.0f, 1.0f) : 0.0f;
        float cx = ax + abx * t;
        float cy = ay + aby * t;
        float cz = az + abz * t;
        float dx = px - cx, dy = py - cy, dz = pz - cz;
        return (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    private static void addScaled(float[] src, float[] dst, int frames, float gain, float[] peaks, int busIdx) {
        float pk = peaks[busIdx];
        for (int i = 0; i < frames; i++) {
            float v = src[i] * gain;
            dst[i] += v;
            float a = Math.abs(v);
            if (a > pk) pk = a;
        }
        peaks[busIdx] = pk;
    }

    private static void updatePeakScaled(float[] buf, int frames, float scale, float[] peaks, int busIdx) {
        float pk = peaks[busIdx];
        for (int i = 0; i < frames; i++) {
            float a = Math.abs(buf[i] * scale);
            if (a > pk) pk = a;
        }
        peaks[busIdx] = pk;
    }
}
