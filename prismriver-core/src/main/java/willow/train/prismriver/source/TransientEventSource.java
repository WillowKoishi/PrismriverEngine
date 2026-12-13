package willow.train.prismriver.source;

import willow.train.prismriver.api.AcousticEventState;
import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.profile.AmbientAcousticProfile;
import willow.train.prismriver.profile.MechanicalAcousticProfile;

/**
 * Zero-allocation synthesizer for discrete/stateful railway acoustic events:
 * 1. Air compressor start-up ramp, rhythmic run, and pneumatic unloader exhaust hiss
 * 2. Rail switch / frog double-bogie metallic impact clack
 * 3. Pantograph detachment high-voltage arc spark & 100 Hz AC buzz
 * 4. Tunnel portal entry/exit pressure wave thump & cabin ear-pressure damping envelope
 */
public final class TransientEventSource {

    private final NoiseGenerator noise;
    private final BiquadFilter compBodyFilter = new BiquadFilter();
    private final BiquadFilter exhaustFilter = new BiquadFilter();
    private final BiquadFilter arcSparkFilter = new BiquadFilter();
    private final BiquadFilter portalBoomFilter = new BiquadFilter();

    // Sequence trackers for lock-free monotonic event triggers
    private int lastArcSeq = 0;
    private int lastPortalSeq = 0;
    private EnvironmentType lastEnvType = null;

    // 1. Air compressor state
    private boolean prevCompressorOn = false;
    private float compressorSpin = 0.0f; // 0..1
    private float compressorPhase = 0.0f;
    private float exhaustEnv = 0.0f;

    // 3. Pantograph detachment arc state
    private float arcEnv = 0.0f;
    private float arcPhase100Hz = 0.0f;
    private float arcBurstTimer = 0.0f;

    // 4. Tunnel portal pressure wave & cabin ear-pressure sensation
    private float portalBoomEnv = 0.0f;
    private float portalAge, portalDuration;
    private float portalSign = 1;
    private float entryRemaining, exitRemaining;
    private float portalCenterHz;
    private float earPressureEnv = 0.0f; // 0 = normal, up to 1 = peak ear-drum pressure damping

    public TransientEventSource(long seed) {
        this.noise = new NoiseGenerator(seed ^ 0x62C94E71L);
    }

    /**
     * Current cabin ear-pressure damping amount in [0, 1].
     * Used by PrismriverEngine to subtly dip cabin upper-mid/high clarity on tunnel entry/exit
     * before smoothly popping back to normal hearing.
     */
    public float getEarPressureAmount() {
        return earPressureEnv;
    }

    public boolean isAirCompressorRunning() {
        return compressorSpin > 0.05f || exhaustEnv > 0.02f;
    }

    public void processBlockAdd(AcousticEventState events, EnvironmentType envType, ListenerType lisType,
                                MechanicalAcousticProfile mechProf, AmbientAcousticProfile ambProf,
                                float trainSpeedMps, boolean pantographPresent,
                                float mechBusGain, float ambientBusGain,
                                float[] outL, float[] outR, float[] busPeaks,
                                int mechBusIdx, int ambBusIdx,
                                int frames, float sampleRate) {
        processBlockAdd(events, envType, lisType, mechProf, ambProf, trainSpeedMps, pantographPresent,
                mechBusGain, ambientBusGain, outL, outR, busPeaks, mechBusIdx, ambBusIdx, frames, sampleRate, 0);
    }

    /** Discard pulses from an old scene before processing the next snapshot. */
    public void resetPortals() {
        entryRemaining = exitRemaining = 0;
        earPressureEnv = portalBoomEnv = portalAge = 0;
        lastEnvType = null;
        portalBoomFilter.resetState();
    }

    private void portalPulse(boolean entering, boolean tail, float speed, ListenerType listener,
                             AmbientAcousticProfile ambient) {
        float v = Math.abs(speed) / 90;
        float factor = Math.min(1.85f, v * v);
        portalBoomEnv = factor * (entering ? 1 : 0.78f) * (tail ? 0.52f : 1);
        portalSign = entering != tail ? 1 : -1;
        portalCenterHz = tail ? 100 : entering ? 155 : 210;
        portalDuration = (tail ? .115f : entering ? .19f : .24f) / (.80f + .22f * v);
        portalAge = 0;
        if (listener != ListenerType.EXTERIOR && ambient != null) {
            float depth = ambient.tunnelEarPressureDepth * Math.min(1.2f, factor) * (tail ? 0.44f : 1);
            earPressureEnv = Math.max(earPressureEnv, FastMath.clamp(depth, 0, 0.92f));
        }
    }

    public void processBlockAdd(AcousticEventState events, EnvironmentType envType, ListenerType lisType,
                                MechanicalAcousticProfile mechProf, AmbientAcousticProfile ambProf,
                                float trainSpeedMps, boolean pantographPresent,
                                float mechBusGain, float ambientBusGain,
                                float[] outL, float[] outR, float[] busPeaks,
                                int mechBusIdx, int ambBusIdx,
                                int frames, float sampleRate, float trainLengthMeters) {
        if (events == null) return;
        float invSr = 1.0f / sampleRate;
        float blockDur = frames * invSr;

        // Detect new monotonic triggers
        if (events.pantographArcSeq != lastArcSeq) {
            lastArcSeq = events.pantographArcSeq;
            if (pantographPresent) {
                arcEnv = Math.min(1.5f, arcEnv + FastMath.clamp(events.pantographArcIntensity, 0.25f, 1.5f));
                arcBurstTimer = 0.09f;
            }
        }

        // Auto-detect tunnel entry/exit when EnvironmentType transitions into/out of TUNNEL
        boolean autoPortal = false;
        boolean autoEntering = true;
        if (lastEnvType != null && lastEnvType != envType) {
            if (envType == EnvironmentType.TUNNEL) {
                autoPortal = true;
                autoEntering = true;
            } else if (lastEnvType == EnvironmentType.TUNNEL) {
                autoPortal = true;
                autoEntering = false;
            }
        }
        lastEnvType = envType;

        // Integrate travelled distance. Entry and exit can overlap in a short tunnel.
        float distance = Math.abs(trainSpeedMps) * blockDur;
        if (entryRemaining > 0 && (entryRemaining -= distance) <= 0) {
            portalPulse(true, true, trainSpeedMps, lisType, ambProf);
        }
        if (exitRemaining > 0 && (exitRemaining -= distance) <= 0) {
            portalPulse(false, true, trainSpeedMps, lisType, ambProf);
        }
        if (events.tunnelPortalSeq != lastPortalSeq || autoPortal) {
            boolean entering = autoPortal ? autoEntering : events.tunnelPortalEntering;
            float spd = autoPortal ? trainSpeedMps : events.tunnelPortalSpeedMps;
            lastPortalSeq = events.tunnelPortalSeq;
            portalPulse(entering, false, spd, lisType, ambProf);
            if (entering) entryRemaining = trainLengthMeters;
            else exitRemaining = trainLengthMeters;
        }

        // Air compressor on -> off triggers crisp pneumatic unloader exhaust hiss
        if (prevCompressorOn && !events.airCompressorEnabled) {
            exhaustEnv = 1.0f;
        }
        prevCompressorOn = events.airCompressorEnabled;

        // Smooth compressor spin-up / spin-down
        float targetSpin = events.airCompressorEnabled ? 1.0f : 0.0f;
        float spinRate = events.airCompressorEnabled ? (blockDur / 0.42f) : (blockDur / 0.22f);
        if (compressorSpin < targetSpin) compressorSpin = Math.min(1.0f, compressorSpin + spinRate);
        else if (compressorSpin > targetSpin) compressorSpin = Math.max(0.0f, compressorSpin - spinRate);

        // Smooth cabin ear-pressure recovery
        float recSec = (ambProf != null) ? Math.max(0.25f, ambProf.tunnelEarPressureRecoverySec) : 0.85f;
        earPressureEnv *= (float) Math.exp(-blockDur / recSec);
        if (earPressureEnv < 1.0e-3f) earPressureEnv = 0.0f;

        // Configure filters when active
        float interiorScale = (lisType == ListenerType.EXTERIOR) ? 1.0f : 0.58f;
        float compGain = (mechProf != null ? mechProf.airCompressorGain : 0.24f) * mechBusGain * interiorScale;
        float compBaseHz = (mechProf != null ? mechProf.airCompressorPulseHz : 46.0f) * (0.45f + 0.55f * compressorSpin);
        float exhGain = (mechProf != null ? mechProf.compressorExhaustGain : 0.42f) * mechBusGain * interiorScale;
        float arcGain = (ambProf != null ? ambProf.pantographArcGain : 0.55f) * ambientBusGain * (lisType == ListenerType.EXTERIOR ? 1.0f : 0.48f);
        float boomGain = (ambProf != null ? ambProf.tunnelPortalBoomGain : 0.65f) * ambientBusGain;

        boolean anyComp = compressorSpin > 1.0e-3f && compGain > 1.0e-4f;
        boolean anyExh = exhaustEnv > 1.0e-3f && exhGain > 1.0e-4f;
        boolean anyArc = (arcEnv > 1.0e-3f || arcBurstTimer > 0.0f) && arcGain > 1.0e-4f;
        boolean anyBoom = portalBoomEnv > 1.0e-4f;

        if (!anyComp && !anyExh && !anyArc && !anyBoom) return;

        if (anyComp) compBodyFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 260.0f, 1.3f, 0.0f);
        if (anyExh) exhaustFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 2400.0f, 0.85f, 0.0f);
        if (anyArc) arcSparkFilter.configure(BiquadFilter.FilterType.HIGHPASS, sampleRate, 1900.0f, 0.9f, 0.0f);
        if (anyBoom) portalBoomFilter.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, portalCenterHz, 0.78f, 0.0f);

        float exhDecay = (float) Math.exp(-invSr / 0.24f);
        float arcDecay = (float) Math.exp(-invSr / 0.022f);
        float boomDecay = anyBoom ? (float) Math.exp(-invSr / portalDuration) : 0;

        float mechPk = busPeaks[mechBusIdx];
        float ambPk = busPeaks[ambBusIdx];

        for (int i = 0; i < frames; i++) {
            float mechOut = 0.0f;
            float ambOut = 0.0f;

            // 1. Air compressor run + unloader exhaust
            if (anyComp) {
                compressorPhase += compBaseHz * invSr;
                if (compressorPhase >= 1.0f) compressorPhase -= 1.0f;
                float p1 = FastMath.sinTurnsUnit(compressorPhase);
                float p2 = FastMath.sinTurns(compressorPhase * 2.0f);
                float p3 = FastMath.sinTurns(compressorPhase * 3.0f);
                float body = compBodyFilter.processSample(noise.nextPink()) * (0.65f + 0.35f * p1);
                mechOut += (p1 * 0.42f + p2 * 0.26f + p3 * 0.14f + body * 0.45f) * compressorSpin * compGain;
            }
            if (anyExh) {
                float hiss = exhaustFilter.processSample(noise.nextWhite()) * exhaustEnv * exhGain;
                mechOut += hiss;
                exhaustEnv *= exhDecay;
            }

            // 3. Pantograph detachment arc
            if (anyArc) {
                if (arcBurstTimer > 0.0f) {
                    arcBurstTimer -= invSr;
                    if (noise.nextWhite() > 0.985f) {
                        arcEnv = Math.min(1.3f, arcEnv + 0.45f);
                    }
                }
                arcPhase100Hz += 100.0f * invSr;
                if (arcPhase100Hz >= 1.0f) arcPhase100Hz -= 1.0f;
                float rawSpark = noise.nextWhite();
                // Non-linear crackle bursts + 100 Hz AC mains arc buzz
                float crackle = arcSparkFilter.processSample(rawSpark * rawSpark * (rawSpark >= 0 ? 1.0f : -1.0f)) * 2.4f;
                float buzz = FastMath.sinTurnsUnit(arcPhase100Hz) * 0.32f + FastMath.sinTurns(arcPhase100Hz * 3.0f) * 0.18f;
                ambOut += (crackle + buzz) * arcEnv * arcGain;
                arcEnv *= arcDecay;
            }

            // 4. Tunnel portal pressure wave boom
            if (anyBoom) {
                portalAge += invSr;
                float onset = FastMath.clamp(portalAge / .034f, 0, 1);
                float t = (portalAge - .035f) * 84;
                float pulse = -t / ((1 + t * t) * (1 + t * t));
                float wash = portalBoomFilter.processSample(noise.nextPink() + .88f * noise.nextBrown());
                ambOut += (portalSign * pulse + wash * .92f) * portalBoomEnv * boomGain * onset;
                portalBoomEnv *= boomDecay;
            }

            float total = mechOut + ambOut;
            outL[i] += total;
            outR[i] += total;

            float am = Math.abs(mechOut);
            if (am > mechPk) mechPk = am;
            float aa = Math.abs(ambOut);
            if (aa > ambPk) ambPk = aa;
        }

        exhaustEnv = FastMath.flushDenormal(exhaustEnv);
        arcEnv = FastMath.flushDenormal(arcEnv);
        portalBoomEnv = FastMath.flushDenormal(portalBoomEnv);
        busPeaks[mechBusIdx] = mechPk;
        busPeaks[ambBusIdx] = ambPk;
        compBodyFilter.flushState();
        exhaustFilter.flushState();
        arcSparkFilter.flushState();
        portalBoomFilter.flushState();
    }
}
