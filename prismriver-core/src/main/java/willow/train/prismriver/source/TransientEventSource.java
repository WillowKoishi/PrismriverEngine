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
    private final BiquadFilter switchLowFilter = new BiquadFilter();
    private final BiquadFilter switchHighFilter = new BiquadFilter();
    private final BiquadFilter arcSparkFilter = new BiquadFilter();
    private final BiquadFilter portalBoomFilter = new BiquadFilter();

    // Sequence trackers for lock-free monotonic event triggers
    private int lastSwitchSeq = 0;
    private int lastArcSeq = 0;
    private int lastPortalSeq = 0;
    private EnvironmentType lastEnvType = null;

    // 1. Air compressor state
    private boolean prevCompressorOn = false;
    private float compressorSpin = 0.0f; // 0..1
    private float compressorPhase = 0.0f;
    private float exhaustEnv = 0.0f;

    // 2. Rail switch double-axle impact state
    private float switchEnv1 = 0.0f;
    private float switchEnv2 = 0.0f;
    private float switchDelayTimerSec = -1.0f;
    private float switchPendingIntensity = 0.0f;

    // 3. Pantograph detachment arc state
    private float arcEnv = 0.0f;
    private float arcPhase100Hz = 0.0f;
    private float arcBurstTimer = 0.0f;

    // 4. Tunnel portal pressure wave & cabin ear-pressure sensation
    private float portalBoomTarget = 0.0f;
    private float portalBoomEnv = 0.0f;
    private float portalPhase = 0.0f;
    private float portalFreqHz = 34.0f;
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
        if (events == null) return;
        float invSr = 1.0f / sampleRate;
        float blockDur = frames * invSr;

        // Detect new monotonic triggers
        if (events.switchImpactSeq != lastSwitchSeq) {
            lastSwitchSeq = events.switchImpactSeq;
            float inten = FastMath.clamp(events.switchImpactIntensity, 0.2f, 1.5f);
            switchEnv1 = Math.min(1.5f, switchEnv1 + inten);
            // Second axle on same bogie (~2.5 m wheelbase) hits shortly after
            float effSpeed = Math.max(8.0f, trainSpeedMps);
            switchDelayTimerSec = FastMath.clamp(2.5f / effSpeed, 0.025f, 0.28f);
            switchPendingIntensity = inten * 0.88f;
        }

        if (events.pantographArcSeq != lastArcSeq) {
            lastArcSeq = events.pantographArcSeq;
            if (pantographPresent || lisType == ListenerType.EXTERIOR) {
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

        if (events.tunnelPortalSeq != lastPortalSeq || autoPortal) {
            boolean entering = autoPortal ? autoEntering : events.tunnelPortalEntering;
            float spd = Math.max(0.0f, autoPortal ? trainSpeedMps : events.tunnelPortalSpeedMps);
            lastPortalSeq = events.tunnelPortalSeq;

            // Physical micro-pressure wave scales as ~v^2.5 (negligible below ~60-80 km/h, strong at 250-486 km/h)
            if (spd > 8.0f) {
                float ratio = spd / 90.0f; // 90 m/s = 324 km/h reference
                float speedFactor = FastMath.clamp((float) Math.pow(ratio, 2.5), 0.0f, 1.55f);
                portalBoomTarget = Math.min(1.45f, speedFactor * (entering ? 1.0f : 0.72f));
                portalFreqHz = entering ? 30.0f : 40.0f;
                portalPhase = 0.0f;
                if (lisType != ListenerType.EXTERIOR && ambProf != null) {
                    // Cabin pressure transient scales as dynamic pressure ~v^2
                    float earScale = FastMath.clamp(ratio * ratio, 0.0f, 1.30f);
                    float depth = FastMath.clamp(ambProf.tunnelEarPressureDepth * earScale, 0.0f, 0.92f);
                    if (depth > 0.02f) {
                        earPressureEnv = Math.max(earPressureEnv, depth);
                    }
                }
            }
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
        float swGain = (mechProf != null ? mechProf.switchImpactGain : 0.58f) * mechBusGain * (lisType == ListenerType.EXTERIOR ? 1.0f : 0.65f);
        float arcGain = (ambProf != null ? ambProf.pantographArcGain : 0.55f) * ambientBusGain * (lisType == ListenerType.EXTERIOR ? 1.0f : 0.48f);
        float boomGain = (ambProf != null ? ambProf.tunnelPortalBoomGain : 0.65f) * ambientBusGain;

        boolean anyComp = compressorSpin > 1.0e-3f && compGain > 1.0e-4f;
        boolean anyExh = exhaustEnv > 1.0e-3f && exhGain > 1.0e-4f;
        boolean anySw = (switchEnv1 > 1.0e-3f || switchEnv2 > 1.0e-3f || switchDelayTimerSec > 0.0f) && swGain > 1.0e-4f;
        boolean anyArc = (arcEnv > 1.0e-3f || arcBurstTimer > 0.0f) && arcGain > 1.0e-4f;
        boolean anyBoom = (portalBoomEnv > 1.0e-4f || portalBoomTarget > 1.0e-4f) && boomGain > 1.0e-4f;

        if (!anyComp && !anyExh && !anySw && !anyArc && !anyBoom) return;

        if (anyComp) compBodyFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 260.0f, 1.3f, 0.0f);
        if (anyExh) exhaustFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 2400.0f, 0.85f, 0.0f);
        if (anySw) {
            switchLowFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 135.0f, 1.5f, 0.0f);
            switchHighFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 1650.0f, 1.8f, 0.0f);
        }
        if (anyArc) arcSparkFilter.configure(BiquadFilter.FilterType.HIGHPASS, sampleRate, 1900.0f, 0.9f, 0.0f);
        if (anyBoom) portalBoomFilter.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, 92.0f, 0.8f, 0.0f);

        float exhDecay = (float) Math.exp(-invSr / 0.24f);
        float swDecay = (float) Math.exp(-invSr / 0.032f);
        float arcDecay = (float) Math.exp(-invSr / 0.022f);
        float boomDecay = (float) Math.exp(-invSr / 0.19f);
        float boomAttackFollow = 1.0f - (float) Math.exp(-invSr / 0.028f); // smooth 28 ms pressure swell attack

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

            // 2. Rail switch double-axle clack
            if (anySw) {
                if (switchDelayTimerSec > 0.0f) {
                    switchDelayTimerSec -= invSr;
                    if (switchDelayTimerSec <= 0.0f) {
                        switchEnv2 = Math.min(1.5f, switchEnv2 + switchPendingIntensity);
                    }
                }
                float totalSw = switchEnv1 + switchEnv2;
                if (totalSw > 1.0e-4f) {
                    float w = noise.nextWhite();
                    float thump = switchLowFilter.processSample(w) * 1.4f;
                    float clack = switchHighFilter.processSample(w) * 0.75f;
                    mechOut += (thump + clack) * totalSw * swGain;
                    switchEnv1 *= swDecay;
                    switchEnv2 *= swDecay;
                }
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

            // 4. Tunnel portal pressure wave boom (smooth aerodynamic pressure swell)
            if (anyBoom) {
                portalBoomTarget *= boomDecay;
                portalBoomEnv += (portalBoomTarget - portalBoomEnv) * boomAttackFollow;
                portalPhase += portalFreqHz * invSr;
                if (portalPhase >= 1.0f) portalPhase -= 1.0f;
                float subWave = FastMath.sinTurnsUnit(portalPhase) * 0.58f
                        + portalBoomFilter.processSample(noise.nextBrown() * 2.2f) * 0.72f;
                ambOut += subWave * portalBoomEnv * boomGain;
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
        switchEnv1 = FastMath.flushDenormal(switchEnv1);
        switchEnv2 = FastMath.flushDenormal(switchEnv2);
        arcEnv = FastMath.flushDenormal(arcEnv);
        portalBoomTarget = FastMath.flushDenormal(portalBoomTarget);
        portalBoomEnv = FastMath.flushDenormal(portalBoomEnv);
        busPeaks[mechBusIdx] = mechPk;
        busPeaks[ambBusIdx] = ambPk;
        compBodyFilter.flushState();
        exhaustFilter.flushState();
        switchLowFilter.flushState();
        switchHighFilter.flushState();
        arcSparkFilter.flushState();
        portalBoomFilter.flushState();
    }
}
