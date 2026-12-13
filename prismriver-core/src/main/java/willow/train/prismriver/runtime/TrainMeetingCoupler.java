package willow.train.prismriver.runtime;

import willow.train.prismriver.api.AudioBlockRenderer;
import willow.train.prismriver.api.AudioConfig;
import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.dsp.SoftLimiter;

/**
 * Zero-allocation in-cabin two-train passing / meeting acoustic coupler (两车交会·车内听音声学耦合器).
 *
 * Combines:
 * 1. Host train ({@link PrismriverEngine} in PASSENGER_CABIN or DRIVER_CAB mode)
 * 2. Oncoming train ({@link PrismriverEngine} in EXTERIOR mode evaluated at the moving host listener's
 *    exact relative position & velocity for true relative-speed Doppler), passed through a continuous-state
 *    double-glazed carbody sound-insulation low-pass filter and smoothly ramped side-window directional balance.
 * 3. Physics-driven, strictly click-free in-cabin passing aerodynamic effects:
 *    - Head-to-window positive/negative pressure wave thump ("咚-呼!") scaled by (v_rel)^2, track spacing & tunnel factor
 *    - Side-by-side narrow-gap turbulent shear wake with non-periodic stochastic eddies + continuous audio-clock
 *      carriage-gap flutter (v_rel / L_car)
 *    - Tail-passing suction release wave ("噗-呼")
 *    - Always-active wet/dry crossfaded momentary cabin ear-pressure damping (zero filter-switch click!)
 *
 * Strictly zero heap allocation on the audio callback hot path.
 */
public final class TrainMeetingCoupler implements AudioBlockRenderer {

    private final AudioConfig config;
    private final PrismriverEngine hostEngine;
    private final PrismriverEngine oncomingEngine;

    @Override
    public void setEventSchedulingDelayNanos(long delayNanos) {
        hostEngine.setEventSchedulingDelayNanos(delayNanos);
        oncomingEngine.setEventSchedulingDelayNanos(delayNanos);
    }

    private final float[] hostL;
    private final float[] hostR;
    private final float[] oncL;
    private final float[] oncR;
    private final SoftLimiter masterLimiter;

    // 24 dB/oct continuous-state carbody/window sound-insulation filter for oncoming train exterior audio
    private final BiquadFilter wallLpL1 = new BiquadFilter();
    private final BiquadFilter wallLpR1 = new BiquadFilter();
    private final BiquadFilter wallLpL2 = new BiquadFilter();
    private final BiquadFilter wallLpR2 = new BiquadFilter();
    private final BiquadFilter wallBodyResL = new BiquadFilter();
    private final BiquadFilter wallBodyResR = new BiquadFilter();

    // Passing aerodynamic pressure wave & narrow-gap wake filters + stochastic turbulence
    private final NoiseGenerator noise = new NoiseGenerator(314159L);
    private final BiquadFilter pulseSubLp = new BiquadFilter();
    private final BiquadFilter pulseWhooshBp = new BiquadFilter();
    private final BiquadFilter wakeLowLp = new BiquadFilter();
    private final BiquadFilter wakeMidBp = new BiquadFilter();
    // Always-running fixed-cutoff lowpass filters for 100% click-free wet/dry cabin ear-pressure crossfade
    private final BiquadFilter earDipLpL = new BiquadFilter();
    private final BiquadFilter earDipLpR = new BiquadFilter();

    // Non-periodic 2-pole Ornstein-Uhlenbeck stochastic turbulence eddies (zero periodic LFO!)
    private float eddySlow1 = 0.0f, eddySlow2 = 0.0f;
    private float eddyFast1 = 0.0f, eddyFast2 = 0.0f;

    // Continuous audio-clock carriage-gap phase (NEVER snapped by 60 Hz UI updates -> zero crackle!)
    private float gapPhase = 0.0f;
    private float besideBlend = 0.0f;

    // Smooth per-sample pressure wave, wake, ear-pressure & gain/pan envelopes
    private float headPulseTarget = 0.0f;
    private float headPulseEnv = 0.0f;
    private float tailPulseTarget = 0.0f;
    private float tailPulseEnv = 0.0f;
    private float wakeEnv = 0.0f;
    private float earDipTarget = 0.0f;
    private float earDipEnv = 0.0f;
    private float activeFade = 0.0f;
    private float resetMuteFade = 1.0f;

    // Smoothly ramped per-sample stereo & transmission parameters (prevents block-edge zipper clicks)
    private float transGainSmooth = 0.0f;
    private float sidePanLSmooth = 0.707f;
    private float sidePanRSmooth = 0.707f;
    private float subPanLSmooth = 0.707f;
    private float subPanRSmooth = 0.707f;
    private float wallCutoffSmooth = 1150.0f;

    // Smooth audio-clock longitudinal crossing tracker (immune to 60 Hz Swing Timer jitter!)
    private float audioHeadRelX = 500.0f;
    private float prevAudioHeadRelX = 500.0f;
    private float prevAudioTailRelX = 900.0f;
    private boolean hasAudioRelInit = false;
    private int lastResetSeq = 0;

    // === Live Controls (written from UI/Game thread, lock-free volatile reads on audio thread) ===
    public volatile boolean enabled = false;
    public volatile float cabinInsulationCutoffHz = 1150.0f;   // 350..3500 Hz double-glazed wall transmission LPF
    public volatile float oncomingTransmissionGain = 0.86f;    // 0..1.5 exterior sound leakage through cabin wall
    public volatile float pressureWaveGain = 0.95f;            // 0..2.0 head/tail aerodynamic pressure wave
    public volatile float sidewallWakeGain = 0.85f;            // 0..2.0 narrow-gap turbulent roar
    public volatile float carGapFlutterDepth = 0.045f;          // 0..0.85 carriage-gap buffeting modulation
    public volatile float passingEarPressureDepth = 0.45f;     // 0..1.0 momentary cabin ear-pressure dip
    public volatile float stereoSideFocus = 0.78f;             // 0..1.0 left/right window localization

    // === Live Passing Geometry (published at 60 Hz from simulator / game world) ===
    public volatile float hostSpeedMps = 83.33f;
    public volatile float oncomingSpeedMps = 83.33f;
    /** Single atomic relative nose offset (oncomingHeadX - listenerX): >0 ahead, <=0 passed listener. */
    public volatile float oncomingHeadRelX = 500.0f;
    public volatile float oncomingLengthMeters = 400.0f;
    public volatile float trackSpacingMeters = 5.0f;           // center-to-center parallel track distance (4.2..12 m)
    public volatile float passingSideSign = -1.0f;             // -1 = left window (-Z), +1 = right window (+Z)
    public volatile float oncomingCarLengthMeters = 25.0f;
    public volatile EnvironmentType environmentType = EnvironmentType.VIADUCT;
    private volatile int resetSeq = 0;

    // === Live Telemetry (read by Studio GUI visualizer) ===
    public volatile String vizPhaseLabel = "等待交会";
    public volatile float vizPressurePulseLevel = 0.0f;
    public volatile float vizWakeLevel = 0.0f;
    public volatile float vizOncomingAudioLevel = 0.0f;
    public volatile float vizEarPressureLevel = 0.0f;
    public volatile float vizRelativeSpeedKmh = 0.0f;
    public volatile float vizCarGapHz = 0.0f;
    public volatile float vizCombinedDspMs = 0.0f;

    public TrainMeetingCoupler(PrismriverEngine hostEngine, PrismriverEngine oncomingEngine) {
        this.config = hostEngine.getConfig();
        this.hostEngine = hostEngine;
        this.oncomingEngine = oncomingEngine;
        this.hostL = new float[config.blockSamples];
        this.hostR = new float[config.blockSamples];
        this.oncL = new float[config.blockSamples];
        this.oncR = new float[config.blockSamples];
        float lim = hostEngine.getPreset() != null ? hostEngine.getPreset().tuning.limiterThreshold : 0.92f;
        this.masterLimiter = new SoftLimiter(lim);

        // Pre-configure fixed-cutoff ear-pressure damping filters so state stays continuous forever
        this.earDipLpL.configure(BiquadFilter.FilterType.LOWPASS, config.sampleRate, 1550.0f, 0.72f, 0.0f);
        this.earDipLpR.configure(BiquadFilter.FilterType.LOWPASS, config.sampleRate, 1550.0f, 0.72f, 0.0f);

        // Oncoming train must not double-render the shared ambient environment soundscape
        this.oncomingEngine.setSharedEnvironmentBedEnabled(false);
        this.oncomingEngine.setBusMuted(SourceBus.AMBIENT, true);
    }

    @Override
    public AudioConfig getConfig() { return config; }

    @Override
    public void recordOutputUnderrun() { hostEngine.recordOutputUnderrun(); }

    public PrismriverEngine getHostEngine() { return hostEngine; }
    public PrismriverEngine getOncomingEngine() { return oncomingEngine; }

    /** Requests a smooth, click-free crossing tracker reset (e.g. when replaying or auto-looping). */
    public void requestReset() {
        resetSeq++;
    }

    /**
     * Unified audio-thread block renderer (0 B heap allocation).
     * When {@code enabled == false} and crossfade has settled, delegates directly to {@code hostEngine.renderBlock}.
     */
    public void renderBlock(float[] interleavedStereoOut, int frames) {
        if (!enabled && activeFade <= 1.0e-4f) {
            activeFade = 0.0f;
            hostEngine.renderBlock(interleavedStereoOut, frames);
            vizPressurePulseLevel = 0.0f;
            vizWakeLevel = 0.0f;
            vizOncomingAudioLevel = 0.0f;
            vizEarPressureLevel = 0.0f;
            return;
        }

        long t0 = System.nanoTime();
        int n = Math.min(frames, config.blockSamples);
        float sr = config.sampleRate;
        float invSr = 1.0f / sr;
        float blockDur = n * invSr;

        // Handle explicit reset smoothly (NEVER hard-zero active audio envelopes!)
        int seq = resetSeq;
        if (seq != lastResetSeq) {
            lastResetSeq = seq;
            hasAudioRelInit = false;
            headPulseTarget = 0.0f;
            tailPulseTarget = 0.0f;
            earDipTarget = 0.0f;
            resetMuteFade = 0.0f; // smoothly fades oncoming audio back in over ~35 ms after reposition
            oncomingEngine.getExteriorLineSource().resetTransientState();
        }

        for (int i = 0; i < n; i++) {
            hostL[i] = 0.0f;
            hostR[i] = 0.0f;
            oncL[i] = 0.0f;
            oncR[i] = 0.0f;
        }

        // 1. Render host train (cabin / driver cab) in linear pre-limiter domain
        hostEngine.renderBlockAddLinear(hostL, hostR, n);

        // 2. Sync shared mode/gain/preset and render oncoming train (exterior at moving host listener)
        if (oncomingEngine.getPreset() != hostEngine.getPreset() && hostEngine.getPreset() != null) {
            oncomingEngine.setPreset(hostEngine.getPreset());
        }
        oncomingEngine.setOutputMode(hostEngine.getOutputMode());
        oncomingEngine.setDopplerMode(hostEngine.getDopplerMode());
        oncomingEngine.setMasterGain(hostEngine.getMasterGain());
        oncomingEngine.setBusMuted(SourceBus.AMBIENT, true);
        oncomingEngine.renderBlockAddLinear(oncL, oncR, n);

        // 3. Apply smooth double-glazed carbody sound insulation to oncoming train exterior audio
        EnvironmentType env = environmentType != null ? environmentType : EnvironmentType.VIADUCT;
        float tunnelBoost = (env == EnvironmentType.TUNNEL) ? 1.75f
                : (env == EnvironmentType.NOISE_BARRIER ? 1.18f : 1.0f);
        float targetWallCut = FastMath.clamp(cabinInsulationCutoffHz, 300.0f, 4500.0f);
        if (env == EnvironmentType.TUNNEL) {
            targetWallCut = Math.min(3500.0f, targetWallCut * 1.15f);
        }
        float cutAlpha = 1.0f - (float) Math.exp(-blockDur / 0.035f);
        wallCutoffSmooth += (targetWallCut - wallCutoffSmooth) * cutAlpha;

        wallLpL1.configure(BiquadFilter.FilterType.LOWPASS, sr, wallCutoffSmooth, 0.707f, 0.0f);
        wallLpR1.configure(BiquadFilter.FilterType.LOWPASS, sr, wallCutoffSmooth, 0.707f, 0.0f);
        wallLpL2.configure(BiquadFilter.FilterType.LOWPASS, sr, wallCutoffSmooth * 1.18f, 0.707f, 0.0f);
        wallLpR2.configure(BiquadFilter.FilterType.LOWPASS, sr, wallCutoffSmooth * 1.18f, 0.707f, 0.0f);
        wallBodyResL.configure(BiquadFilter.FilterType.PEAKING, sr, 175.0f, 1.4f, 3.2f);
        wallBodyResR.configure(BiquadFilter.FilterType.PEAKING, sr, 175.0f, 1.4f, 3.2f);

        wallLpL1.processBlockInPlace(oncL, n);
        wallLpR1.processBlockInPlace(oncR, n);
        wallLpL2.processBlockInPlace(oncL, n);
        wallLpR2.processBlockInPlace(oncR, n);
        wallBodyResL.processBlockInPlace(oncL, n);
        wallBodyResR.processBlockInPlace(oncR, n);

        float spacing = FastMath.clamp(trackSpacingMeters, 3.8f, 16.0f);
        float spacingFactor = (float) Math.pow(5.0f / spacing, 1.30);
        float targetTransGain = FastMath.clamp(oncomingTransmissionGain, 0.0f, 1.5f)
                * (0.65f + 0.35f * Math.min(1.4f, spacingFactor))
                * (env == EnvironmentType.TUNNEL ? 1.32f : 1.0f);

        // Directional side-window bias targets
        float sideSign = passingSideSign < 0.0f ? -1.0f : 1.0f;
        float focus = FastMath.clamp(stereoSideFocus, 0.0f, 1.0f);
        float sideAngle = (sideSign * focus * 0.72f + 1.0f) * 0.25f * FastMath.PI;
        float targetSidePanL = (float) Math.cos(sideAngle);
        float targetSidePanR = (float) Math.sin(sideAngle);
        float subAngle = (sideSign * focus * 0.28f + 1.0f) * 0.25f * FastMath.PI;
        float targetSubPanL = (float) Math.cos(subAngle);
        float targetSubPanR = (float) Math.sin(subAngle);

        // 4. Audio-clock continuous longitudinal tracking (eliminates 60 Hz Swing Timer jitter & torn reads!)
        float vHost = Math.max(0.0f, hostSpeedMps);
        float vOnc = Math.max(0.0f, oncomingSpeedMps);
        float vRel = vHost + vOnc;
        float vRelKmh = vRel * 3.6f;
        vizRelativeSpeedKmh = vRelKmh;

        float simHeadRel = oncomingHeadRelX;
        float oncLen = Math.max(25.0f, oncomingLengthMeters);

        if (!hasAudioRelInit) {
            audioHeadRelX = simHeadRel;
            prevAudioHeadRelX = simHeadRel;
            prevAudioTailRelX = simHeadRel + oncLen;
            hasAudioRelInit = true;
        } else {
            // Advance strictly on rock-steady 48 kHz audio clock
            audioHeadRelX -= vRel * blockDur;
            float err = simHeadRel - audioHeadRelX;
            if (Math.abs(err) > 40.0f) {
                // Large explicit jump / loop wrap -> resync quietly without firing false crossing pulse
                audioHeadRelX = simHeadRel;
                prevAudioHeadRelX = simHeadRel;
                prevAudioTailRelX = simHeadRel + oncLen;
                headPulseTarget = 0.0f;
                tailPulseTarget = 0.0f;
                resetMuteFade = 0.0f;
            } else {
                // Gentle phase-locked drift correction (zero sudden jumps!)
                audioHeadRelX += err * 0.12f;
            }
        }

        float headDelta = audioHeadRelX;
        float tailDelta = audioHeadRelX + oncLen;

        // Relative speed scaling: practically zero pressure boom below ~80 km/h closing speed
        float speedExc = FastMath.clamp((vRel - 22.0f) / 145.0f, 0.0f, 1.85f);
        float aeroDynScale = speedExc * speedExc * spacingFactor * tunnelBoost;

        if (aeroDynScale > 0.004f) {
            boolean headCrossed = (prevAudioHeadRelX > 0.0f && headDelta <= 0.0f)
                    || (prevAudioHeadRelX < 0.0f && headDelta >= 0.0f);
            boolean tailCrossed = (prevAudioTailRelX > 0.0f && tailDelta <= 0.0f)
                    || (prevAudioTailRelX < 0.0f && tailDelta >= 0.0f);

            if (headCrossed) {
                float pGain = FastMath.clamp(pressureWaveGain, 0.0f, 2.0f);
                float strength = Math.min(1.25f, 0.58f * aeroDynScale * pGain);
                headPulseTarget = Math.min(1.35f, headPulseTarget + strength);

                // Smooth momentary cabin ear-pressure target (applied via click-free wet/dry crossfade)
                float earDepth = FastMath.clamp(passingEarPressureDepth, 0.0f, 1.0f);
                float earStrength = FastMath.clamp((vRelKmh - 260.0f) / 480.0f, 0.0f, 1.0f)
                        * (env == EnvironmentType.TUNNEL ? 1.35f : 0.72f) * spacingFactor * earDepth;
                earDipTarget = Math.max(earDipTarget, Math.min(0.82f, earStrength));
            }
            if (tailCrossed) {
                float pGain = FastMath.clamp(pressureWaveGain, 0.0f, 2.0f);
                float strength = Math.min(0.90f, 0.38f * aeroDynScale * pGain);
                tailPulseTarget = Math.min(1.00f, tailPulseTarget + strength);
            }
        }
        prevAudioHeadRelX = headDelta;
        prevAudioTailRelX = tailDelta;

        // Overlap proximity for side-by-side narrow-gap turbulent shear wake
        boolean besideWindow = (headDelta <= 0.0f && tailDelta >= 0.0f);
        float targetBeside = besideWindow ? 1.0f : 0.0f;
        // Let the shear layer build continuously and disperse farther behind
        // the train. The propagating wheel/rail field is rendered independently.
        float separation = besideWindow ? 0 : Math.min(Math.abs(headDelta), Math.abs(tailDelta));
        float wakeLength = spacing * (headDelta > 0 ? 4 : 8) + vRel * (headDelta > 0 ? .07f : .15f);
        float targetWake = (float) Math.exp(-separation / wakeLength);
        float wakeStrength = Math.min(1.35f, targetWake * FastMath.clamp(sidewallWakeGain, 0.0f, 2.0f)
                * FastMath.clamp(vRel / 155.0f, 0.0f, 1.6f)
                * FastMath.clamp(vRel / 155.0f, 0.0f, 1.6f)
                * spacingFactor * (env == EnvironmentType.TUNNEL ? 1.55f : 1.0f));

        // Update GUI phase telemetry
        if (headPulseEnv > 0.14f) {
            vizPhaseLabel = "头车交会冲击波!";
        } else if (tailPulseEnv > 0.10f) {
            vizPhaseLabel = "尾车抽吸离去";
        } else if (besideWindow) {
            vizPhaseLabel = "车身高速并行交会";
        } else if (headDelta > 0.0f && headDelta < 450.0f) {
            vizPhaseLabel = "对向来车接近中";
        } else if (tailDelta < 0.0f && tailDelta > -450.0f) {
            vizPhaseLabel = "对向车尾驶离";
        } else {
            vizPhaseLabel = "等待下一次交会";
        }

        // Carriage-gap aerodynamic buffeting frequency f_gap = v_rel / L_car (integrated continuously!)
        float carLen = Math.max(12.0f, oncomingCarLengthMeters);
        float gapHz = vRel / carLen;
        vizCarGapHz = besideWindow ? gapHz : 0.0f;
        float flutterDepth = FastMath.clamp(carGapFlutterDepth, 0.0f, 0.85f);
        float dPhase = gapHz * invSr;

        // Configure continuous-state aerodynamic passing filters
        pulseSubLp.configure(BiquadFilter.FilterType.LOWPASS, sr, 95.0f, 0.85f, 0.0f);
        pulseWhooshBp.configure(BiquadFilter.FilterType.BANDPASS, sr, 340.0f, 0.72f, 0.0f);
        float wakeLowCut = FastMath.clamp(160.0f + vRel * 0.9f, 150.0f, 420.0f);
        float wakeMidCut = FastMath.clamp(480.0f + vRel * 2.2f, 450.0f, 1150.0f);
        wakeLowLp.configure(BiquadFilter.FilterType.LOWPASS, sr, wakeLowCut, 0.70f, 0.0f);
        wakeMidBp.configure(BiquadFilter.FilterType.BANDPASS, sr, wakeMidCut, 0.85f, 0.0f);

        // Per-sample smooth filter/envelope coefficients
        float targetActive = enabled ? 1.0f : 0.0f;
        float activeSampleAlpha = 1.0f - (float) Math.exp(-invSr / 0.045f);
        float resetFadeAlpha = 1.0f - (float) Math.exp(-invSr / 0.032f);
        float paramSampleAlpha = 1.0f - (float) Math.exp(-invSr / 0.025f);
        float besideFollow = 1.0f - (float) Math.exp(-invSr / 0.030f);
        float headDecay = (float) Math.exp(-invSr / 0.135f);
        float headFollow = 1.0f - (float) Math.exp(-invSr / 0.018f);
        float tailDecay = (float) Math.exp(-invSr / 0.165f);
        float tailFollow = 1.0f - (float) Math.exp(-invSr / 0.026f);
        float wakeFollow = 1.0f - (float) Math.exp(-invSr / 0.034f);
        float earDecay = (float) Math.exp(-invSr / 0.34f);
        float earFollow = 1.0f - (float) Math.exp(-invSr / 0.028f);
        float eddySlowA = 1.0f - (float) Math.exp(-invSr / 0.11f);
        float eddyFastA = 1.0f - (float) Math.exp(-invSr / 0.022f);

        float oncPk = 0.0f;
        for (int i = 0; i < n; i++) {
            // Smooth per-sample master fades & pan/gain tracking (zero block-edge zipper clicks!)
            activeFade += (targetActive - activeFade) * activeSampleAlpha;
            resetMuteFade += (1.0f - resetMuteFade) * resetFadeAlpha;
            transGainSmooth += (targetTransGain - transGainSmooth) * paramSampleAlpha;
            sidePanLSmooth += (targetSidePanL - sidePanLSmooth) * paramSampleAlpha;
            sidePanRSmooth += (targetSidePanR - sidePanRSmooth) * paramSampleAlpha;
            subPanLSmooth += (targetSubPanL - subPanLSmooth) * paramSampleAlpha;
            subPanRSmooth += (targetSubPanR - subPanRSmooth) * paramSampleAlpha;
            besideBlend += (targetBeside - besideBlend) * besideFollow;

            // Mix filtered oncoming train exterior audio with smooth per-sample fade & panning
            float oncGain = transGainSmooth * activeFade * resetMuteFade;
            float mono = 0.5f * (oncL[i] + oncR[i]);
            float ol = FastMath.lerp(oncL[i], mono * sidePanLSmooth * 1.35f, 0.45f * focus) * oncGain;
            float or_ = FastMath.lerp(oncR[i], mono * sidePanRSmooth * 1.35f, 0.45f * focus) * oncGain;
            float aOnc = Math.max(Math.abs(ol), Math.abs(or_));
            if (aOnc > oncPk) oncPk = aOnc;

            // Smooth aerodynamic passing envelopes
            headPulseTarget *= headDecay;
            headPulseEnv += (headPulseTarget - headPulseEnv) * headFollow;
            tailPulseTarget *= tailDecay;
            tailPulseEnv += (tailPulseTarget - tailPulseEnv) * tailFollow;
            wakeEnv += (wakeStrength - wakeEnv) * wakeFollow;

            // Non-periodic 2-pole Ornstein-Uhlenbeck stochastic turbulence eddies
            float r1 = noise.nextWhite();
            eddySlow1 += (r1 - eddySlow1) * eddySlowA;
            eddySlow2 += (eddySlow1 - eddySlow2) * eddySlowA;
            float r2 = noise.nextWhite();
            eddyFast1 += (r2 - eddyFast1) * eddyFastA;
            eddyFast2 += (eddyFast1 - eddyFast2) * eddyFastA;

            // Advance carriage-gap phase strictly continuously on 48 kHz audio clock
            gapPhase += dPhase;
            if (gapPhase >= 1.0f) gapPhase -= 1.0f;

            float brown = noise.nextBrown();
            float pink = noise.nextPink();

            float pulseTotal = (headPulseEnv + tailPulseEnv) * activeFade;
            float subThump = pulseSubLp.processSample(brown * 1.85f + pink * 0.25f) * pulseTotal * 0.21f;
            float airWhoosh = pulseWhooshBp.processSample(pink * 1.15f + brown * 0.45f) * pulseTotal * 0.29f;

            float gapMod = 1.0f;
            if (besideBlend > 1.0e-4f && flutterDepth > 0.005f) {
                float s1 = FastMath.sinTurns(gapPhase);
                float s2 = FastMath.sinTurns(gapPhase * 2.0f);
                float jitter = 1.0f + FastMath.clamp(eddySlow2 * 1.4f, -0.35f, 0.35f);
                gapMod = 1.0f + flutterDepth * besideBlend * jitter * (0.65f * s1 + 0.35f * s2);
            }
            float eddyMod = 1.0f + FastMath.clamp(eddySlow2 * 1.8f + eddyFast2 * 1.2f, -0.38f, 0.42f);
            float wEnv = wakeEnv * activeFade * gapMod * eddyMod;
            float wakeLow = wakeLowLp.processSample(brown * 1.1f + pink * 0.65f) * wEnv * 0.10f;
            float wakeMid = wakeMidBp.processSample(pink * 0.95f) * wEnv * 0.135f;

            float sideSignal = airWhoosh + wakeLow * 0.55f + wakeMid;
            float cabinBodySignal = subThump + wakeLow * 0.45f;

            float sumL = hostL[i] + ol + cabinBodySignal * subPanLSmooth + sideSignal * sidePanLSmooth;
            float sumR = hostR[i] + or_ + cabinBodySignal * subPanRSmooth + sideSignal * sidePanRSmooth;

            // Always-running wet/dry ear-pressure lowpass crossfade (100% click-free!)
            earDipTarget *= earDecay;
            earDipEnv += (earDipTarget - earDipEnv) * earFollow;
            float lpL = earDipLpL.processSample(sumL);
            float lpR = earDipLpR.processSample(sumR);
            float earWet = FastMath.clamp(earDipEnv * activeFade, 0.0f, 0.85f);
            float outL = sumL + (lpL - sumL) * earWet;
            float outR = sumR + (lpR - sumR) * earWet;

            interleavedStereoOut[i * 2] = masterLimiter.processSample(outL);
            interleavedStereoOut[i * 2 + 1] = masterLimiter.processSample(outR);
        }

        // Flush denormals across continuous states
        headPulseTarget = FastMath.flushDenormal(headPulseTarget);
        headPulseEnv = FastMath.flushDenormal(headPulseEnv);
        tailPulseTarget = FastMath.flushDenormal(tailPulseTarget);
        tailPulseEnv = FastMath.flushDenormal(tailPulseEnv);
        wakeEnv = FastMath.flushDenormal(wakeEnv);
        earDipTarget = FastMath.flushDenormal(earDipTarget);
        earDipEnv = FastMath.flushDenormal(earDipEnv);
        besideBlend = FastMath.flushDenormal(besideBlend);
        if (!enabled && activeFade < 1.0e-4f) activeFade = 0.0f;
        pulseSubLp.flushState();
        pulseWhooshBp.flushState();
        wakeLowLp.flushState();
        wakeMidBp.flushState();
        earDipLpL.flushState();
        earDipLpR.flushState();

        // Feed combined stereo output to host FFT tap
        hostEngine.pushFftTapInterleaved(interleavedStereoOut, n);

        // Update telemetry
        vizPressurePulseLevel = FastMath.clamp(headPulseEnv + tailPulseEnv, 0.0f, 1.0f);
        vizWakeLevel = FastMath.clamp(wakeEnv, 0.0f, 1.0f);
        vizOncomingAudioLevel = FastMath.clamp(oncPk * 2.2f, 0.0f, 1.0f);
        vizEarPressureLevel = FastMath.clamp(earDipEnv, 0.0f, 1.0f);
        vizCombinedDspMs = (System.nanoTime() - t0) / 1_000_000.0f;
    }
}
