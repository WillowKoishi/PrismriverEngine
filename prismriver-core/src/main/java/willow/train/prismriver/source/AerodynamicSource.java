package willow.train.prismriver.source;

import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.profile.AerodynamicAcousticProfile;

/**
 * Strictly parametric aerodynamic noise synthesizer (Section 5).
 * NEVER inspects Minecraft mesh or block geometry; driven purely by relative airflow velocity
 * and configurable AerodynamicAcousticProfile parameters (carbody, bogie, optional roof equipment).
 * Uses multi-scale aperiodic stochastic turbulence (filtered Ornstein-Uhlenbeck random walks)
 * with independent band dynamics and subtle spectral breathing — zero periodic LFO regularity.
 */
public final class AerodynamicSource {

    private final NoiseGenerator noise;
    private final NoiseGenerator eddyNoise;
    private final BiquadFilter lowFilter = new BiquadFilter();
    private final BiquadFilter midFilter = new BiquadFilter();
    private final BiquadFilter highFilter = new BiquadFilter();
    private final BiquadFilter vortexFilter = new BiquadFilter();

    // Multi-scale aperiodic stochastic turbulence states (2-pole smoothed random walks)
    private float slowEddy1 = 0.0f, slowEddy2 = 0.0f;
    private float midEddy1 = 0.0f, midEddy2 = 0.0f;
    private float highEddy1 = 0.0f, highEddy2 = 0.0f;
    private float cutoffDrift1 = 0.0f, cutoffDrift2 = 0.0f;

    public enum Region { BODY, CAVITY, GAP, NOSE, WAKE, ROOF }
    private final Region region;

    public AerodynamicSource(long seed) { this(seed, Region.BODY); }

    public AerodynamicSource(long seed, Region region) {
        this.region = region;
        this.noise = new NoiseGenerator(seed ^ 0x3D9184F1L);
        this.eddyNoise = new NoiseGenerator(seed ^ 0x6B47E219L);
    }

    public void renderBlock(AerodynamicAcousticProfile profile, float relativeAirSpeedMps,
                            float[] outBuffer, int frames, float sampleRate, boolean addToBuffer) {
        if (!addToBuffer) {
            for (int i = 0; i < frames; i++) outBuffer[i] = 0.0f;
        }
        if (profile == null || relativeAirSpeedMps < 0.25f) return;

        // Spec Section 5.2: amplitude = K * pow(vRelative / referenceVelocity, exponent)
        float normV = relativeAirSpeedMps / Math.max(1.0f, profile.referenceVelocityMps);
        float amp = profile.noiseCoefficient * (float) Math.pow(normV, profile.velocityExponent);
        amp = FastMath.clamp(amp, 0.0f, 1.8f);
        if (amp < 1.0e-5f) return;

        float blockDur = frames / sampleRate;
        float speedShift = FastMath.clamp(normV, 0.15f, 1.6f);
        float turbScale = FastMath.clamp(profile.turbulenceScale, 0.0f, 1.5f);

        // Update block-rate stochastic spectral breathing (aperiodic filter center drift)
        float driftAlpha = 1.0f - (float) Math.exp(-blockDur / (0.65f / (0.4f + 0.6f * speedShift)));
        cutoffDrift1 += (eddyNoise.nextWhite() * 1.4f - cutoffDrift1) * driftAlpha;
        cutoffDrift2 += (cutoffDrift1 - cutoffDrift2) * driftAlpha;
        float spectralDrift = FastMath.clamp(cutoffDrift2 * (0.12f + 0.14f * turbScale), -0.22f, 0.22f);

        // Band centers shift upward gradually with airspeed + organic stochastic breathing
        float lowHz = FastMath.clamp((95.0f + 90.0f * speedShift) * (1.0f + spectralDrift * 0.5f), 65.0f, 300.0f);
        float midHz = FastMath.clamp((380.0f + 520.0f * speedShift) * (1.0f + spectralDrift), 260.0f, 1650.0f);
        float highHz = FastMath.clamp((1600.0f + 2200.0f * speedShift) * (1.0f - spectralDrift * 0.7f), 1100.0f, 6200.0f);

        // Broad region-dependent shapes. A Strouhal component moves with flow speed.
        Region shape = profile.vortexStrouhalFactor > 0 ? Region.ROOF : region;
        switch (shape) {
            case ROOF -> { midHz = 190 + 320 * speedShift; highHz = 1200 + 1550 * speedShift; }
            case NOSE -> { midHz *= 1.12f; highHz *= .91f; }
            case WAKE -> { lowHz *= 0.72f; midHz *= 0.62f; highHz *= 0.65f; }
            case GAP -> { midHz *= 1.35f; highHz *= 0.74f; }
            case CAVITY -> { midHz *= 0.66f; highHz *= 0.58f; }
            default -> { }
        }
        lowFilter.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, lowHz, 0.68f, 0.0f);
        midFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, midHz, 0.78f, 0.0f);
        highFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, highHz, 0.85f, 0.0f);

        float vortexGain = FastMath.clamp(profile.vortexGain, 0, 1)
                * FastMath.clamp((relativeAirSpeedMps - 20) / 12, 0, 1);
        boolean hasVortex = profile.vortexStrouhalFactor > 0.1f && vortexGain > 0;
        if (hasVortex) {
            float vortexHz = FastMath.clamp(relativeAirSpeedMps * profile.vortexStrouhalFactor * (1.0f + spectralDrift * 0.18f), 180.0f, 4500.0f);
            vortexFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, vortexHz, 5.2f, 0.0f);
        }

        // Per-sample 2-pole stochastic eddy filter coefficients (completely non-periodic!)
        float invSr = 1.0f / sampleRate;
        float slowCutHz = 0.45f + 0.75f * speedShift;
        float midCutHz = 2.0f + 3.8f * speedShift;
        float highCutHz = 3.2f + 5.5f * speedShift;
        float aSlow = FastMath.clamp(FastMath.TWO_PI * slowCutHz * invSr, 1.0e-5f, 0.15f);
        float aMid = FastMath.clamp(FastMath.TWO_PI * midCutHz * invSr, 1.0e-5f, 0.25f);
        float aHigh = FastMath.clamp(FastMath.TWO_PI * highCutHz * invSr, 1.0e-5f, 0.30f);

        // Compensation scale so 2-pole filtered white noise stays around RMS ~ 0.35 regardless of cutoff
        float gSlow = (float) Math.sqrt(1.0f / Math.max(1.0e-5f, aSlow)) * 0.42f;
        float gMid = (float) Math.sqrt(1.0f / Math.max(1.0e-5f, aMid)) * 0.38f;
        float gHigh = (float) Math.sqrt(1.0f / Math.max(1.0e-5f, aHigh)) * 0.36f;

        float turbDepth = FastMath.clamp(turbScale * 0.42f, 0.0f, 0.55f);
        float lg = profile.lowBandGain * (shape == Region.NOSE ? 0.45f : 0.84f);
        float mg = profile.midBandGain;
        float hg = profile.highBandGain * (float) Math.pow(2.0, profile.spectralSlope);

        float s1 = slowEddy1, s2 = slowEddy2;
        float m1 = midEddy1, m2 = midEddy2;
        float h1 = highEddy1, h2 = highEddy2;

        for (int i = 0; i < frames; i++) {
            // Update 3 uncorrelated aperiodic turbulent eddies
            s1 += (eddyNoise.nextWhite() * gSlow - s1) * aSlow;
            s2 += (s1 - s2) * aSlow;
            m1 += (eddyNoise.nextWhite() * gMid - m1) * aMid;
            m2 += (m1 - m2) * aMid;
            h1 += (eddyNoise.nextWhite() * gHigh - h1) * aHigh;
            h2 += (h1 - h2) * aHigh;

            float macroMod = FastMath.clamp(1.0f + turbDepth * (0.65f * s2 + 0.35f * m2), 0.35f, 1.85f);
            float lowMod = FastMath.clamp(1.0f + turbDepth * 0.85f * m2, 0.40f, 1.80f);
            float highMod = FastMath.clamp(1.0f + turbDepth * 0.70f * h2, 0.45f, 1.75f);

            float br = noise.nextBrown();
            float pk = noise.nextPink();
            float wh = noise.nextWhite();

            float sample = lowFilter.processSample(br) * lg * lowMod
                    + midFilter.processSample(0.85f * pk + 0.45f * wh) * mg
                    + highFilter.processSample(wh) * hg * highMod;
            if (hasVortex) {
                sample += vortexFilter.processSample(wh) * vortexGain * highMod;
            }
            outBuffer[i] += sample * amp * macroMod;
        }

        slowEddy1 = FastMath.flushDenormal(s1);
        slowEddy2 = FastMath.flushDenormal(s2);
        midEddy1 = FastMath.flushDenormal(m1);
        midEddy2 = FastMath.flushDenormal(m2);
        highEddy1 = FastMath.flushDenormal(h1);
        highEddy2 = FastMath.flushDenormal(h2);
        cutoffDrift1 = FastMath.flushDenormal(cutoffDrift1);
        cutoffDrift2 = FastMath.flushDenormal(cutoffDrift2);
        lowFilter.flushState();
        midFilter.flushState();
        highFilter.flushState();
        if (hasVortex) vortexFilter.flushState();
    }
}
