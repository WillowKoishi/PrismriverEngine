package willow.train.prismriver.source;

import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.profile.WheelRailAcousticProfile;

/**
 * Parametric wheel-rail rolling, rail-joint contact, and curve wheel-flange squeal synthesizer (Section 4.3).
 */
public final class WheelRailSource {

    private final NoiseGenerator noise;
    private final RollingContact contact;
    private float contactPower;

    /** Normalized contact power of the last exterior block for the extended rail. */
    public float contactPower() { return contactPower; }

    // Four grain intervals between successive axles on the reference bogie.
    // Interpolate the same patch twice, even if the train is slowing down.
    private final float[] roughness = new float[8];
    private int patch;
    private float progress;
    private final BiquadFilter lowFilter = new BiquadFilter();
    private final BiquadFilter support = new BiquadFilter();
    private final BiquadFilter midFilter = new BiquadFilter();
    private final BiquadFilter highFilter = new BiquadFilter();
    private final BiquadFilter flangeScrapeFilter = new BiquadFilter();

    // Curve flange squeal inharmonic wheel-web modal oscillators + chaotic shimmer LFO
    private float flangePhase1 = 0.0f;
    private float flangePhase2 = 0.19f;
    private float flangePhase3 = 0.61f;
    private float flangeLfo1 = 0.0f;
    private float flangeLfo2 = 0.43f;
    private float smoothedFlange = 0.0f;

    public WheelRailSource(long seed) {
        this.noise = new NoiseGenerator(seed ^ 0x71E2C591L);
        contact = new RollingContact(new NoiseGenerator(seed ^ 0x639eb02aL));
        for (int i = 0; i < roughness.length; i++) roughness[i] = noise.nextWhite();
    }

    public void renderBlock(WheelRailAcousticProfile profile, float speedMps,
                            float[] outBuffer, int frames, float sampleRate) {
        renderBlock(profile, speedMps, 0.0f, outBuffer, frames, sampleRate);
    }

    public void renderBlock(WheelRailAcousticProfile profile, float speedMps, float curveFlangeIntensity,
                            float[] outBuffer, int frames, float sampleRate) {
        renderBlock(profile, speedMps, curveFlangeIntensity, outBuffer, frames, sampleRate, false);
    }

    public static float rollingAmplitude(WheelRailAcousticProfile profile, float speedMps) {
        float ratio = speedMps / Math.max(1.0f, profile.referenceVelocityMps);
        float amp = profile.masterGain * profile.roughnessLevel
                * (float) Math.pow(ratio, profile.velocityExponent);
        return FastMath.clamp(amp, 0.0f, 1.35f);
    }

    /** Exterior rails radiate separately along the fixed track in TrackRadiation. */
    public void renderBlock(WheelRailAcousticProfile profile, float speedMps, float curveFlangeIntensity,
                            float[] outBuffer, int frames, float sampleRate, boolean exterior) {
        for (int i = 0; i < frames; i++) outBuffer[i] = 0.0f;
        contactPower = 0;
        if (profile == null || speedMps < 0.15f) {
            smoothedFlange = 0.0f;
            return;
        }

        float amp = rollingAmplitude(profile, speedMps);

        float lowFreq = FastMath.clamp(85.0f + speedMps * 1.4f, 70.0f, 320.0f);
        lowFilter.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, lowFreq, 0.75f, 0.0f);
        if (!exterior) {
            float midFreq = FastMath.clamp(420.0f + speedMps * 4.55f, 350.0f, 1600.0f);
            float highFreq = FastMath.clamp(1150.0f + speedMps * 10.2f, 1500.0f, 5200.0f);
            midFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, midFreq, 1.35f, 0.0f);
            highFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, highFreq, 1.55f, 0.0f);
        }

        // Smooth curve flange squeal envelope (active above 1.2 m/s, fades smoothly)
        float speedWindow = FastMath.clamp((speedMps - 1.0f) / 6.0f, 0.0f, 1.0f);
        float targetFlange = FastMath.clamp(curveFlangeIntensity, 0.0f, 1.0f) * speedWindow * profile.flangeSquealGain;
        float flAlpha = 1.0f - (float) Math.exp(-(frames / sampleRate) / 0.06f);
        smoothedFlange += (targetFlange - smoothedFlange) * flAlpha;
        boolean hasFlange = smoothedFlange > 1.0e-4f;
        if (hasFlange) {
            flangeScrapeFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate,
                    FastMath.clamp(profile.flangeSquealFreq1Hz * 1.15f, 1500.0f, 6000.0f), 4.5f, 0.0f);
        }

        float invSr = 1.0f / sampleRate;
        float advance = Math.min(1, speedMps * invSr / .625f);
        float supportGain = 0;
        if (exterior) {
            contact.prepare(profile, speedMps, sampleRate);
            // Short, loaded sleeper region represented at the bogie. The fixed
            // low-frequency support response outlasts the brighter rolling band
            // at walking speed. Its excitation vanishes as contact motion stops.
            support.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 215, 1.45f, 0);
            float travel = speedMps / Math.max(1, profile.referenceVelocityMps);
            float corner = speedMps / 22;
            supportGain = 3.6f * profile.lowBandGain * profile.masterGain * profile.roughnessLevel
                    * (float) Math.sqrt(travel) / (1 + corner * corner)
                    * FastMath.clamp((speedMps - .15f) / .85f, 0, 1);
        }
        float lg = profile.lowBandGain * (exterior ? .62f : 1);
        float mg = profile.midBandGain;
        float hg = profile.highBandGain;
        float f1Base = profile.flangeSquealFreq1Hz;
        float f2Base = profile.flangeSquealFreq2Hz;
        float f3Base = profile.flangeSquealFreq3Hz;

        for (int i = 0; i < frames; i++) {
            float w, sample;
            if (exterior) {
                w = contact.force(noise);
                contactPower += w * w;
                sample = amp * (lowFilter.processSample(w) * lg + contact.pressure(w, mg, hg))
                        + support.processSample(w) * supportGain;
            } else {
                float p = noise.nextPink();
                w = noise.nextWhite();
                float lo = lowFilter.processSample(p) * lg;
                float mi = midFilter.processSample(0.75f * p + 0.85f * w) * mg;
                float hi = highFilter.processSample(w) * hg;
                progress += advance;
                if (progress >= 1) {
                    progress -= 1;
                    patch = (patch + 1) & 7;
                    roughness[patch] = noise.nextWhite();
                }
                float t = progress * progress * (3 - 2 * progress);
                float front = FastMath.lerp(roughness[(patch - 1) & 7], roughness[patch], t);
                float rear = FastMath.lerp(roughness[(patch - 5) & 7], roughness[(patch - 4) & 7], t);
                float grain = front + rear;
                sample = (lo + mi * (1 + .13f * grain) + hi * (1 + .23f * grain)) * amp;
            }

            if (hasFlange) {
                // Organic stick-slip flange squeal with dual-LFO pitch/amplitude instability
                flangeLfo1 += 5.7f * invSr;
                flangeLfo2 += 13.3f * invSr;
                if (flangeLfo1 >= 1.0f) flangeLfo1 -= 1.0f;
                if (flangeLfo2 >= 1.0f) flangeLfo2 -= 1.0f;
                float pitchWobble = 1.0f + 0.008f * FastMath.sinTurnsUnit(flangeLfo1)
                        + 0.004f * FastMath.sinTurnsUnit(flangeLfo2);
                float ampFlutter = 0.62f + 0.26f * FastMath.sinTurnsUnit(flangeLfo1)
                        + 0.16f * FastMath.sinTurnsUnit(flangeLfo2);

                flangePhase1 += f1Base * pitchWobble * invSr;
                flangePhase2 += f2Base * (2.0f - pitchWobble) * invSr;
                flangePhase3 += f3Base * pitchWobble * invSr;
                if (flangePhase1 >= 1.0f) flangePhase1 -= 1.0f;
                if (flangePhase2 >= 1.0f) flangePhase2 -= 1.0f;
                if (flangePhase3 >= 1.0f) flangePhase3 -= 1.0f;

                float modes = FastMath.sinTurnsUnit(flangePhase1) * 0.50f
                        + FastMath.sinTurnsUnit(flangePhase2) * 0.34f
                        + FastMath.sinTurnsUnit(flangePhase3) * 0.22f;
                float scrape = flangeScrapeFilter.processSample(w) * 0.55f;
                sample += (modes + scrape) * smoothedFlange * ampFlutter;
            }
            outBuffer[i] = sample;
        }
        // The surface samples have variance 1/3. Undo the grid-rate scaling
        // for the power renderer, which applies its own contact bandwidth.
        if (exterior && frames > 0) contactPower *= 3 / (frames * contact.step());
        lowFilter.flushState();
        if (exterior) support.flushState();
        midFilter.flushState();
        highFilter.flushState();
        if (hasFlange) flangeScrapeFilter.flushState();
    }
}
