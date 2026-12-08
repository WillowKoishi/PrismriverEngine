package willow.train.prismriver.source;

import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.profile.BrakeAcousticProfile;

/** Continuous broadband friction, independent of motor traction and actuator state. */
public final class BrakeFrictionSource {
    private final NoiseGenerator noise;
    private final BiquadFilter low = new BiquadFilter(), high = new BiquadFilter();
    private final float alpha;
    private float gain, target;

    public BrakeFrictionSource(int sampleRate, long seed) {
        noise = new NoiseGenerator(seed);
        alpha = 1.0f - (float) Math.exp(-1.0 / (sampleRate * .040));
    }
    public void reset(long seed) { noise.reset(seed); low.resetState(); high.resetState(); gain = target = 0; }
    public void prepare(BrakeAcousticProfile p, float normalizedPower, float wheelSpeedMps, int sampleRate) {
        if (p == null || p.type == BrakeAcousticProfile.Type.NONE) { target = 0; return; }
        boolean disc = p.type == BrakeAcousticProfile.Type.DISC;
        float center = disc ? 1850 : p.type == BrakeAcousticProfile.Type.TREAD_CAST_IRON ? 650 : 1050;
        low.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, center * .34f, .75f, 0);
        high.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, center, .8f, 0);
        float speedFade = Math.min(1, Math.max(0, wheelSpeedMps / .7f));
        float frictionGain = Float.isFinite(p.frictionGain) ? Math.max(0, Math.min(1, p.frictionGain)) : 0;
        target = Math.min(1, (float) Math.sqrt(Math.max(0, normalizedPower))) * speedFade * frictionGain;
    }
    public float process() {
        gain += (target - gain) * alpha;
        if (gain < 1.0e-7f && target == 0) { gain = 0; return 0; }
        float w = noise.nextWhite();
        return (low.processSample(w) * .48f + high.processSample(w) * .65f) * gain;
    }
    public boolean active() { return gain > 1.0e-6f || target > 0; }
}
