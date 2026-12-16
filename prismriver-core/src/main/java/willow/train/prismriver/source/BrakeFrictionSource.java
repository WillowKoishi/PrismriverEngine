package willow.train.prismriver.source;

import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.profile.BrakeAcousticProfile;

/** Continuous broadband friction, independent of motor traction and actuator state. */
public final class BrakeFrictionSource {
    private final NoiseGenerator noise;
    private final BiquadFilter low = new BiquadFilter(), high = new BiquadFilter();
    private final float alpha;
    private float gain, target, phase, rotation, texture, edge;

    public BrakeFrictionSource(int sampleRate, long seed) {
        noise = new NoiseGenerator(seed);
        alpha = 1.0f - (float) Math.exp(-1.0 / (sampleRate * .040));
    }
    public void reset(long seed) { noise.reset(seed); low.resetState(); high.resetState(); gain = target = texture = 0; phase = (seed & 127) / 128f; }
    // Shared by disc rubbing and squeal. Use tread speed, so disc radius
    // affects the resonances but never moves the 1 km/h fade point.
    static float discStopGain(float wheelSpeedMps) {
        final float fadeMps = 1f / 3.6f;
        float u = FastMath.clamp(wheelSpeedMps / fadeMps, 0, 1);
        return u * u * (3 - 2 * u);
    }

    public void prepare(BrakeAcousticProfile p, float normalizedPower, float wheelSpeedMps, int sampleRate) {
        if (p == null || p.type == BrakeAcousticProfile.Type.NONE) { target = 0; return; }
        boolean disc = p.type == BrakeAcousticProfile.Type.DISC;
        float center = disc ? 1850 : p.type == BrakeAcousticProfile.Type.TREAD_CAST_IRON ? 650 : 1050;
        float travel = FastMath.clamp(wheelSpeedMps / 24, 0, 1);
        center *= .56f + .54f * travel;
        edge = .22f + .43f * travel;
        float radius = Float.isFinite(p.wheelRadiusM) ? Math.max(.05f, p.wheelRadiusM) : .43f;
        rotation = Math.min(.4f, wheelSpeedMps / (2 * FastMath.PI * radius * sampleRate));
        low.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, center * .34f, 1.1f, 0);
        high.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, center, .8f, 0);
        float speedFade = disc ? discStopGain(wheelSpeedMps) : FastMath.clamp(wheelSpeedMps / .7f, 0, 1);
        float frictionGain = Float.isFinite(p.frictionGain) ? Math.max(0, Math.min(1, p.frictionGain)) : 0;
        target = Math.min(1, (float) Math.sqrt(Math.max(0, normalizedPower))) * speedFade * frictionGain;
    }
    public float process() {
        gain += (target - gain) * alpha;
        if (gain < 1.0e-7f && target == 0) { gain = 0; return 0; }
        float w = noise.nextWhite();
        // A slow change in contact pressure rides on a wheel-synchronous rubbing texture.
        phase += rotation;
        if (phase >= 1) phase -= 1;
        texture += .0025f * (w - texture);
        float rub = 1 + .13f * FastMath.sinTurnsUnit(phase) + FastMath.clamp(3 * texture, -.23f, .23f);
        return (low.processSample(noise.nextPink() + .58f * w) * .88f
                + high.processSample(w) * edge) * gain * rub;
    }
    public boolean active() { return gain > 1.0e-6f || target > 0; }
}
