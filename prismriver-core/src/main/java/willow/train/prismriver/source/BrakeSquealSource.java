package willow.train.prismriver.source;

import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.ModalResonatorBank;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.profile.BrakeAcousticProfile;

/** Bounded intermittent friction-induced tones and irregular low-speed structural groan. */
public final class BrakeSquealSource {
    private final NoiseGenerator random;
    private final ModalResonatorBank groan = new ModalResonatorBank(2);
    private final int sampleRate;
    private final float attack, release;
    private float hazard, threshold = -1, remaining, phase, envelope, frequency, groanHazard, groanThreshold = -1;
    public BrakeSquealSource(int sampleRate, long seed) {
        this.sampleRate = sampleRate; random = new NoiseGenerator(seed);
        attack = 1 - (float) Math.exp(-1.0 / (sampleRate * .06));
        release = 1 - (float) Math.exp(-1.0 / (sampleRate * .10));
        groan.addMode(sampleRate, 83, .09f, .6f); groan.addMode(sampleRate, 137, .05f, .4f);
    }
    public void reset(long seed) {
        random.reset(seed); groan.reset(); hazard = 0; threshold = -1; remaining = phase = envelope = groanHazard = 0; groanThreshold = -1;
    }
    private float uniform() { return Math.max(1.0e-6f, (random.nextWhite() + 1) * .5f); }
    public float process(BrakeAcousticProfile p, float load, float speed) {
        if (p == null || p.type == BrakeAcousticProfile.Type.NONE) { load = 0; }
        boolean allowed = load > .05f && speed > .55f && speed < 6.0f;
        if (threshold < 0) threshold = (float) -Math.log(uniform());
        if (allowed && remaining <= 0) {
            float rate = Float.isFinite(p.squealRatePerSecond) ? Math.max(0, Math.min(10, p.squealRatePerSecond)) : 0;
            hazard += rate * load / sampleRate;
            if (hazard >= threshold) {
                hazard = 0; threshold = (float) -Math.log(uniform());
                remaining = .3f + uniform() * .9f;
                float choice = uniform(); frequency = choice < .55f ? 1700 : choice < .9f ? 3200 : 6300;
                frequency = Math.min(frequency, sampleRate * .43f);
            }
        }
        boolean sounding = allowed && remaining > 0;
        if (remaining > 0) remaining = Math.max(0, remaining - 1.0f / sampleRate);
        float desired = sounding && Float.isFinite(p.squealGain) ? Math.min(1, load) * Math.max(0, Math.min(1, p.squealGain)) : 0;
        envelope += (desired - envelope) * (desired > envelope ? attack : release);
        phase += frequency / sampleRate; if (phase >= 1) phase -= 1;
        float tone = FastMath.sinTurnsUnit(phase) * envelope;
        float pulse = 0;
        if (p != null && load > .05f && speed > .1f && speed < 1.3f) {
            if (groanThreshold < 0) groanThreshold = (float) -Math.log(uniform());
            groanHazard += (1.5f + 5 * load) / sampleRate;
            if (groanHazard > groanThreshold) { groanHazard = 0; groanThreshold = -1; pulse = load * .4f; }
        }
        float low = groan.process(pulse);
        return tone + low * (p == null || !Float.isFinite(p.groanGain) ? 0 : Math.max(0, Math.min(1, p.groanGain)));
    }
    public boolean active() { return envelope > 1.0e-6f || remaining > 0; }
}
