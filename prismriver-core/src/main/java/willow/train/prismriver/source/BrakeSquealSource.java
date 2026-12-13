package willow.train.prismriver.source;

import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.ModalResonatorBank;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.profile.BrakeAcousticProfile;

/** Bounded intermittent friction-induced tones and irregular low-speed structural groan. */
public final class BrakeSquealSource {
    private final NoiseGenerator random;
    private final ModalResonatorBank groan = new ModalResonatorBank(2);
    private final BiquadFilter discFlex = new BiquadFilter(), discRing = new BiquadFilter();
    private final BiquadFilter scrape = new BiquadFilter();
    private final BiquadFilter upper = new BiquadFilter();
    private float discPhase, motion, instability, texture, susceptibility;
    private boolean ringing;
    private final int sampleRate;
    private final float attack, release;
    private float flutter, beat;
    private float hazard, threshold = -1, remaining, phase, envelope, frequency, groanHazard, groanThreshold = -1;
    public BrakeSquealSource(int sampleRate, long seed) {
        this.sampleRate = sampleRate; random = new NoiseGenerator(seed);
        attack = 1 - (float) Math.exp(-1.0 / (sampleRate * .06));
        release = 1 - (float) Math.exp(-1.0 / (sampleRate * .10));
        groan.addMode(sampleRate, 83, .09f, .6f); groan.addMode(sampleRate, 137, .05f, .4f);
        reset(seed);
    }
    public void reset(long seed) {
        random.reset(seed);
        groan.reset();
        beat = flutter = hazard = remaining = phase = envelope = groanHazard = 0;
        threshold = groanThreshold = -1;
        ringing = false;
        discPhase = uniform();
        motion = instability = texture = 0;
        susceptibility = .62f + .76f * uniform();
        float trim = .96f + .08f * uniform();
        discFlex.resetState();
        discRing.resetState();
        scrape.resetState();
        upper.resetState();
        // Broad structural bands informed by the Takami / Saga test stand
        // (DOI 10.1299/transjsme.16-00337). No measured CRH380A eigenfrequencies.
        discFlex.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 2140 * trim, 45, 0);
        discRing.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 3600 * trim, 12, 0);
        upper.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 4650 * trim, 19, 0);
        scrape.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 5100 * trim, 1.8f, 0);
    }
    private float uniform() { return Math.max(1.0e-6f, (random.nextWhite() + 1) * .5f); }
    // A disc can sustain noisy vibration over several revolutions. Damping recovers
    // on unloading. Pressure variation and local surface condition break up the ring.
    private float disc(BrakeAcousticProfile p, float load, float speed) {
        float radius = Float.isFinite(p.wheelRadiusM) ? Math.max(.05f, p.wheelRadiusM) : .43f;
        float wheelHz = speed / (FastMath.TWO_PI * radius);
        discPhase += Math.min(.45f, wheelHz / sampleRate);
        if (discPhase >= 1) discPhase -= 1;
        float level = Float.isFinite(p.squealGain) ? FastMath.clamp(p.squealGain, 0, 1) : 0;
        float rate = Float.isFinite(p.squealRatePerSecond) ? FastMath.clamp(p.squealRatePerSecond, 0, 10) : 0;
        // Contact travels at disc radius, not at wheel tread speed. The two
        // overlapping instability ranges are estimates in sliding m/s.
        float discRadius = Float.isFinite(p.discRadiusM) ? FastMath.clamp(p.discRadiusM, .01f, radius) : .25f;
        float sliding = speed * discRadius / radius;
        float slide = FastMath.clamp((sliding - .05f) / .50f, 0, 1)
                * FastMath.clamp((6.0f - sliding) / 2.0f, 0, 1);
        float drive = Math.min(1, load * 2.1f) * slide;
        if (drive > 0 && rate > 0 && level > 0) {
            // Random field in distance. A revolution repeatedly changes normal load.
            float step = Math.min(.2f, speed / (sampleRate * .70f));
            motion += step * (random.nextWhite() - motion);
            float field = motion / (float) Math.sqrt(Math.max(1e-9f, step / 6));
            texture += step * (field - texture);
            float pressure = susceptibility * drive + .36f * texture;
            if (!ringing) {
                if (threshold < 0) threshold = (float) -Math.log(uniform());
                hazard += rate * FastMath.clamp(pressure, 0, 1) / sampleRate;
                if (hazard >= threshold) {
                    ringing = true;
                    hazard = 0;
                    threshold = -1;
                }
            } else if (pressure < .15f) {
                ringing = false;
            }
            float growth = ringing ? FastMath.clamp(pressure * 1.5f, 0, 1) : 0;
            instability += (growth - instability) * (growth > instability ? attack : release);
        } else {
            ringing = false;
            instability = 0;
            drive = 0;
        }
        float target = level * drive * (.15f + 1.15f * instability);
        envelope += (target - envelope) * (target > envelope ? attack : release);
        if (envelope < 1e-7f && target == 0) return 0;
        float rotation = FastMath.sinTurnsUnit(discPhase);
        float friction = random.nextWhite() * (1 + .18f * rotation + .09f * FastMath.sinTurns(2 * discPhase));
        // The disc modes remain near their natural frequencies. As sliding
        // slows, the dominant mode changes and the rotation pulses spread out.
        float low = FastMath.clamp((3.7f - sliding) / 1.2f, 0, 1);
        low *= low * (3 - 2 * low);
        float contact = friction * (1 + .24f * rotation * instability);
        float flex = discFlex.processSample(contact);
        float ring = (1.05f + 2.45f * low) * flex + (1.3f - .85f * low) * discRing.processSample(contact);
        float edge = .26f * scrape.processSample(contact) + 1.05f * upper.processSample(contact);
        return envelope * (ring + (.72f + .38f * low) * edge);
    }

    public float process(BrakeAcousticProfile p, float load, float speed) {
        if (p == null || p.type == BrakeAcousticProfile.Type.NONE) { load = 0; }
        boolean isDisc = p != null && p.type == BrakeAcousticProfile.Type.DISC;
        float tone = isDisc ? disc(p, load, speed) : intermittent(p, load, speed);
        float pulse = 0;
        if (p != null && load > .05f && speed > .1f && speed < 1.3f) {
            if (groanThreshold < 0) groanThreshold = (float) -Math.log(uniform());
            groanHazard += (1.5f + 5 * load) / sampleRate;
            if (groanHazard > groanThreshold) { groanHazard = 0; groanThreshold = -1; pulse = load * .4f; }
        }
        float low = groan.process(pulse);
        return tone + low * (p == null || !Float.isFinite(p.groanGain) ? 0 : Math.max(0, Math.min(1, p.groanGain)));
    }

    private float intermittent(BrakeAcousticProfile p, float load, float speed) {
        boolean allowed = load > .05f && speed > .55f && speed < 6.0f;
        if (threshold < 0) threshold = (float) -Math.log(uniform());
        if (allowed && remaining <= 0) {
            float rate = Float.isFinite(p.squealRatePerSecond) ? Math.max(0, Math.min(10, p.squealRatePerSecond)) : 0;
            hazard += rate * load / sampleRate;
            if (hazard >= threshold) {
                hazard = 0; threshold = (float) -Math.log(uniform());
                remaining = .3f + uniform() * .9f;
                float choice = uniform(); frequency = choice < .58f ? 1480 : choice < .92f ? 2360 : 3670;
                frequency *= .96f + .08f * uniform();
                frequency = Math.min(frequency, sampleRate * .43f);
            }
        }
        boolean sounding = allowed && remaining > 0;
        if (remaining > 0) remaining = Math.max(0, remaining - 1.0f / sampleRate);
        float desired = sounding && Float.isFinite(p.squealGain) ? Math.min(1, load) * Math.max(0, Math.min(1, p.squealGain)) : 0;
        envelope += (desired - envelope) * (desired > envelope ? attack : release);
        float tone = 0;
        if (envelope > 1.0e-7f) {
            flutter += .0018f * (random.nextWhite() - flutter);
            beat += (3.1f + speed * .72f) / sampleRate;
            if (beat >= 1) beat -= 1;
            phase += frequency * (1 + flutter * .064f + .004f * load) / sampleRate;
            if (phase >= 1) phase -= 1;
            float shimmer = .80f + .20f * FastMath.sinTurnsUnit(beat);
            tone = (FastMath.sinTurnsUnit(phase) + .09f * FastMath.sinTurns(phase * 2)) * envelope * shimmer;
        }
        return tone;
    }
    public boolean active() { return envelope > 1.0e-6f || remaining > 0; }
}
