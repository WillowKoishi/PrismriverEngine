package willow.train.prismriver.source;

import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.ModalResonatorBank;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.profile.BrakeAcousticProfile;

/** Bounded intermittent friction-induced tones and irregular low-speed structural groan. */
public final class BrakeSquealSource {
    private final NoiseGenerator random;
    private final ModalResonatorBank groan = new ModalResonatorBank(2);
    // Short changes in slip roughen the pitch. Larger areas of the disc
    // favour different modes for part of a revolution, without restarting phase.
    private final class DiscMode {
        private float phase, centre, spread, wander;
        private float increment, incrementStep, gain, gainStep, gainPerSample;
        private float drift, driftStep, turnsLeft, patchSeconds;
        private int samplesLeft, patchSamples;

        void reset(float hz, float widthHz, float driftHz, float patchMs) {
            phase = (surface.nextWhite() + 1) * .5f;
            centre = hz;
            spread = widthHz;
            wander = driftHz;
            patchSamples = Math.max(1, Math.round(sampleRate * .001f * patchMs));
            patchSeconds = patchSamples / (float) sampleRate;
            increment = Math.min(.45f, hz / sampleRate);
            samplesLeft = 0;
            turnsLeft = drift = driftStep = gainStep = gainPerSample = incrementStep = 0;
            gain = 1;
        }

        float next(float wheelHz, float offsetHz) {
            if (samplesLeft == 0) {
                float turns = Math.min(.25f, wheelHz * patchSeconds);
                if (turnsLeft <= 0) {
                    turnsLeft = .52f + .28f * surface.nextWhite();
                    driftStep = (wander * surface.nextWhite() - drift) / turnsLeft;
                    gainStep = (1 + .28f * surface.nextWhite() - gain) / turnsLeft;
                }
                turns = Math.min(turns, turnsLeft);
                turnsLeft -= turns;
                drift += turns * driftStep;
                gainPerSample = turns * gainStep / patchSamples;
                // Strong local coupling holds the pitch for a few patches.
                // In weaker contact the same mode spreads out again.
                float width = FastMath.clamp(3.2f - gain * 2.25f, .32f, 1.2f);
                float hz = centre + offsetHz + drift + spread * width * surface.nextWhite();
                incrementStep = (Math.min(.45f, hz / sampleRate) - increment) / patchSamples;
                samplesLeft = patchSamples;
            }
            samplesLeft--;
            increment += incrementStep;
            gain += gainPerSample;
            phase += increment;
            if (phase >= 1) phase -= 1;
            return gain * FastMath.sinTurnsUnit(phase);
        }

        float secondPartial() {
            return gain * FastMath.sinTurns(2 * phase);
        }
    }

    private final NoiseGenerator surface;
    private final DiscMode lowFlex = new DiscMode(), flex = new DiscMode(), rubbing = new DiscMode();
    private final DiscMode lowRing = new DiscMode(), ring = new DiscMode();
    private final DiscMode lowerEdge = new DiscMode(), upperEdge = new DiscMode();
    private final DiscMode coupled = new DiscMode(), rim = new DiscMode();
    private float discPhase, motion, instability, texture, susceptibility;
    private float edgeGain, upperShare;
    private boolean ringing;
    private final int sampleRate;
    private final float attack, release;
    private float flutter, beat;
    private float hazard, threshold = -1, remaining, phase, envelope, frequency, groanHazard, groanThreshold = -1;
    public BrakeSquealSource(int sampleRate, long seed) {
        this.sampleRate = sampleRate;
        random = new NoiseGenerator(seed);
        surface = new NoiseGenerator(seed);
        attack = 1 - (float) Math.exp(-1.0 / (sampleRate * .06));
        release = 1 - (float) Math.exp(-1.0 / (sampleRate * .10));
        groan.addMode(sampleRate, 83, .09f, .6f); groan.addMode(sampleRate, 137, .05f, .4f);
        reset(seed);
    }
    public void reset(long seed) {
        random.reset(seed);
        surface.reset(seed ^ 0x6f76524cL);
        groan.reset();
        beat = flutter = hazard = remaining = phase = envelope = groanHazard = 0;
        threshold = groanThreshold = -1;
        ringing = false;
        discPhase = uniform();
        motion = instability = texture = edgeGain = upperShare = 0;
        susceptibility = .62f + .76f * uniform();
        // Stagger the modes between bogies. The platform reference has
        // longer-lived lines near 2.4 and 3.76 kHz than in the sharp upper groups.
        float trim = .99f + .02f * uniform();
        // Nominal frequency, fast spread and slow drift in Hz, patch time in ms.
        lowFlex.reset(2020 * trim, 170, 62, 6);
        flex.reset(2420 * trim, 215, 84, 8);
        rubbing.reset(3000 * trim, 267, 101, 3.5f);
        lowRing.reset(3540 * trim, 146, 70, 8);
        ring.reset(3770 * (.5f + .5f * trim), 62, 19, 14);
        lowerEdge.reset(4560 * trim, 477, 125, 3.8f);
        coupled.reset(5040 * trim, 440, 105, 3.3f);
        upperEdge.reset(5550 * trim, 358, 92, 2.9f);
        rim.reset(6110 * trim, 378, 131, 3.4f);
    }
    private float uniform() { return Math.max(1.0e-6f, (random.nextWhite() + 1) * .5f); }
    private static float smooth(float value) {
        float u = FastMath.clamp(value, 0, 1);
        return u * u * (3 - 2 * u);
    }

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
        float slide = BrakeFrictionSource.discStopGain(speed)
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
        // A loaded pad excites a continuous rough band even between stronger bursts.
        float target = level * drive * (.80f + .46f * instability);
        envelope += (target - envelope) * (target > envelope ? attack : release);
        if (envelope < 1e-7f && target == 0) {
            envelope = edgeGain = upperShare = 0;
            return 0;
        }
        float rotation = FastMath.sinTurnsUnit(discPhase);
        float pressure = 1 + (.11f + .14f * instability) * rotation
                + .09f * FastMath.sinTurns(2 * discPhase) + .12f * FastMath.clamp(texture, -1, 1);

        // Overlapping modal groups exchange energy as pad speed falls. Slew
        // both controls across sparse wheel-speed updates and WSP cuts.
        // The common envelope handles the stop. Keep the upper modes audible until then.
        float bite = smooth((2.87f - sliding) / .50f);
        edgeGain += (bite - edgeGain) * attack;
        upperShare += (smooth((2.41f - sliding) / .48f) - upperShare) * attack;
        // The rubbing band under the squeal peaks before the sharper ring
        // builds. Let the latter emerge only after load has transferred.
        float late = smooth((upperShare - .935f) / .065f);
        float body = (.077f + .08f * edgeGain + .12f * upperShare) * flex.next(wheelHz, 70 * upperShare - 30)
                + (.038f + .062f * edgeGain) * (1 - .27f * upperShare) * lowFlex.next(wheelHz, 0)
                + (.113f + .068f * edgeGain) * (1 - .18f * upperShare) * rubbing.next(wheelHz, 176 * upperShare)
                + (.079f + .078f * edgeGain) * (1 - .41f * upperShare) * lowRing.next(wheelHz, -90 * upperShare)
                + (.054f + .21f * late * edgeGain) * ring.next(wheelHz, 0);

        // A moving resonance overlaps both edges instead of leaving a
        // persistent notch where the dominant squeal changes register.
        float edge = (.84f - .045f * upperShare) * lowerEdge.next(wheelHz, 32 * upperShare)
                + (.64f + .325f * upperShare) * coupled.next(wheelHz, 40 * upperShare - 20)
                + (.35f + .95f * upperShare) * upperEdge.next(wheelHz, 86 * upperShare - 47)
                + (.41f + .34f * upperShare) * rim.next(wheelHz, 130 * (1 - edgeGain));
        // Weak second partials follow the same local contact as the fundamentals.
        if (sampleRate >= 12000) body += (.048f + .175f * edgeGain) * lowFlex.secondPartial();
        if (sampleRate >= 32000) edge += .32f * rim.secondPartial();
        return envelope * pressure * (body + (.07f + .71f * edgeGain) * edge);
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
