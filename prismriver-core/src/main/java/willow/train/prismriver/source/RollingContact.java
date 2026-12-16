package willow.train.prismriver.source;

import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.profile.WheelRailAcousticProfile;

/**
 * Reduced-order exterior rolling contact, in the emission frame. See Maillard
 * et al. (ICA 2019), sections 2.2-2.4. The spatial slope spectrum, effective
 * masses and modal losses are estimates, not measured CRH380A mobilities.
 */
final class RollingContact {
    // Sample surface slope rather than absolute displacement. A triangular
    // footprint spans two cells. The following axle retraces the same surface.
    private static final float CELL = .00625f;
    private static final int AXLE_CELLS = 400; // 2.5 m
    private static final int MASK = 511;
    private final float[] rail = new float[MASK + 1];
    private final float[] tread = new float[MASK + 1];
    private final BiquadFilter contact = new BiquadFilter();
    private final BiquadFilter web = new BiquadFilter();
    private final BiquadFilter radial = new BiquadFilter();
    private final BiquadFilter rim = new BiquadFilter();
    private int index;
    private float fraction, angle, step, rotation, scale;

    RollingContact(NoiseGenerator noise) {
        for (int i = 0; i < rail.length; i++) {
            rail[i] = noise.nextWhite();
            tread[i] = noise.nextWhite();
        }
    }

    void prepare(WheelRailAcousticProfile profile, float speed, float rate) {
        float diameter = Math.max(.25f, profile.wheelDiameterMeters);
        step = FastMath.clamp(speed / (CELL * rate), 1e-6f, 1);
        rotation = speed * tread.length / (FastMath.PI * diameter * rate);
        // Keep the low-frequency noise density independent of grid sample rate.
        scale = (float) Math.sqrt(step);
        // Approximate contact mobility with an unsprung half-axle mass and a
        // linearised contact spring.
        float contactHz = (float) Math.sqrt(950e6 / 800) / (2 * FastMath.PI);
        contact.configure(BiquadFilter.FilterType.HIGHPASS, rate, contactHz, .71f, 0);
        // Representative wheel modes (Fang et al., J. Mech. Eng. 46(22)).
        // Geometrically similar wheels scale inversely with diameter.
        float size = .86f / diameter;
        web.configure(BiquadFilter.FilterType.BANDPASS, rate, 1139 * size, 6, 0);
        radial.configure(BiquadFilter.FilterType.BANDPASS, rate, 1506 * size, 5, 0);
        rim.configure(BiquadFilter.FilterType.BANDPASS, rate, 2222 * size, 3.5f, 0);
    }

    private float surface(int i) {
        return FastMath.lerp(rail[(i - 1) & MASK], rail[i & MASK], fraction);
    }

    float step() { return step; }

    float force(NoiseGenerator noise) {
        fraction += step;
        if (fraction >= 1) {
            fraction -= 1;
            index = (index + 1) & MASK;
            rail[index] = noise.nextWhite();
        }
        angle += rotation;
        if (angle >= tread.length) angle %= tread.length;
        int i = (int) angle;
        float wheel = FastMath.lerp(tread[i], tread[(i + 1) & MASK], angle - i);
        float track = (surface(index) + surface(index - AXLE_CELLS)) * .70710678f;
        return contact.processSample(scale * (.99f * track + .14f * wheel));
    }

    float pressure(float force, float midGain, float highGain) {
        float bending = web.processSample(force);
        float rolling = radial.processSample(force);
        float shortWave = rim.processSample(force);
        return midGain * .86f * bending
                + highGain * (1.25f * rolling + 1.65f * shortWave);
    }
}
