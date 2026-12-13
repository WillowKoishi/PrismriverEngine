package willow.train.prismriver.propagation;

import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.NoiseGenerator;

/**
 * Continuous, incoherent ventilation along each coach. Integrate radiated power
 * over its length before rendering the air flow. This avoids point-source
 * sweeps at every grille and costs two diffuse voices per train.
 */
final class SideVentilation {
    private final NoiseGenerator common, diffuse;
    private final BiquadFilter bass = new BiquadFilter(), duct = new BiquadFilter();
    private final BiquadFilter outlet = new BiquadFilter(), scatter = new BiquadFilter();
    private float power, balance, level, side;
    private final float smoothing;

    SideVentilation(int rate, long seed) {
        common = new NoiseGenerator(seed ^ 0x24CC107BL);
        diffuse = new NoiseGenerator(seed ^ 0x68D12AC1L);
        bass.configure(BiquadFilter.FilterType.BANDPASS, rate, 116, .96f, 0);
        // Resolve the lower duct modes without raising the broadband air flow.
        duct.configure(BiquadFilter.FilterType.BANDPASS, rate, 204, 3.6f, 0);
        outlet.configure(BiquadFilter.FilterType.BANDPASS, rate, 490, 5f, 0);
        scatter.configure(BiquadFilter.FilterType.BANDPASS, rate, 380, .68f, 0);
        smoothing = 1 - (float) Math.exp(-1 / (.026 * rate));
    }

    void reset() {
        power = balance = level = side = 0;
        bass.resetState();
        duct.resetState();
        outlet.resetState();
        scatter.resetState();
    }

    void addCoach(float along, float transverseSquared, float length, float lateral, float weight) {
        if (weight <= 0 || length <= 0) return;
        // Integral of 1/(d^2 + x^2) on the visible car, in its retarded frame.
        double d2 = transverseSquared + 4;
        double d = Math.sqrt(d2), half = length * .5;
        double front = along + half, rear = along - half;
        // Integrate outlet directivity with distance, not at the centre of
        // each car. Otherwise a listener standing by a gangway hears a dip.
        double angle = Math.atan(front / d) - Math.atan(rear / d);
        double edge = front / (front * front + d2) - rear / (rear * rear + d2);
        float energy = (float) ((.72 * angle / d + .28 * edge) / length) * weight * weight;
        power += energy;
        double range2 = along * along + d2;
        balance += energy * lateral * (float) Math.sqrt(range2 / (range2 + half * half / 3));
    }

    float render(float[] left, float[] right, int frames, float gain) {
        float target = (float) Math.sqrt(power);
        float pan = power > 0 ? balance / power : 0;
        power = balance = 0;
        if (gain <= 0 || (target == 0 && level < 1e-6f)) {
            level = 0;
            return 0;
        }
        float peak = 0;
        for (int i = 0; i < frames; i++) {
            level += smoothing * (target - level);
            side += smoothing * (pan - side);
            float excitation = common.nextPink();
            float center = .77f * bass.processSample(excitation) + 1.56f * duct.processSample(excitation)
                    + .82f * outlet.processSample(excitation);
            float width = .42f * scatter.processSample(diffuse.nextPink());
            float l = gain * level * (center * (1 - .26f * side) + width);
            float r = gain * level * (center * (1 + .26f * side) - width);
            left[i] += l;
            right[i] += r;
            peak = Math.max(peak, Math.max(Math.abs(l), Math.abs(r)));
        }
        return peak;
    }
}
