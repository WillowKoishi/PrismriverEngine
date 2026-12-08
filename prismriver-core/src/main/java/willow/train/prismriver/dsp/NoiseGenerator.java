package willow.train.prismriver.dsp;

/**
 * Deterministic, continuous-state noise generator (Xoshiro128++ / SplitMix) with
 * Paul Kellet pink-noise shaping. Never re-seeded per block.
 */
public final class NoiseGenerator {

    private int s0, s1, s2, s3;
    // Paul Kellet pink filter state
    private float p0, p1, p2, p3, p4, p5, p6;
    private float brown;

    public NoiseGenerator(long seed) { reset(seed); }

    /** Reseed a preallocated voice when its stable source identity changes. */
    public void reset(long seed) {
        p0 = p1 = p2 = p3 = p4 = p5 = p6 = brown = 0;
        long z = seed;
        s0 = (int) mix64(z += 0x9E3779B97F4A7C15L);
        s1 = (int) mix64(z += 0x9E3779B97F4A7C15L);
        s2 = (int) mix64(z += 0x9E3779B97F4A7C15L);
        s3 = (int) mix64(z += 0x9E3779B97F4A7C15L);
        if ((s0 | s1 | s2 | s3) == 0) s0 = 0x12345678;
    }

    private static long mix64(long z) {
        z = (z ^ (z >>> 30)) * 0xBF58476D1CE4E5B9L;
        z = (z ^ (z >>> 27)) * 0x94D049BB133111EBL;
        return z ^ (z >>> 31);
    }

    /**
     * White noise uniformly distributed in [-1, 1].
     */
    public float nextWhite() {
        int result = Integer.rotateLeft(s0 + s3, 7) + s0;
        int t = s1 << 9;
        s2 ^= s0;
        s3 ^= s1;
        s1 ^= s2;
        s0 ^= s3;
        s2 ^= t;
        s3 = Integer.rotateLeft(s3, 11);
        return (result >> 8) * (1.0f / 8388608.0f);
    }

    /**
     * Approximate -3 dB/octave pink noise in roughly [-1, 1].
     */
    public float nextPink() {
        float w = nextWhite();
        p0 = 0.99886f * p0 + w * 0.0555179f;
        p1 = 0.99332f * p1 + w * 0.0750759f;
        p2 = 0.96900f * p2 + w * 0.1538520f;
        p3 = 0.86650f * p3 + w * 0.3104856f;
        p4 = 0.55000f * p4 + w * 0.5329522f;
        p5 = -0.7616f * p5 - w * 0.0168980f;
        float pink = p0 + p1 + p2 + p3 + p4 + p5 + p6 + w * 0.5362f;
        p6 = w * 0.115926f;
        return pink * 0.11f;
    }

    /**
     * Leaky brown noise for low-frequency aerodynamic turbulence & rumble.
     */
    public float nextBrown() {
        brown = FastMath.flushDenormal(brown * 0.992f + nextWhite() * 0.085f);
        return brown;
    }
}
