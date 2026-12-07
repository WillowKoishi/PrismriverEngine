package willow.train.prismriver.dsp;

/**
 * Transparent safety anti-clipping limiter (Section 9.4).
 * Uses a fast-attack, smooth-release envelope gain reducer plus soft-knee ceiling
 * so hot peaks (e.g. high-speed tunnel passing + bass boost) never crackle or square-clip.
 */
public final class SoftLimiter {

    private float threshold;
    private float envGain = 1.0f;

    public SoftLimiter(float threshold) {
        this.threshold = FastMath.clamp(threshold, 0.5f, 0.99f);
    }

    public void setThreshold(float threshold) {
        this.threshold = FastMath.clamp(threshold, 0.5f, 0.99f);
    }

    public float processSample(float x) {
        float ax = Math.abs(x);
        float knee = threshold * 0.88f;
        float desiredGain = (ax > knee && ax > 1.0e-6f) ? (knee / ax) : 1.0f;
        // Fast smooth attack (~0.4 ms @ 48 kHz), gentle release (~45 ms @ 48 kHz) -> zero crackle!
        float coeff = (desiredGain < envGain) ? 0.055f : 0.00046f;
        envGain += (desiredGain - envGain) * coeff;
        float y = x * envGain;

        // Final soft-knee safety ceiling just below 1.0
        float ay = Math.abs(y);
        if (ay <= threshold) {
            return y;
        }
        float excess = ay - threshold;
        float headroom = 1.0f - threshold;
        float compressed = threshold + headroom * (float) Math.tanh(excess / headroom);
        return y >= 0.0f ? compressed : -compressed;
    }

    public void processStereoInterleaved(float[] stereo, int frames) {
        int len = frames * 2;
        for (int i = 0; i < len; i++) {
            stereo[i] = processSample(stereo[i]);
        }
    }
}
