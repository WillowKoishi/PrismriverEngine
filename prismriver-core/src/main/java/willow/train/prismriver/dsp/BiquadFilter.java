package willow.train.prismriver.dsp;

/**
 * Continuous-state Direct Form II Transposed biquad filter with coefficient caching
 * and denormal protection. Zero allocation during audio processing.
 */
public final class BiquadFilter {

    public enum FilterType {
        BYPASS,
        LOWPASS,
        HIGHPASS,
        BANDPASS,
        PEAKING,
        LOWSHELF,
        HIGHSHELF
    }

    private FilterType type = FilterType.BYPASS;
    private float cachedFreq = -1.0f;
    private float cachedQ = -1.0f;
    private float cachedGainDb = Float.NaN;
    private float cachedSampleRate = -1.0f;

    private float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
    private float a1 = 0.0f, a2 = 0.0f;

    // Continuous filter state across blocks
    private float z1 = 0.0f;
    private float z2 = 0.0f;

    public void resetState() {
        z1 = 0.0f;
        z2 = 0.0f;
    }

    public void configure(FilterType newType, float sampleRate, float freqHz, float q, float gainDb) {
        float clampedFreq = FastMath.clamp(freqHz, 10.0f, sampleRate * 0.47f);
        float clampedQ = FastMath.clamp(q, 0.1f, 30.0f);
        if (newType == this.type
                && Math.abs(clampedFreq - cachedFreq) < 0.01f
                && Math.abs(clampedQ - cachedQ) < 0.001f
                && (Float.isNaN(cachedGainDb) ? Float.isNaN(gainDb) : Math.abs(gainDb - cachedGainDb) < 0.01f)
                && Math.abs(sampleRate - cachedSampleRate) < 0.5f) {
            return;
        }

        this.type = newType;
        this.cachedFreq = clampedFreq;
        this.cachedQ = clampedQ;
        this.cachedGainDb = gainDb;
        this.cachedSampleRate = sampleRate;

        if (newType == FilterType.BYPASS) {
            b0 = 1.0f; b1 = 0.0f; b2 = 0.0f; a1 = 0.0f; a2 = 0.0f;
            return;
        }

        double w0 = 2.0 * Math.PI * clampedFreq / sampleRate;
        double cosW0 = Math.cos(w0);
        double sinW0 = Math.sin(w0);
        double alpha = sinW0 / (2.0 * clampedQ);
        double A = Math.pow(10.0, gainDb / 40.0);

        double nb0, nb1, nb2, na0, na1, na2;
        switch (newType) {
            case LOWPASS -> {
                nb0 = (1.0 - cosW0) * 0.5;
                nb1 = 1.0 - cosW0;
                nb2 = (1.0 - cosW0) * 0.5;
                na0 = 1.0 + alpha;
                na1 = -2.0 * cosW0;
                na2 = 1.0 - alpha;
            }
            case HIGHPASS -> {
                nb0 = (1.0 + cosW0) * 0.5;
                nb1 = -(1.0 + cosW0);
                nb2 = (1.0 + cosW0) * 0.5;
                na0 = 1.0 + alpha;
                na1 = -2.0 * cosW0;
                na2 = 1.0 - alpha;
            }
            case BANDPASS -> {
                nb0 = alpha;
                nb1 = 0.0;
                nb2 = -alpha;
                na0 = 1.0 + alpha;
                na1 = -2.0 * cosW0;
                na2 = 1.0 - alpha;
            }
            case PEAKING -> {
                nb0 = 1.0 + alpha * A;
                nb1 = -2.0 * cosW0;
                nb2 = 1.0 - alpha * A;
                na0 = 1.0 + alpha / A;
                na1 = -2.0 * cosW0;
                na2 = 1.0 - alpha / A;
            }
            case LOWSHELF -> {
                double sqrtA = Math.sqrt(A);
                double twoSqrtAAlpha = 2.0 * sqrtA * alpha;
                nb0 = A * ((A + 1.0) - (A - 1.0) * cosW0 + twoSqrtAAlpha);
                nb1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * cosW0);
                nb2 = A * ((A + 1.0) - (A - 1.0) * cosW0 - twoSqrtAAlpha);
                na0 = (A + 1.0) + (A - 1.0) * cosW0 + twoSqrtAAlpha;
                na1 = -2.0 * ((A - 1.0) + (A + 1.0) * cosW0);
                na2 = (A + 1.0) + (A - 1.0) * cosW0 - twoSqrtAAlpha;
            }
            case HIGHSHELF -> {
                double sqrtA = Math.sqrt(A);
                double twoSqrtAAlpha = 2.0 * sqrtA * alpha;
                nb0 = A * ((A + 1.0) + (A - 1.0) * cosW0 + twoSqrtAAlpha);
                nb1 = -2.0 * A * ((A - 1.0) + (A + 1.0) * cosW0);
                nb2 = A * ((A + 1.0) + (A - 1.0) * cosW0 - twoSqrtAAlpha);
                na0 = (A + 1.0) - (A - 1.0) * cosW0 + twoSqrtAAlpha;
                na1 = 2.0 * ((A - 1.0) - (A + 1.0) * cosW0);
                na2 = (A + 1.0) - (A - 1.0) * cosW0 - twoSqrtAAlpha;
            }
            default -> {
                nb0 = 1.0; nb1 = 0.0; nb2 = 0.0; na0 = 1.0; na1 = 0.0; na2 = 0.0;
            }
        }

        double invA0 = 1.0 / na0;
        this.b0 = (float) (nb0 * invA0);
        this.b1 = (float) (nb1 * invA0);
        this.b2 = (float) (nb2 * invA0);
        this.a1 = (float) (na1 * invA0);
        this.a2 = (float) (na2 * invA0);
    }

    public float processSample(float x) {
        if (type == FilterType.BYPASS) return x;
        float y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }

    public void processBlockInPlace(float[] buffer, int frames) {
        if (type == FilterType.BYPASS) return;
        float lb0 = b0, lb1 = b1, lb2 = b2, la1 = a1, la2 = a2;
        float lz1 = z1, lz2 = z2;
        for (int i = 0; i < frames; i++) {
            float x = buffer[i];
            float y = lb0 * x + lz1;
            lz1 = lb1 * x - la1 * y + lz2;
            lz2 = lb2 * x - la2 * y;
            buffer[i] = y;
        }
        this.z1 = FastMath.flushDenormal(lz1);
        this.z2 = FastMath.flushDenormal(lz2);
    }

    public void flushState() {
        this.z1 = FastMath.flushDenormal(this.z1);
        this.z2 = FastMath.flushDenormal(this.z2);
    }
}
