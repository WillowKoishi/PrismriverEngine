package willow.train.prismriver.dsp;

/**
 * Fast, zero-allocation math helpers and 4096-point linearly interpolated sine lookup table
 * for real-time audio synthesis.
 */
public final class FastMath {

    public static final float TWO_PI = (float) (Math.PI * 2.0);
    public static final float PI = (float) Math.PI;
    public static final float DENORMAL_FLOOR = 1.0e-24f;

    private static final int LUT_SIZE = 4096;
    private static final int LUT_MASK = LUT_SIZE - 1;
    private static final float[] SIN_LUT = new float[LUT_SIZE + 1];

    static {
        for (int i = 0; i <= LUT_SIZE; i++) {
            SIN_LUT[i] = (float) Math.sin((2.0 * Math.PI * i) / LUT_SIZE);
        }
    }

    private FastMath() {}

    /**
     * Fast sine from normalized phase strictly in [0, 1). Avoids floor() in hot oscillator loops.
     */
    public static float sinTurnsUnit(float unitPhase) {
        float scaled = unitPhase * LUT_SIZE;
        int idx = (int) scaled;
        float frac = scaled - idx;
        idx &= LUT_MASK;
        float a = SIN_LUT[idx];
        return a + frac * (SIN_LUT[idx + 1] - a);
    }

    /**
     * Fast sine from normalized phase in [0, 1). Handles arbitrary positive or negative phase.
     */
    public static float sinTurns(float turns) {
        float wrapped = turns - (float) Math.floor(turns);
        return sinTurnsUnit(wrapped);
    }

    public static float cosTurns(float turns) {
        return sinTurns(turns + 0.25f);
    }

    public static float clamp(float value, float min, float max) {
        return value < min ? min : (value > max ? max : value);
    }

    public static float lerp(float a, float b, float t) {
        return a + (b - a) * t;
    }

    public static float dbToLinear(float db) {
        return (float) Math.pow(10.0, db * 0.05);
    }

    public static float linearToDb(float linear) {
        return (float) (20.0 * Math.log10(Math.max(linear, 1.0e-7f)));
    }

    /**
     * Flushes subnormal / denormalized floating point values to zero to prevent x86 CPU stalls in IIR filters.
     */
    public static float flushDenormal(float x) {
        return (x > -DENORMAL_FLOOR && x < DENORMAL_FLOOR) ? 0.0f : x;
    }
}
