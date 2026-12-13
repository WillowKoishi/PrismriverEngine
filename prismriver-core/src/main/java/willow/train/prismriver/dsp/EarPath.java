package willow.train.prismriver.dsp;

import java.util.Arrays;

/**
 * Per-ray stereo cues for a compact head model. A fractional delay follows
 * the moving source continuously. The far ear loses more treble than bass.
 * All distances and response coefficients here are listening estimates.
 */
public final class EarPath {
    private final float[] history;
    private final int mask;
    private final float maxDelay, pole;
    private float low;
    private int pos;

    public EarPath(int rate, float soundSpeed) {
        maxDelay = .192f * rate / Math.max(1, soundSpeed);
        pole = 1 - (float) Math.exp(-2 * Math.PI * 1300 / rate);
        int capacity = 2;
        while (capacity < maxDelay + 2) capacity <<= 1;
        history = new float[capacity];
        mask = capacity - 1;
    }

    public void reset() {
        Arrays.fill(history, 0);
        low = 0;
        pos = 0;
    }

    /** Pan is the signed projection on the listener's right axis in [-1, 1]. */
    public float add(float sample, float pan, float gain, float[] l, float[] r, int index) {
        history[pos] = sample;
        float side = Math.min(1, Math.abs(pan));
        float offset = maxDelay * side * (.85f + .15f * side * side);
        int lag = (int) offset;
        float a = history[(pos - lag) & mask];
        float b = history[(pos - lag - 1) & mask];
        float delayed = a + (b - a) * (offset - lag);
        low = FastMath.flushDenormal(low + pole * (delayed - low));
        float across = delayed + (low - delayed) * (.69f * side);
        float nearEar = gain * sample * (.728f + side * .156f);
        float farEar = gain * across * (.728f - side * .151f);
        l[index] += pan > 0 ? farEar : nearEar;
        r[index] += pan > 0 ? nearEar : farEar;
        pos = (pos + 1) & mask;
        return Math.max(Math.abs(nearEar), Math.abs(farEar));
    }
}
