package willow.train.prismriver.dsp;

/** Fixed-capacity stable damped modes. Configure off the rendering path, then excite/process per sample. */
public final class ModalResonatorBank {
    private final float[] a1, a2, input, gain, y1, y2;
    private int count;

    public ModalResonatorBank(int capacity) {
        if (capacity < 1) throw new IllegalArgumentException("capacity must be positive");
        a1 = new float[capacity]; a2 = new float[capacity]; input = new float[capacity];
        gain = new float[capacity]; y1 = new float[capacity]; y2 = new float[capacity];
    }

    /** tauSeconds is the amplitude time constant, not T60. Invalid modes are rejected. */
    public void addMode(float sampleRate, float frequencyHz, float tauSeconds, float modeGain) {
        if (count == a1.length || !Float.isFinite(sampleRate) || sampleRate <= 0
                || !Float.isFinite(frequencyHz) || frequencyHz <= 0 || frequencyHz >= sampleRate * 0.45f
                || !Float.isFinite(tauSeconds) || tauSeconds <= 0 || tauSeconds > 5
                || !Float.isFinite(modeGain) || Math.abs(modeGain) > 4) {
            throw new IllegalArgumentException("invalid modal parameters");
        }
        double omega = 2.0 * Math.PI * frequencyHz / sampleRate;
        double r = Math.exp(-1.0 / (sampleRate * tauSeconds));
        int i = count++;
        a1[i] = (float) (2.0 * r * Math.cos(omega));
        a2[i] = (float) (-r * r);
        // sin(omega) bounds the response to an impulse across frequencies.
        input[i] = (float) Math.sin(omega);
        gain[i] = modeGain;
    }

    public float process(float excitation) {
        if (!Float.isFinite(excitation)) excitation = 0;
        float sum = 0;
        for (int i = 0; i < count; i++) {
            float y = a1[i] * y1[i] + a2[i] * y2[i] + input[i] * excitation;
            if (!Float.isFinite(y)) y = 0;
            y2[i] = y1[i];
            y1[i] = Math.abs(y) < 1.0e-20f ? 0 : y;
            sum += y * gain[i];
        }
        return sum;
    }

    public void reset() { for (int i = 0; i < count; i++) { y1[i] = 0; y2[i] = 0; } }
}
