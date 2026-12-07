package willow.train.prismriver.source;

/**
 * Zero-allocation spectral frame describing deterministic tonal partials for a block.
 * Shared between direct cabin voices and exterior OSCILLATOR_DOPPLER line-source segments.
 */
public final class SpectralFrame {
    public static final int MAX_PARTIALS = 32;

    public final float[] freqs = new float[MAX_PARTIALS];
    public final float[] amps = new float[MAX_PARTIALS];
    public int count = 0;
    public float broadbandGain = 0.0f;
    public float fundamentalHz = 0.0f;
    public String activeStageId = "OFF";
    public int activeStageIndex = -1;

    public void clear() {
        count = 0;
        broadbandGain = 0.0f;
        fundamentalHz = 0.0f;
    }

    public void addPartial(float freqHz, float amp) {
        if (count >= MAX_PARTIALS || freqHz <= 1.0f || amp <= 1.0e-5f) return;
        freqs[count] = freqHz;
        amps[count] = amp;
        count++;
    }
}
