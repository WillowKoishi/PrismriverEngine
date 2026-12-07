package willow.train.prismriver.source;

import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.NoiseGenerator;

/**
 * Interior direct auxiliary source (HVAC airflow, ventilation fan hum).
 * Separated cleanly from traction and exterior buses (Section 6.3).
 */
public final class AuxiliarySource {

    private final NoiseGenerator noise;
    private final BiquadFilter ductFilter = new BiquadFilter();
    private float fanPhase = 0.0f;

    public AuxiliarySource(long seed) {
        this.noise = new NoiseGenerator(seed ^ 0x992B1C3DL);
    }

    public void renderBlock(float gain, float hvacCenterHz, float[] outBuffer, int frames, float sampleRate) {
        for (int i = 0; i < frames; i++) outBuffer[i] = 0.0f;
        if (gain < 1.0e-5f) return;

        ductFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate,
                FastMath.clamp(hvacCenterHz, 100.0f, 1200.0f), 0.75f, 0.0f);
        float invSr = 1.0f / sampleRate;
        float fanHz = Math.max(50.0f, hvacCenterHz * 0.42f);

        for (int i = 0; i < frames; i++) {
            fanPhase += fanHz * invSr;
            if (fanPhase >= 1.0f) fanPhase -= 1.0f;
            float air = ductFilter.processSample(noise.nextPink());
            float hum = 0.12f * FastMath.sinTurns(fanPhase);
            outBuffer[i] = (air + hum) * gain;
        }
        ductFilter.flushState();
    }
}
