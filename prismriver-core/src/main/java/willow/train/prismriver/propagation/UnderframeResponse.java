package willow.train.prismriver.propagation;

import willow.train.prismriver.profile.CarbodyAcousticProfile;

/**
 * Short impulse response between the drive assembly and its mounting bay.
 * Estimated excess paths of 0.36, 0.58 and 1.06 m at 343 m/s. Positive,
 * normalized taps keep the peak gain at most unity, with no waveshaping.
 * Ground, canopy and cabin reflections are separate, longer paths.
 */
final class UnderframeResponse {
    private final float[] history = new float[1024];
    private final int mask = history.length - 1;
    private CarbodyAcousticProfile lastBody;
    private int cursor;

    void reset() {
        java.util.Arrays.fill(history, 0);
        cursor = 0;
        lastBody = null;
    }

    void process(float[] input, int frames, float sampleRate, CarbodyAcousticProfile body) {
        float mix = body == null ? 0 : Math.min(1, body.underframeReflection);
        if (!(mix > 0)) {
            if (lastBody != null) reset();
            return;
        }
        if (lastBody != body) {
            if (lastBody != null) reset();
            lastBody = body;
        }
        int first = Math.round(sampleRate * (.36f / 343));
        int second = Math.round(sampleRate * (.58f / 343));
        int third = Math.min(mask, Math.round(sampleRate * (1.06f / 343)));
        float gain = 1 / (1 + mix);
        for (int i = 0; i < frames; i++) {
            float direct = input[i];
            history[cursor] = direct;
            float scattered = .45f * history[(cursor - first) & mask]
                    + .35f * history[(cursor - second) & mask]
                    + .20f * history[(cursor - third) & mask];
            input[i] = gain * (direct + mix * scattered);
            cursor = (cursor + 1) & mask;
        }
    }
}
