package willow.train.prismriver.dsp;

/**
 * Zero-allocation algorithmic stereo reverb (Schroeder / Freeverb topology:
 * 4 parallel lowpass-damped comb filters + 2 series allpass diffusers per channel).
 * Supports real-time parameter modulation (room size, high-frequency damping, stereo width, wet/dry mix)
 * with zero heap allocations and denormal protection on the audio thread.
 */
public final class StereoReverb {

    // Mutually prime delay lengths at 48 kHz (tuned for natural coach interior & trackside ambiance)
    private static final int[] COMB_LENGTHS_48K = {1213, 1429, 1621, 1847};
    private static final int[] ALLPASS_LENGTHS_48K = {241, 587};
    private static final int STEREO_SPREAD_48K = 29;

    private final float[][] combBufL = new float[4][];
    private final float[][] combBufR = new float[4][];
    private final int[] combIdxL = new int[4];
    private final int[] combIdxR = new int[4];
    private final float[] combFilterL = new float[4];
    private final float[] combFilterR = new float[4];

    private final float[][] apBufL = new float[2][];
    private final float[][] apBufR = new float[2][];
    private final int[] apIdxL = new int[2];
    private final int[] apIdxR = new int[2];

    private final int sampleRate;
    private final float wetAlpha;
    private float smoothedWet = 0.0f;
    private boolean bufferDirty = false;

    public StereoReverb(int sampleRate) {
        this.sampleRate = Math.max(8000, sampleRate);
        this.wetAlpha = 1.0f - (float) Math.exp(-1.0 / (this.sampleRate * 0.022));
        float scale = Math.max(0.25f, sampleRate / 48000.0f);
        int spread = Math.max(4, Math.round(STEREO_SPREAD_48K * scale));
        for (int i = 0; i < 4; i++) {
            int lenL = Math.max(32, Math.round(COMB_LENGTHS_48K[i] * scale));
            int lenR = lenL + spread;
            combBufL[i] = new float[lenL];
            combBufR[i] = new float[lenR];
        }
        for (int i = 0; i < 2; i++) {
            int lenL = Math.max(16, Math.round(ALLPASS_LENGTHS_48K[i] * scale));
            int lenR = lenL + spread;
            apBufL[i] = new float[lenL];
            apBufR[i] = new float[lenR];
        }
    }

    public void reset() {
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < combBufL[i].length; j++) combBufL[i][j] = 0.0f;
            for (int j = 0; j < combBufR[i].length; j++) combBufR[i][j] = 0.0f;
            combIdxL[i] = 0;
            combIdxR[i] = 0;
            combFilterL[i] = 0.0f;
            combFilterR[i] = 0.0f;
        }
        for (int i = 0; i < 2; i++) {
            for (int j = 0; j < apBufL[i].length; j++) apBufL[i][j] = 0.0f;
            for (int j = 0; j < apBufR[i].length; j++) apBufR[i][j] = 0.0f;
            apIdxL[i] = 0;
            apIdxR[i] = 0;
        }
        smoothedWet = 0.0f;
        bufferDirty = false;
    }

    /**
     * Processes stereo buffers in-place with zero heap allocations.
     * Uses time-constant wet smoothing and clears internal delay lines once fully faded out
     * so re-enabling reverb later never replays frozen stale tail audio.
     *
     * @param bufL     left channel buffer
     * @param bufR     right channel buffer
     * @param frames   number of samples to process
     * @param enabled  whether reverb is active
     * @param wetMix   wet level in [0.0, 0.85]
     * @param roomSize feedback decay factor in [0.10, 0.96]
     * @param damping  high-frequency absorption in [0.05, 0.95]
     * @param width    stereo width in [0.0, 1.0]
     */
    public void processStereoInPlace(float[] bufL, float[] bufR, int frames,
                                     boolean enabled, float wetMix, float roomSize,
                                     float damping, float width) {
        float targetWet = enabled ? FastMath.clamp(wetMix, 0.0f, 0.85f) : 0.0f;
        if (targetWet < 1.0e-4f && smoothedWet < 1.0e-4f) {
            if (bufferDirty) {
                reset();
            } else {
                smoothedWet = 0.0f;
            }
            return;
        }
        bufferDirty = true;

        // Map user-friendly [0.10..0.96] roomSize to stable comb feedback [0.55..0.92]
        float fb = 0.50f + FastMath.clamp(roomSize, 0.05f, 0.98f) * 0.43f;
        float damp1 = FastMath.clamp(damping, 0.02f, 0.95f) * 0.72f;
        float damp2 = 1.0f - damp1;
        float w = FastMath.clamp(width, 0.0f, 1.0f);
        float wet1 = 0.5f * (1.0f + w);
        float wet2 = 0.5f * (1.0f - w);
        final float apFb = 0.5f;
        // Energy-normalized comb input gain compensated for feedback resonance 1/(1-fb):
        // prevents +10 dB low-frequency gain explosion and limiter clipping at high wet (0.85) + roomSize (0.70)!
        float inputGain = 0.24f * (float) Math.sqrt(Math.max(0.06f, 1.0f - fb * fb));

        // True time-constant wet smoothing (~22 ms) so toggling reverb is click-free and drains cleanly
        float wetAlpha = this.wetAlpha;
        float curWet = smoothedWet;

        // Pull local references to avoid repeated field loads in hot loop
        float[] cL0 = combBufL[0], cL1 = combBufL[1], cL2 = combBufL[2], cL3 = combBufL[3];
        float[] cR0 = combBufR[0], cR1 = combBufR[1], cR2 = combBufR[2], cR3 = combBufR[3];
        int iL0 = combIdxL[0], iL1 = combIdxL[1], iL2 = combIdxL[2], iL3 = combIdxL[3];
        int iR0 = combIdxR[0], iR1 = combIdxR[1], iR2 = combIdxR[2], iR3 = combIdxR[3];
        float fL0 = combFilterL[0], fL1 = combFilterL[1], fL2 = combFilterL[2], fL3 = combFilterL[3];
        float fR0 = combFilterR[0], fR1 = combFilterR[1], fR2 = combFilterR[2], fR3 = combFilterR[3];

        float[] aL0 = apBufL[0], aL1 = apBufL[1];
        float[] aR0 = apBufR[0], aR1 = apBufR[1];
        int aiL0 = apIdxL[0], aiL1 = apIdxL[1];
        int aiR0 = apIdxR[0], aiR1 = apIdxR[1];

        for (int n = 0; n < frames; n++) {
            float dryL = bufL[n];
            float dryR = bufR[n];
            float inMono = (dryL + dryR) * inputGain;

            // 4 parallel damped combs (Left)
            float yL0 = cL0[iL0]; fL0 = yL0 * damp2 + fL0 * damp1; cL0[iL0] = inMono + fL0 * fb; if (++iL0 >= cL0.length) iL0 = 0;
            float yL1 = cL1[iL1]; fL1 = yL1 * damp2 + fL1 * damp1; cL1[iL1] = inMono + fL1 * fb; if (++iL1 >= cL1.length) iL1 = 0;
            float yL2 = cL2[iL2]; fL2 = yL2 * damp2 + fL2 * damp1; cL2[iL2] = inMono + fL2 * fb; if (++iL2 >= cL2.length) iL2 = 0;
            float yL3 = cL3[iL3]; fL3 = yL3 * damp2 + fL3 * damp1; cL3[iL3] = inMono + fL3 * fb; if (++iL3 >= cL3.length) iL3 = 0;
            float sumL = yL0 + yL1 + yL2 + yL3;

            // 4 parallel damped combs (Right)
            float yR0 = cR0[iR0]; fR0 = yR0 * damp2 + fR0 * damp1; cR0[iR0] = inMono + fR0 * fb; if (++iR0 >= cR0.length) iR0 = 0;
            float yR1 = cR1[iR1]; fR1 = yR1 * damp2 + fR1 * damp1; cR1[iR1] = inMono + fR1 * fb; if (++iR1 >= cR1.length) iR1 = 0;
            float yR2 = cR2[iR2]; fR2 = yR2 * damp2 + fR2 * damp1; cR2[iR2] = inMono + fR2 * fb; if (++iR2 >= cR2.length) iR2 = 0;
            float yR3 = cR3[iR3]; fR3 = yR3 * damp2 + fR3 * damp1; cR3[iR3] = inMono + fR3 * fb; if (++iR3 >= cR3.length) iR3 = 0;
            float sumR = yR0 + yR1 + yR2 + yR3;

            // 2 series allpass diffusers (Left)
            float apOutL0 = aL0[aiL0]; aL0[aiL0] = sumL + apOutL0 * apFb; sumL = apOutL0 - sumL; if (++aiL0 >= aL0.length) aiL0 = 0;
            float apOutL1 = aL1[aiL1]; aL1[aiL1] = sumL + apOutL1 * apFb; sumL = apOutL1 - sumL; if (++aiL1 >= aL1.length) aiL1 = 0;

            // 2 series allpass diffusers (Right)
            float apOutR0 = aR0[aiR0]; aR0[aiR0] = sumR + apOutR0 * apFb; sumR = apOutR0 - sumR; if (++aiR0 >= aR0.length) aiR0 = 0;
            float apOutR1 = aR1[aiR1]; aR1[aiR1] = sumR + apOutR1 * apFb; sumR = apOutR1 - sumR; if (++aiR1 >= aR1.length) aiR1 = 0;

            curWet += (targetWet - curWet) * wetAlpha;
            // Constant-power-like dry/wet crossfade so increasing wet to 0.85 never boosts overall RMS into clipping
            float dryGain = 1.0f - curWet * 0.55f;
            float wetOutGain = curWet * 0.48f;
            bufL[n] = dryL * dryGain + (sumL * wet1 + sumR * wet2) * wetOutGain;
            bufR[n] = dryR * dryGain + (sumR * wet1 + sumL * wet2) * wetOutGain;
        }

        combIdxL[0] = iL0; combIdxL[1] = iL1; combIdxL[2] = iL2; combIdxL[3] = iL3;
        combIdxR[0] = iR0; combIdxR[1] = iR1; combIdxR[2] = iR2; combIdxR[3] = iR3;
        combFilterL[0] = FastMath.flushDenormal(fL0); combFilterL[1] = FastMath.flushDenormal(fL1);
        combFilterL[2] = FastMath.flushDenormal(fL2); combFilterL[3] = FastMath.flushDenormal(fL3);
        combFilterR[0] = FastMath.flushDenormal(fR0); combFilterR[1] = FastMath.flushDenormal(fR1);
        combFilterR[2] = FastMath.flushDenormal(fR2); combFilterR[3] = FastMath.flushDenormal(fR3);
        apIdxL[0] = aiL0; apIdxL[1] = aiL1;
        apIdxR[0] = aiR0; apIdxR[1] = aiR1;
        smoothedWet = FastMath.flushDenormal(curWet);
        if (targetWet < 1.0e-4f && smoothedWet < 1.0e-4f) {
            reset();
        }
    }
}
