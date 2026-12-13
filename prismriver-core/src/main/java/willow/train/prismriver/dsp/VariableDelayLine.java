package willow.train.prismriver.dsp;

/**
 * Power-of-two ring buffer variable delay line with 4-point Cubic Hermite (Catmull-Rom)
 * fractional interpolation for smooth propagation delay and Doppler resampling.
 */
public final class VariableDelayLine {

    private final float[] buffer;
    private final int mask;
    private final float maxDelaySamples;
    private int writePos;

    public VariableDelayLine(int minCapacitySamples) {
        int size = 1;
        while (size < Math.max(64, minCapacitySamples + 16)) {
            size <<= 1;
        }
        this.buffer = new float[size];
        this.mask = size - 1;
        this.maxDelaySamples = size - 6;
        this.writePos = 0;
    }

    public void clear() {
        for (int i = 0; i < buffer.length; i++) {
            buffer[i] = 0.0f;
        }
        writePos = 0;
    }

    public int capacity() {
        return buffer.length;
    }

    public float maxDelaySamples() {
        return maxDelaySamples;
    }

    public void writeSample(float x) {
        buffer[writePos] = x;
        writePos = (writePos + 1) & mask;
    }

    public void writeBlock(float[] input, int frames) {
        // Only the last turn is observable if the input is longer than the ring.
        if (frames <= 0) return;
        int count = Math.min(frames, buffer.length);
        int start = (writePos + frames - count) & mask;
        int first = Math.min(count, buffer.length - start);
        System.arraycopy(input, frames - count, buffer, start, first);
        if (first < count) System.arraycopy(input, frames - count + first, buffer, 0, count - first);
        writePos = (writePos + frames) & mask;
    }

    /**
     * Reads a fractional delay (in samples behind the write head at offset sampleOffsetInBlock).
     * Uses 4-point Cubic Hermite interpolation to maintain high-frequency clarity during Doppler shifts.
     */
    public float readInterpolatedAt(int writeHeadIndex, float delaySamples) {
        float d = FastMath.clamp(delaySamples, 2.0f, maxDelaySamples);
        float readPos = writeHeadIndex - d;
        int i1 = (int) Math.floor(readPos);
        float frac = readPos - i1;

        float[] buf = buffer;
        int m = mask;
        float y0 = buf[(i1 - 1) & m];
        float y1 = buf[i1 & m];
        float y2 = buf[(i1 + 1) & m];
        float y3 = buf[(i1 + 2) & m];

        // Catmull-Rom cubic Hermite interpolation
        float c0 = y1;
        float c1 = 0.5f * (y2 - y0);
        float c2 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
        float c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);
        return ((c3 * frac + c2) * frac + c1) * frac + c0;
    }

    /**
     * Returns the write index as it stood BEFORE the most recent writeBlock(frames) call,
     * so multiple tap readers can read sample-accurately across the same block.
     */
    public int blockStartWriteIndex(int frames) {
        return (writePos - frames) & mask;
    }

    /**
     * Reads a block of samples while ramping delay linearly from startDelaySamples to endDelaySamples,
     * multiplying by a linearly ramped gain and ADDING into stereo output buffers.
     */
    public void readTapBlockAddStereo(int blockStartWriteIdx, int frames,
                                      float startDelaySamples, float endDelaySamples,
                                      float startGainL, float endGainL,
                                      float startGainR, float endGainR,
                                      float[] outL, float[] outR) {
        float invFrames = 1.0f / frames;
        float dd = (endDelaySamples - startDelaySamples) * invFrames;
        float dgl = (endGainL - startGainL) * invFrames;
        float dgr = (endGainR - startGainR) * invFrames;

        float d = startDelaySamples;
        float gl = startGainL;
        float gr = startGainR;
        int m = mask;
        for (int i = 0; i < frames; i++) {
            int head = (blockStartWriteIdx + i) & m;
            float s = readInterpolatedAt(head, d);
            outL[i] += s * gl;
            outR[i] += s * gr;
            d += dd;
            gl += dgl;
            gr += dgr;
        }
    }

    /**
     * Reads a mono block of samples while ramping delay linearly from startDelaySamples to endDelaySamples.
     * Overwrites {@code monoOut[0..frames-1]} so per-segment filtering (e.g. air absorption) can run before panning.
     */
    public void readTapBlockMono(int blockStartWriteIdx, int frames,
                                 float startDelaySamples, float endDelaySamples,
                                 float[] monoOut) {
        // Direct hybrid and oscillator paths frequently request exactly two
        // samples. With an integer tap the cubic reduces to the centre sample.
        if (frames > 0 && frames <= buffer.length && startDelaySamples == endDelaySamples) {
            float delay = FastMath.clamp(startDelaySamples, 2, maxDelaySamples);
            if (delay == (int) delay) {
                int start = (blockStartWriteIdx - (int) delay) & mask;
                int first = Math.min(frames, buffer.length - start);
                System.arraycopy(buffer, start, monoOut, 0, first);
                if (first < frames) System.arraycopy(buffer, 0, monoOut, first, frames - first);
                return;
            }
        }
        float invFrames = 1.0f / frames;
        float dd = (endDelaySamples - startDelaySamples) * invFrames;
        float d = startDelaySamples;
        int m = mask;
        for (int i = 0; i < frames; i++) {
            int head = (blockStartWriteIdx + i) & m;
            monoOut[i] = readInterpolatedAt(head, d);
            d += dd;
        }
    }
}
