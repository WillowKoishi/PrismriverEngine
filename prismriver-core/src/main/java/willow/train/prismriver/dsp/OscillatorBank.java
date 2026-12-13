package willow.train.prismriver.dsp;

/**
 * Fixed-capacity, zero-allocation bank of phase-accumulating sine oscillators.
 * Features per-sample frequency/amplitude interpolation (anti-zipper) and
 * automatic Nyquist soft roll-off to prevent aliasing under high-Mach Doppler shifts.
 */
public final class OscillatorBank {

    private final int capacity;
    private final float[] phases;
    private final float[] currentFreqs;
    private final float[] targetFreqs;
    private final float[] currentAmps;
    private final float[] targetAmps;

    public OscillatorBank(int capacity, long phaseSeed) {
        this.capacity = capacity;
        this.phases = new float[capacity];
        this.currentFreqs = new float[capacity];
        this.targetFreqs = new float[capacity];
        this.currentAmps = new float[capacity];
        this.targetAmps = new float[capacity];
        if (phaseSeed != 0L) {
            NoiseGenerator rng = new NoiseGenerator(phaseSeed);
            for (int i = 0; i < capacity; i++) {
                phases[i] = (rng.nextWhite() * 0.5f + 0.5f);
            }
        }
    }

    /** A passive copy of one partial before gain. The two endpoints carry its
     * actual amplitude ramp, including the same Nyquist guard as the mix. */
    public static final class Tap {
        public final float[] unit;
        public int slot = -1;
        public float startGain, endGain, startHz, endHz;

        public Tap(int maxFrames) { unit = new float[maxFrames]; }
    }

    public int capacity() {
        return capacity;
    }

    public void clearTargets() {
        for (int i = 0; i < capacity; i++) {
            targetAmps[i] = 0.0f;
        }
    }

    public void setTarget(int slot, float freqHz, float amp, float sampleRate) {
        if (slot < 0 || slot >= capacity) return;
        float nyquistGuardStart = sampleRate * 0.42f;
        float nyquistGuardEnd = sampleRate * 0.47f;
        float effectiveAmp = amp;
        if (freqHz <= 1.0f || freqHz >= nyquistGuardEnd) {
            effectiveAmp = 0.0f;
        } else if (freqHz > nyquistGuardStart) {
            float t = (nyquistGuardEnd - freqHz) / (nyquistGuardEnd - nyquistGuardStart);
            effectiveAmp *= t;
        }
        if (currentAmps[slot] < 1.0e-5f && effectiveAmp > 0.0f) {
            // Snap frequency immediately when fading in from silence to avoid chirp sweeps
            currentFreqs[slot] = freqHz;
        }
        targetFreqs[slot] = freqHz;
        targetAmps[slot] = effectiveAmp;
    }

    /**
     * Synthesizes active partials and ADDS them into output[0..frames-1].
     */
    public void renderAdd(float[] output, int frames, float sampleRate) {
        renderAdd(output, frames, sampleRate, null);
    }

    public void renderAdd(float[] output, int frames, float sampleRate, Tap[] taps) {
        if (taps != null) {
            for (Tap tap : taps) tap.startGain = tap.endGain = 0;
        }
        float invSr = 1.0f / sampleRate;
        float invFrames = 1.0f / frames;
        for (int s = 0; s < capacity; s++) {
            float a0 = currentAmps[s];
            float a1 = targetAmps[s];
            if (a0 < 1.0e-6f && a1 < 1.0e-6f) {
                currentAmps[s] = 0.0f;
                currentFreqs[s] = targetFreqs[s];
                continue;
            }
            float f0 = currentFreqs[s];
            float f1 = targetFreqs[s];
            float da = (a1 - a0) * invFrames;
            float df = (f1 - f0) * invFrames;
            float ph = phases[s];
            float a = a0;
            float f = f0;
            float[] copy = null;
            if (taps != null) {
                for (Tap tap : taps) {
                    if (tap.slot != s) continue;
                    tap.startGain = a0;
                    tap.endGain = a1;
                    tap.startHz = f0;
                    tap.endHz = f1;
                    copy = tap.unit;
                    break;
                }
            }
            for (int i = 0; i < frames; i++) {
                float wave = FastMath.sinTurnsUnit(ph);
                if (copy != null) copy[i] = wave;
                output[i] += a * wave;
                ph += f * invSr;
                if (ph >= 1.0f) ph -= 1.0f;
                a += da;
                f += df;
            }
            phases[s] = ph;
            currentAmps[s] = a1;
            currentFreqs[s] = f1;
        }
    }
}
