package willow.train.prismriver.dsp;

/**
 * Zero-allocation Radix-2 FFT magnitude analyzer (in dB) for the Studio spectrum/spectrogram
 * and offline spectral verification tests.
 */
public final class FftAnalyzer {

    private final int size;
    private final float[] window;
    private final float[] real;
    private final float[] imag;
    private final float[] cosTable;
    private final float[] sinTable;

    public FftAnalyzer(int size) {
        if (Integer.bitCount(size) != 1 || size < 64) {
            throw new IllegalArgumentException("FFT size must be power of two >= 64");
        }
        this.size = size;
        this.window = new float[size];
        this.real = new float[size];
        this.imag = new float[size];
        this.cosTable = new float[size / 2];
        this.sinTable = new float[size / 2];

        for (int i = 0; i < size; i++) {
            window[i] = (float) (0.5 * (1.0 - Math.cos(2.0 * Math.PI * i / (size - 1))));
        }
        for (int i = 0; i < size / 2; i++) {
            double angle = -2.0 * Math.PI * i / size;
            cosTable[i] = (float) Math.cos(angle);
            sinTable[i] = (float) Math.sin(angle);
        }
    }

    public int size() {
        return size;
    }

    public int bins() {
        return size / 2 + 1;
    }

    /**
     * Computes magnitude spectrum in dBFS into outDb[0..size/2].
     */
    public void computeMagnitudeDb(float[] timeDomainMono, float[] outDb) {
        for (int i = 0; i < size; i++) {
            real[i] = timeDomainMono[i] * window[i];
            imag[i] = 0.0f;
        }
        fftInPlace();
        float norm = 2.0f / (size * 0.5f); // compensate Hann window coherent gain
        int half = size / 2;
        for (int i = 0; i <= half; i++) {
            float mag = (float) Math.hypot(real[i], imag[i]) * norm;
            outDb[i] = FastMath.linearToDb(mag);
        }
    }

    private void fftInPlace() {
        int n = size;
        // Bit-reversal permutation
        int shift = 1 + Integer.numberOfLeadingZeros(n);
        for (int k = 0; k < n; k++) {
            int j = Integer.reverse(k) >>> shift;
            if (j > k) {
                float tr = real[j]; real[j] = real[k]; real[k] = tr;
                float ti = imag[j]; imag[j] = imag[k]; imag[k] = ti;
            }
        }
        // Cooley-Tukey butterflies
        for (int len = 2; len <= n; len <<= 1) {
            int halfLen = len >>> 1;
            int step = n / len;
            for (int i = 0; i < n; i += len) {
                for (int j = 0, k = 0; j < halfLen; j++, k += step) {
                    float cos = cosTable[k];
                    float sin = sinTable[k];
                    int u = i + j;
                    int v = u + halfLen;
                    float tre = real[v] * cos - imag[v] * sin;
                    float tim = real[v] * sin + imag[v] * cos;
                    real[v] = real[u] - tre;
                    imag[v] = imag[u] - tim;
                    real[u] += tre;
                    imag[u] += tim;
                }
            }
        }
    }
}
