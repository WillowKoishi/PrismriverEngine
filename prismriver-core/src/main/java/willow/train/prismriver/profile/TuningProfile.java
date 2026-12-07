package willow.train.prismriver.profile;

import willow.train.prismriver.api.OutputMode;
import willow.train.prismriver.api.Provenance;
import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.dsp.BiquadFilter;

import java.util.ArrayList;
import java.util.List;

/**
 * Mix bus gain calibration and bounded TUNED aesthetic EQ (Section 9).
 */
public final class TuningProfile {

    public static final class EqBand {
        public String type; // PEAKING, LOWSHELF, HIGHSHELF, LOWPASS, HIGHPASS
        public BiquadFilter.FilterType filterType;
        public float freqHz;
        public float q;
        public float gainDb;
        public Provenance provenance;

        public EqBand(String type, float freqHz, float q, float gainDb, Provenance provenance) {
            this.type = type;
            this.filterType = parseFilterType(type);
            this.freqHz = freqHz;
            this.q = q;
            this.gainDb = gainDb;
            this.provenance = provenance;
        }

        public static BiquadFilter.FilterType parseFilterType(String s) {
            if (s == null) return BiquadFilter.FilterType.PEAKING;
            if ("LOWSHELF".equalsIgnoreCase(s)) return BiquadFilter.FilterType.LOWSHELF;
            if ("HIGHSHELF".equalsIgnoreCase(s)) return BiquadFilter.FilterType.HIGHSHELF;
            if ("LOWPASS".equalsIgnoreCase(s)) return BiquadFilter.FilterType.LOWPASS;
            if ("HIGHPASS".equalsIgnoreCase(s)) return BiquadFilter.FilterType.HIGHPASS;
            return BiquadFilter.FilterType.PEAKING;
        }
    }

    public OutputMode defaultMode = OutputMode.TUNED;
    public boolean preserveFundamental = true;
    public boolean preservePwmSignature = true;
    public boolean preserveHarmonicStructure = true;
    public float limiterThreshold = 0.92f;
    public final float[] busGains = new float[SourceBus.COUNT];
    public final List<EqBand> tunedEqBands = new ArrayList<>();

    // Interactive 3-band Low / Mid / High master tone filter (continuous-state Biquad cascade)
    public boolean userEqEnabled = true;
    public float lowEqFreqHz = 185.0f;
    public float lowEqGainDb = 5.2f;
    public float midEqFreqHz = 1000.0f;
    public float midEqQ = 0.90f;
    public float midEqGainDb = 0.0f;
    public float highEqFreqHz = 4000.0f;
    public float highEqGainDb = 0.0f;

    // Interactive stereo reverb processor (zero-allocation Schroeder/Freeverb)
    public boolean reverbEnabled = true;
    public float reverbWet = 0.85f;
    public float reverbRoomSize = 0.70f;
    public float reverbDamping = 0.80f;
    public float reverbWidth = 0.98f;

    public Provenance provenance = Provenance.TUNED;

    public TuningProfile() {
        for (int i = 0; i < busGains.length; i++) {
            busGains[i] = 1.0f;
        }
    }
}
