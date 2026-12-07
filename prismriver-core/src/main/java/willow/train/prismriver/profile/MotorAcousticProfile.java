package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

import java.util.ArrayList;
import java.util.List;

/**
 * Parametric traction motor acoustic configuration.
 * Supports induction traction motors as first-class target, extensible to PMSM.
 */
public final class MotorAcousticProfile {

    public static final class HarmonicEntry {
        public float order;
        public float amplitude;

        public HarmonicEntry(float order, float amplitude) {
            this.order = order;
            this.amplitude = amplitude;
        }
    }

    public String profileId;
    public String motorType = "induction";
    public int polePairs = 2;
    public float ratedPowerKw = 365.0f;
    public float ratedTorqueNm = 1650.0f;
    public float nominalSlipHz = 1.6f;

    // Synthesis feature toggles matching user spec
    public boolean fundamentalFromMotorState = true;
    public boolean harmonicOscillators = true;
    public boolean resonanceFilters = true;
    public boolean loadDependentAmplitude = true;
    public boolean preserveSpectralSignature = true;

    public float loadAmplitudeMin = 0.28f;
    public float loadAmplitudeMax = 1.0f;
    public float loadExponent = 0.72f;
    public float broadbandNoiseGain = 0.035f;
    public float masterGain = 0.42f;

    public final List<HarmonicEntry> baseHarmonics = new ArrayList<>();
    public final List<ModulationStageProfile> modulationStages = new ArrayList<>();
    public final List<ResonancePeakProfile> resonancePeaks = new ArrayList<>();

    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "";

    public MotorAcousticProfile(String profileId) {
        this.profileId = profileId;
    }
}
