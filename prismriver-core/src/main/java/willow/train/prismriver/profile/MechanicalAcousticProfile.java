package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

public final class MechanicalAcousticProfile {
    public String profileId;
    public float rotorUnbalanceGain = 0.08f;
    public float bearingOrder1 = 7.2f;
    public float bearingOrder2 = 11.4f;
    public float bearingTonalGain = 0.05f;
    public float mechanicalNoiseGain = 0.07f;

    // Suspension rumble, cooling blower, rail-switch clack, and air compressor
    public float suspensionRumbleGain = 0.24f;
    public float suspensionCutoffHz = 68.0f;
    public float coolingBlowerGain = 0.085f;
    public float coolingBlowerFreqHz = 310.0f;
    public float switchImpactGain = 0.58f;
    public float airCompressorGain = 0.24f;
    public float airCompressorPulseHz = 46.0f;
    public float compressorExhaustGain = 0.42f;

    public float masterGain = 0.24f;
    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "";

    public MechanicalAcousticProfile(String profileId) {
        this.profileId = profileId;
    }
}
