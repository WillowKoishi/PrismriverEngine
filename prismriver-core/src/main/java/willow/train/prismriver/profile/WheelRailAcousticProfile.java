package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

public final class WheelRailAcousticProfile {
    public String profileId;
    public float wheelDiameterMeters = 0.86f;
    public float roughnessLevel = 0.55f;
    /** Estimated vibration level decay along the rail in the mid band, dB/m. */
    public float railDecayDbPerMeter = 0.45f;
    /** Effective rail seat parameters for the compact loaded span. Estimates. */
    public float supportSpacingMeters = .625f;
    public float padStiffnessMNPerMeter = 200;
    public float velocityExponent = 1.45f;
    public float referenceVelocityMps = 80.0f;
    public float lowBandGain = 0.45f;
    public float midBandGain = 0.35f;
    public float highBandGain = 0.18f;
    public float railJointSpacingMeters = 25.0f;
    public float railJointStrength = 0.12f; // low on CWR high-speed slab track

    // Curve wheel-flange squeal (inharmonic wheel-web bending modes)
    public float flangeSquealGain = 0.36f;
    public float flangeSquealFreq1Hz = 2680.0f;
    public float flangeSquealFreq2Hz = 3940.0f;
    public float flangeSquealFreq3Hz = 4820.0f;

    public float masterGain = 0.38f;
    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "";

    public WheelRailAcousticProfile(String profileId) {
        this.profileId = profileId;
    }
}
