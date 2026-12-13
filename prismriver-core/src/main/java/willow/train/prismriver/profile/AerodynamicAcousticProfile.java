package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

/**
 * Strictly parametric aerodynamic noise profile (never reads vehicle block/mesh geometry).
 */
public final class AerodynamicAcousticProfile {
    public String profileId;
    public float noiseCoefficient = 0.35f;
    public float velocityExponent = 2.65f;
    public float referenceVelocityMps = 100.0f;
    public float lowBandGain = 0.55f;
    public float midBandGain = 0.35f;
    public float highBandGain = 0.18f;
    public float spectralSlope = -0.35f;
    public float turbulenceScale = 0.45f;
    public float vortexStrouhalFactor = 0.0f; // >0 for pantograph / roof equipment narrowband wind tone
    public float vortexGain = .35f; // amplitude of the narrow band, independent of its centre frequency
    /** Exterior collector bay / fairing scatter. Opt in per roof profile. */
    public float roofScatterGain = 0;
    public float bowTailPressureWaveGain = 0.55f; // exterior nose/tail high-speed pressure wave impulse
    public float directivity = 0.25f;
    public float interiorTransmission = 0.22f;
    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "";

    public AerodynamicAcousticProfile(String profileId) {
        this.profileId = profileId;
    }
}
