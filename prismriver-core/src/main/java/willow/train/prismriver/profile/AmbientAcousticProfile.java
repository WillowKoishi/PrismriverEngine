package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

/**
 * Parametric ambient environment, natural wind bed, viaduct/barrier/tunnel acoustics,
 * and tunnel portal ear-pressure response profile.
 */
public final class AmbientAcousticProfile {
    public String profileId;
    public float openFieldFloorGain = 0.032f;
    public float naturalWindGain = 0.15f;
    public float interiorAmbientTransmission = 0.14f;

    // Viaduct concrete box-girder structural resonance
    public float viaductResonanceHz = 74.0f;
    public float viaductRumbleGain = 0.35f;

    // Trackside noise barrier reflection
    public float noiseBarrierReflectionGain = 0.35f;
    public float noiseBarrierCenterHz = 1450.0f;

    // Tunnel enclosed pressure roar & portal ear-pressure sensation
    public float tunnelAeroBoost = 1.65f;
    public float tunnelEnclosedRoarGain = 0.30f;
    public float tunnelPortalBoomGain = 1.04f;
    public float tunnelEarPressureDepth = 0.57f; // 0..1 temporary high-frequency ear damping depth
    public float tunnelEarPressureRecoverySec = 1.18f;

    // Pantograph detachment arc gain
    public float pantographArcGain = 0.04f;

    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "";

    public AmbientAcousticProfile(String profileId) {
        this.profileId = profileId;
    }
}
