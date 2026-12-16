package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

/** Estimated, vehicle-configurable synthesis parameters. NONE is the safe default. */
public final class BrakeAcousticProfile {
    public enum Type { NONE, DISC, TREAD_CAST_IRON, TREAD_COMPOSITE, GENERIC_FRICTION }
    public enum Actuator { NONE, PNEUMATIC, VACUUM, HYDRAULIC, MECHANICAL, GENERIC }
    public final String profileId;
    public Type type = Type.NONE;
    public Actuator actuator = Actuator.NONE;
    public float discRadiusM = 0.25f, wheelRadiusM = 0.43f, referencePowerW = 500000.0f;
    public float frictionGain = 0.10f, groanGain = 0.025f;
    public volatile float squealGain = 0.025f;
    public float squealRatePerSecond = 0.35f, actuatorGain = 0.10f;
    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "Estimated acoustic parameters; not measured vehicle data.";
    public BrakeAcousticProfile(String profileId) { this.profileId = profileId; }
}
