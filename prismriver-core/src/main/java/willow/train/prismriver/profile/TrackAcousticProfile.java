package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;
import willow.train.prismriver.api.TrackImpactType;

/** Host-selected acoustic response of track features, separate from the vehicle. */
public final class TrackAcousticProfile {
    public final String profileId;
    public float jointGain = 1, insulatedJointGain = 1, fixedFrogGain = 1, movableFrogGain = .5f;
    public float weldGain = .5f, wheelFlatGain = 1, genericGain = 1;
    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "Estimated track response, not measured.";
    public TrackAcousticProfile(String profileId) { this.profileId = profileId; }
    public float gain(TrackImpactType type) {
        float v = switch (type) {
            case JOINT -> jointGain;
            case INSULATED_JOINT -> insulatedJointGain;
            case FIXED_FROG -> fixedFrogGain;
            case MOVABLE_FROG -> movableFrogGain;
            case WELD_IRREGULARITY -> weldGain;
            case WHEEL_FLAT -> wheelFlatGain;
            case GENERIC -> genericGain;
        };
        return Float.isFinite(v) ? Math.max(0, Math.min(2, v)) : 0;
    }
}
