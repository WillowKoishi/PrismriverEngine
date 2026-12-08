package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

/** Vehicle-level impact calibration. When absent, legacy switchImpactGain is used. */
public final class WheelRailImpactProfile {
    public volatile float masterGain = 1.35f;
    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "Estimated; not an empirical contact-force model.";
}
