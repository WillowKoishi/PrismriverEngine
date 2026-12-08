package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

public final class BogieAcousticProfile {
    public String profileId;
    public int motorCount = 2;
    public String motorProfileRef;
    public String gearboxProfileRef;
    public String mechanicalProfileRef;
    public String wheelRailProfileRef;
    public String brakeProfileRef;
    public String aeroProfileRef; // optional
    public float radiationGain = 1.0f;
    public float directivityForwardBias = 0.1f;
    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "";

    public BogieAcousticProfile(String profileId) {
        this.profileId = profileId;
    }
}
