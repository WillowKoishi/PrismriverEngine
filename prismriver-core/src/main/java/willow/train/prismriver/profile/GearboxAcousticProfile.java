package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

public final class GearboxAcousticProfile {
    public String profileId;
    public int pinionTeeth = 29;
    public int gearTeeth = 88;
    public float gearRatio = 88.0f / 29.0f;
    public float harmonic1Gain = 0.22f;
    public float harmonic2Gain = 0.09f;
    public float harmonic3Gain = 0.035f;
    public float loadGainMin = 0.18f; // coasting residual mesh whine
    public float loadGainMax = 1.0f;
    public float housingResonanceHz = 1320.0f;
    public float housingResonanceQ = 3.2f;
    public float housingResonanceDb = 5.5f;
    public float masterGain = 0.25f;
    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "";

    public GearboxAcousticProfile(String profileId) {
        this.profileId = profileId;
    }
}
