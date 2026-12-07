package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

public final class ResonancePeakProfile {
    public float centerFreqHz;
    public float q;
    public float gainDb;
    public Provenance provenance;
    public String note;

    public ResonancePeakProfile(float centerFreqHz, float q, float gainDb, Provenance provenance, String note) {
        this.centerFreqHz = centerFreqHz;
        this.q = q;
        this.gainDb = gainDb;
        this.provenance = provenance;
        this.note = note == null ? "" : note;
    }
}
