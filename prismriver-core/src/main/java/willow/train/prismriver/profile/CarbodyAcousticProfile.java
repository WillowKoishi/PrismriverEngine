package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

/**
 * v0.2 enhancement: Per-carriage acoustic insulation, structure-borne/airborne/inter-car transfer,
 * driver cab isolation, and optional aerodynamic/auxiliary profile references.
 * Allows players to mix high-insulation EMU coaches, standard coaches, or open cars freely.
 */
public final class CarbodyAcousticProfile {
    public String profileId;
    public float lengthMeters = 25.0f;

    // Passenger cabin 3-path transfer
    /** Ratio of short reflected paths to direct drive sound. Zero bypasses the response. */
    public float underframeReflection = 0;
    /** Distributed exterior air outlets on the auxiliary bus. */
    public float exteriorVentilationGain = 0;
    public float cabinVvvfGain = 0.05f; // Dedicated cabin insulation factor for VVVF electromagnetic whine
    public float structureBorneCutoffHz = 440.0f;
    public float structureBorneGain = 0.27f;
    public float airborneCutoffHz = 1350.0f;
    public float airborneGain = 0.40f;
    public float bodyExcitationCutoffHz = 400.0f;
    public float bodyExcitationGain = 0.30f;

    // Inter-car gangway + structural coupling transfer for adjacent carriages
    public float interCarCutoffHz = 580.0f;
    public float interCarGain = 0.05f;

    // Independent driver cab transfer (never reuses passenger cabin filter)
    public float driverCabLowpassHz = 2100.0f;
    public float driverCabHighpassHz = 55.0f;
    public float driverCabTractionGain = 0.42f;
    public float driverCabAeroGain = 0.58f; // windshield / nose aero more noticeable in cab
    public float driverCabWheelRailGain = 0.36f;

    // Optional aerodynamic & interior direct sources
    public String carbodyAeroProfileRef;
    public String roofEquipmentAeroProfileRef; // optional (e.g. pantograph car only)
    public float interiorAuxiliaryGain = 0.055f;
    public float interiorHvacCenterHz = 240.0f;

    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "";

    public CarbodyAcousticProfile(String profileId) {
        this.profileId = profileId;
    }
}
