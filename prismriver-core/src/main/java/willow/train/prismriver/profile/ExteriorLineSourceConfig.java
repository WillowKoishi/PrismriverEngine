package willow.train.prismriver.profile;

import willow.train.prismriver.api.DopplerMode;
import willow.train.prismriver.api.Provenance;

/**
 * Exterior dominant bogie aggregation and finite moving line source configuration.
 */
public final class ExteriorLineSourceConfig {
    public boolean vvvfAggregationEnabled = true;
    public float dominantThreshold = 0.80f;
    public float secondaryThreshold = 0.50f;
    public float frequencyClusterTolerance = 0.03f; // 3% freq spread allowed inside one traction cluster
    public int maxTractionClusters = 3;

    public boolean lineSourceEnabled = true;
    public DopplerMode defaultDopplerMode = DopplerMode.HYBRID;

    /** Pressure reflection coefficient at low frequencies. Zero disables the image path. */
    public float groundReflectionGain = 0.44f;
    /** Legacy JSON fields kept for round-trip compatibility. Sites now follow the graph. */
    public int lodNearSegments;
    public int lodMediumSegments;
    public int lodFarSegments;
    public float nearToMediumDistMeters = 65.0f;
    public float mediumToFarDistMeters = 160.0f;
    public float cullDistMeters = 360.0f;
    public float lodHysteresisMeters = 10.0f;

    // Effective acoustic source radius preventing near-field 1/r singularity
    public float minEffectiveRadiusMeters = 1.5f;
    public float referenceDistanceMeters = 7.5f;
    public float airAbsorptionCutoffNearHz = 18000.0f;
    public float airAbsorptionCutoffFarHz = 2600.0f;
    public float occlusionAttenuation = 0.65f;

    // Dedicated exterior stationary-listener speed-regime acoustic balance:
    // Low speed -> VVVF + mechanical + gearbox dominate; High speed -> aero + wheel-rail overpower/mask VVVF
    public float exteriorEmLowSpeedGain = 1.02f;
    public float exteriorEmRolloffStartKmh = 35.0f;
    public float exteriorEmRolloffEndKmh = 85.0f;
    public float exteriorEmHighSpeedFloor = 0.008f;
    public float exteriorMechGain = 1.35f;
    public float exteriorGearboxGain = 1.20f;
    public float exteriorWheelRailGain = 4.00f;
    public float exteriorAeroGain = 5.00f;
    /** Linear source weights before distance attenuation. Defaults preserve older JSON files. */
    public float exteriorGapGain = .23f;
    public float exteriorPantographGain = .86f;
    public float exteriorCarPassModulationDepth = 0.11f;
    /** Negative keeps the previous shared head, tail and car accent control. */
    public float exteriorEndPassModulationDepth = -1;
    /** Scales exterior Doppler pitch excursion [0.0 = off, 1.0 = full point-source theoretical]. */
    public float exteriorDopplerStrength = 0.25f;

    public Provenance provenance = Provenance.ESTIMATED;
}
