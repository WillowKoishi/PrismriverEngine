package willow.train.prismriver.api;

/**
 * Acoustic surroundings / track environment state.
 * Affects ambient soundscape, bridge/barrier/tunnel acoustics, and triggers tunnel portal pressure waves.
 */
public enum EnvironmentType {
    /** Open countryside / ballastless slab track with natural wind bed. */
    OPEN_FIELD,
    /** Elevated concrete box-girder viaduct adding low-frequency structural bridge resonance. */
    VIADUCT,
    /** Trackside acoustic noise barriers adding mid-high reflected energy. */
    NOISE_BARRIER,
    /** Semi-enclosed high-speed railway station platform canopy (canopy reflection + viaduct undertone). */
    STATION_PLATFORM,
    /** Enclosed railway tunnel boosting aerodynamic pressure wash and low-mid enclosed roar. */
    TUNNEL;

    public static EnvironmentType fromString(String s, EnvironmentType fallback) {
        if (s == null || s.isBlank()) return fallback;
        try {
            return EnvironmentType.valueOf(s.trim().toUpperCase());
        } catch (IllegalArgumentException e) {
            return fallback;
        }
    }
}
