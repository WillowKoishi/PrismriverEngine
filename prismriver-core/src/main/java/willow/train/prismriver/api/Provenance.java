package willow.train.prismriver.api;

/**
 * Data credibility and origin classification for every acoustic parameter.
 * Per spec section 12.4, measured, derived, estimated, tuned, and unknown values must never be conflated.
 */
public enum Provenance {
    MEASURED,
    DERIVED,
    ESTIMATED,
    TUNED,
    UNKNOWN;

    public static Provenance fromString(String s, Provenance fallback) {
        if (s == null || s.isBlank()) return fallback;
        try {
            return Provenance.valueOf(s.trim().toUpperCase());
        } catch (IllegalArgumentException e) {
            return fallback;
        }
    }
}
