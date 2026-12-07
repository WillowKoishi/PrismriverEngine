package willow.train.prismriver.api;

/**
 * Reusable struct holding continuous switches and monotonic event trigger counters
 * for special mechanical, electrical, wheel-rail, and tunnel pressure effects.
 * Zero heap allocation; safely passed inside AudioSnapshot or via PrismriverEngine convenience methods.
 */
public final class AcousticEventState {
    // Continuous switches & intensity controls
    public boolean airCompressorEnabled = false;
    public boolean tractionBlowerEnabled = true;
    public float curveFlangeIntensity = 0.0f; // [0, 1] driven by track curvature / lateral creep

    // Monotonic trigger counters (increment to fire an event without allocating objects)
    public int switchImpactSeq = 0;
    public float switchImpactIntensity = 1.0f;

    public int pantographArcSeq = 0;
    public float pantographArcIntensity = 1.0f;

    public int tunnelPortalSeq = 0;
    public boolean tunnelPortalEntering = true;
    public float tunnelPortalSpeedMps = 80.0f;

    public void copyFrom(AcousticEventState src) {
        this.airCompressorEnabled = src.airCompressorEnabled;
        this.tractionBlowerEnabled = src.tractionBlowerEnabled;
        this.curveFlangeIntensity = src.curveFlangeIntensity;
        this.switchImpactSeq = src.switchImpactSeq;
        this.switchImpactIntensity = src.switchImpactIntensity;
        this.pantographArcSeq = src.pantographArcSeq;
        this.pantographArcIntensity = src.pantographArcIntensity;
        this.tunnelPortalSeq = src.tunnelPortalSeq;
        this.tunnelPortalEntering = src.tunnelPortalEntering;
        this.tunnelPortalSpeedMps = src.tunnelPortalSpeedMps;
    }
}
