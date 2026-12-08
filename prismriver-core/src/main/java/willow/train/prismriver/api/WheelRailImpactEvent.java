package willow.train.prismriver.api;

/**
 * One wheelset crossing. Mutable so a producer can reuse it; offerImpact copies its fields.
 * Time is simulation nanoseconds in the same clock domain as AudioSnapshot.timestampNanos.
 * Unknown optional measurements use NaN, not zero. Coordinates are world-space metres.
 */
public final class WheelRailImpactEvent {
    public long sessionEpoch, eventId, timestampNanos, topologyRevision;
    public long bogieId, trackFeatureId;
    public int carriageIndex = -1, axleIndex, railSideMask = 3;
    public TrackImpactType type = TrackImpactType.GENERIC;
    public String trackProfileRef; // optional preset reference; immutable String lifetime through consumption
    public float speedMps, severity = 1.0f;
    public float effectiveUnsprungMassKg = Float.NaN;
    public float discontinuityHeightM = Float.NaN, discontinuityLengthM = Float.NaN;
    public double x, y, z;
    public float vx, vy, vz;

    public void copyFrom(WheelRailImpactEvent e) {
        sessionEpoch = e.sessionEpoch; eventId = e.eventId; timestampNanos = e.timestampNanos;
        topologyRevision = e.topologyRevision; bogieId = e.bogieId; trackFeatureId = e.trackFeatureId; carriageIndex = e.carriageIndex;
        axleIndex = e.axleIndex; railSideMask = e.railSideMask; type = e.type; trackProfileRef = e.trackProfileRef;
        speedMps = e.speedMps; severity = e.severity;
        effectiveUnsprungMassKg = e.effectiveUnsprungMassKg;
        discontinuityHeightM = e.discontinuityHeightM; discontinuityLengthM = e.discontinuityLengthM;
        x = e.x; y = e.y; z = e.z; vx = e.vx; vy = e.vy; vz = e.vz;
    }
}
