package willow.train.prismriver.api;

/**
 * Game-thread helper for scanning real features or an explicitly enabled uniform demo track.
 * Collect all wheelsets for a tick, then drain: insertion ordering ensures one SPSC time order.
 * The host supplies track-mileage and axle positions; this class never accesses the world.
 */
public final class TrackCrossingCollector {
    public static final class AxleSweep {
        /** Identity, material/type, severity and optional physics for this wheelset. */
        public final WheelRailImpactEvent template = new WheelRailImpactEvent();
        public double s0, s1, x0, y0, z0, x1, y1, z1;
        public long time0Nanos, time1Nanos;
        public boolean relocated;
    }
    private final WheelRailImpactEvent[] events;
    private int size, drainIndex;
    private long epoch, revision, nextEventId, overflowCount;

    public TrackCrossingCollector(int capacity) {
        if (capacity < 1) throw new IllegalArgumentException("capacity must be positive");
        events = new WheelRailImpactEvent[capacity];
        for (int i = 0; i < capacity; i++) events[i] = new WheelRailImpactEvent();
    }
    /** Call only after the previous batch was drained or deliberately abandoned. */
    public void begin(long epoch, long revision, long firstEventId) {
        this.epoch = epoch; this.revision = revision; nextEventId = firstEventId; size = drainIndex = 0;
    }
    public long nextEventId() { return nextEventId; }
    public long overflowCount() { return overflowCount; }
    public int size() { return size - drainIndex; }

    /** Distances and ids are host track features; input order is unrestricted. */
    public void addFeatures(AxleSweep sweep, double[] positions, long[] featureIds, int count) {
        if (positions == null || featureIds == null || count < 0 || count > positions.length || count > featureIds.length)
            throw new IllegalArgumentException("feature arrays");
        if (!valid(sweep)) return;
        for (int i = 0; i < count; i++) add(sweep, positions[i], featureIds[i]);
    }
    /** Optional Studio/demo only; no virtual joints are generated unless explicitly called. */
    public void addUniformJoints(AxleSweep sweep, double spacingMeters) {
        if (!valid(sweep) || !Double.isFinite(spacingMeters) || spacingMeters <= 0) return;
        double min = Math.min(sweep.s0, sweep.s1), max = Math.max(sweep.s0, sweep.s1);
        long first = (long) Math.ceil(min / spacingMeters), last = (long) Math.floor(max / spacingMeters);
        if (last < first) return;
        // Bound producer work even if supplied with a pathological sweep.
        if ((double) last - first > events.length * 4.0) { overflowCount++; return; }
        for (long k = first; k <= last; k++) { add(sweep, k * spacingMeters, k); if (k == Long.MAX_VALUE) break; }
    }
    /** Trigger a flat at each full wheel revolution, using actual unwrapped wheel angles in radians. */
    public void addWheelFlat(AxleSweep sweep, double angle0, double angle1) {
        if (!validCoordinates(sweep) || !Double.isFinite(angle0) || !Double.isFinite(angle1) || angle0 == angle1) return;
        double turn = 2 * Math.PI, min = Math.min(angle0, angle1), max = Math.max(angle0, angle1);
        long first = (long) Math.ceil(min / turn), last = (long) Math.floor(max / turn);
        if (last < first) return;
        if ((double) last - first > events.length * 4.0) { overflowCount++; return; }
        for (long k = first; k <= last; k++) {
            double angle = k * turn;
            boolean crossed = angle1 > angle0 ? angle > angle0 && angle <= angle1 : angle < angle0 && angle >= angle1;
            if (crossed) addFraction(sweep, (angle - angle0) / (angle1 - angle0), k, TrackImpactType.WHEEL_FLAT);
            if (k == Long.MAX_VALUE) break;
        }
    }
    private static boolean valid(AxleSweep s) {
        return validCoordinates(s) && Double.isFinite(s.s0) && Double.isFinite(s.s1) && s.s0 != s.s1;
    }
    private static boolean validCoordinates(AxleSweep s) {
        return s != null && !s.relocated && Double.isFinite(s.x0) && Double.isFinite(s.y0) && Double.isFinite(s.z0)
                && Double.isFinite(s.x1) && Double.isFinite(s.y1) && Double.isFinite(s.z1)
                && s.time1Nanos >= s.time0Nanos;
    }
    private void add(AxleSweep s, double at, long featureId) {
        if (!Double.isFinite(at)) return;
        boolean crossed = s.s1 > s.s0 ? at > s.s0 && at <= s.s1 : at < s.s0 && at >= s.s1;
        if (!crossed) return;
        addFraction(s, (at - s.s0) / (s.s1 - s.s0), featureId, s.template.type);
    }
    private void addFraction(AxleSweep s, double fraction, long featureId, TrackImpactType type) {
        // A shared bogie visited via two cars is the same physical wheelset/feature.
        if (s.template.bogieId != 0) for (int i = 0; i < size; i++) {
            WheelRailImpactEvent existing = events[i];
            if (existing.bogieId == s.template.bogieId && existing.axleIndex == s.template.axleIndex
                    && existing.trackFeatureId == featureId && existing.type == type) return;
        }
        if (size == events.length) { overflowCount++; return; }
        WheelRailImpactEvent e = events[size]; e.copyFrom(s.template);
        e.type = type; e.sessionEpoch = epoch; e.topologyRevision = revision; e.trackFeatureId = featureId; e.eventId = nextEventId++;
        e.timestampNanos = s.time0Nanos + Math.round((s.time1Nanos - s.time0Nanos) * fraction);
        e.x = s.x0 + (s.x1 - s.x0) * fraction; e.y = s.y0 + (s.y1 - s.y0) * fraction;
        e.z = s.z0 + (s.z1 - s.z0) * fraction;
        int i = size++;
        while (i > 0 && events[i - 1].timestampNanos > e.timestampNanos) { events[i] = events[i - 1]; i--; }
        events[i] = e;
    }
    /** Stops on queue full; remaining events can be retried before beginning another batch. */
    public int drainTo(AcousticEventQueue queue) {
        int sent = 0;
        while (drainIndex < size && queue.offer(events[drainIndex])) { drainIndex++; sent++; }
        return sent;
    }
}
