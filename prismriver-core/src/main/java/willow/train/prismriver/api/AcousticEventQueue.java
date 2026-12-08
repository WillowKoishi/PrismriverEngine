package willow.train.prismriver.api;

/**
 * Bounded single-producer/single-consumer queue. The game thread is the sole producer;
 * UI producers must be marshalled onto it. Events in each epoch must be time ordered.
 * A full queue rejects the new event and counts the rejection, never overwriting unread data.
 * The consumer must finish reading peek() before calling remove().
 */
public final class AcousticEventQueue {
    private final WheelRailImpactEvent[] slots;
    private volatile long readSequence, writeSequence;
    private volatile long dropped, outOfOrder;
    private volatile int highWaterMark;
    private long lastEpoch = Long.MIN_VALUE, lastTimestamp = Long.MIN_VALUE;

    public AcousticEventQueue(int capacity) {
        if (capacity < 1) throw new IllegalArgumentException("capacity must be positive");
        slots = new WheelRailImpactEvent[capacity];
        for (int i = 0; i < capacity; i++) slots[i] = new WheelRailImpactEvent();
    }

    /** Producer thread only. */
    public boolean offer(WheelRailImpactEvent event) {
        if (event == null || event.type == null || event.railSideMask == 0
                || !Float.isFinite(event.speedMps) || !Float.isFinite(event.severity)
                || !Double.isFinite(event.x) || !Double.isFinite(event.y) || !Double.isFinite(event.z)
                || !Float.isFinite(event.vx) || !Float.isFinite(event.vy) || !Float.isFinite(event.vz)) {
            throw new IllegalArgumentException("invalid impact event");
        }
        if (event.sessionEpoch < lastEpoch || (event.sessionEpoch == lastEpoch && event.timestampNanos < lastTimestamp)) {
            outOfOrder++;
            return false;
        }
        long write = writeSequence;
        long size = write - readSequence;
        if (size >= slots.length) { dropped++; return false; }
        slots[(int) (write % slots.length)].copyFrom(event);
        lastEpoch = event.sessionEpoch;
        lastTimestamp = event.timestampNanos;
        int occupancy = (int) size + 1;
        if (occupancy > highWaterMark) highWaterMark = occupancy;
        writeSequence = write + 1; // volatile release publishes the fully copied slot
        return true;
    }

    /** Consumer thread only; returned slot becomes invalid after remove(). */
    public WheelRailImpactEvent peek() {
        long read = readSequence;
        return read == writeSequence ? null : slots[(int) (read % slots.length)];
    }

    /** Consumer thread only. */
    public void remove() { if (readSequence != writeSequence) readSequence++; }
    public int capacity() { return slots.length; }
    public int size() { return (int) Math.max(0, Math.min(slots.length, writeSequence - readSequence)); }
    public long droppedCount() { return dropped; }
    public long outOfOrderCount() { return outOfOrder; }
    public int highWaterMark() { return highWaterMark; }
}
