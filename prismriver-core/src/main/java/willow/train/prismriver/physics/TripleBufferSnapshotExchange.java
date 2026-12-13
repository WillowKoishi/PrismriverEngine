package willow.train.prismriver.physics;

import java.util.concurrent.atomic.AtomicInteger;

/**
 * Wait-free, zero-allocation SPSC Triple Buffer for exchanging AudioSnapshot instances
 * from the Minecraft game thread (writer) to the real-time audio thread (reader).
 * Neither thread ever blocks or allocates during snapshot hand-off.
 */
public final class TripleBufferSnapshotExchange {

    private final AudioSnapshot[] slots;
    // Packed atomic state: bits [0..1] = readySlotIndex (0..2), bit [2] = hasNewData
    private final AtomicInteger sharedState;
    private int writeIndex;
    private int readIndex;

    public TripleBufferSnapshotExchange(int maxCarriages, int maxBogies) {
        this.slots = new AudioSnapshot[]{
                new AudioSnapshot(maxCarriages, maxBogies),
                new AudioSnapshot(maxCarriages, maxBogies),
                new AudioSnapshot(maxCarriages, maxBogies)
        };
        this.writeIndex = 0;
        this.readIndex = 2;
        this.sharedState = new AtomicInteger(1); // spare slot = 1, dirty = 0
    }

    /**
     * Writer (Game Thread): obtains the private writable snapshot slot.
     */
    public AudioSnapshot beginWrite() {
        AudioSnapshot slot = slots[writeIndex];
        // New optional fields must not leak from a previously used triple-buffer slot.
        for (int i = 0; i < slot.bogies.length; i++) {
            slot.bogies[i].brake.reset();
            slot.bogies[i].stableId = 0;
        }
        for (int i = 0; i < slot.carriages.length; i++) slot.carriages[i].brakeActuator.reset();
        slot.sessionEpoch = 0;
        slot.simulationPaused = false;
        slot.environmentAtTrainHead = false;
        return slot;
    }

    /**
     * Writer (Game Thread): atomically publishes the filled write slot and acquires a new free write slot.
     */
    public void commitWrite() {
        slots[writeIndex].valid = true;
        int nextShared = (writeIndex & 0x3) | 0x4; // mark dirty
        int prev = sharedState.getAndSet(nextShared);
        writeIndex = prev & 0x3;
    }

    /**
     * Reader (Audio Thread): wait-free acquires the most recently published snapshot (or keeps current if unchanged).
     */
    public AudioSnapshot acquireLatestRead() {
        int current = sharedState.get();
        if ((current & 0x4) != 0) {
            // Swap our read slot into sharedState with dirty=0
            int prev = sharedState.getAndSet(readIndex & 0x3);
            readIndex = prev & 0x3;
        }
        return slots[readIndex];
    }
}
