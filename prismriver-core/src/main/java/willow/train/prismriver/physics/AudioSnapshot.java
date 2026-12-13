package willow.train.prismriver.physics;

import willow.train.prismriver.api.AcousticEventState;
import willow.train.prismriver.api.ListenerContext;

/**
 * Pre-allocated snapshot exchanged lock-free between the game/simulation thread and the audio render thread.
 */
public final class AudioSnapshot {
    public final CarriageRuntimeState[] carriages;
    public final BogieRuntimeState[] bogies;
    public final ListenerContext listener = new ListenerContext();
    public final AcousticEventState events = new AcousticEventState();

    public int carriageCount;
    public int bogieCount;
    /** Increment on world change, relocation or simulation clock reset. */
    public long sessionEpoch;
    public boolean simulationPaused;
    /** Opt in when the environment is reported at the nose instead of the listener. */
    public boolean environmentAtTrainHead;
    public long topologyVersion;
    public long timestampNanos;
    public float trainSpeedMps;
    public boolean valid;

    public AudioSnapshot(int maxCarriages, int maxBogies) {
        this.carriages = new CarriageRuntimeState[maxCarriages];
        for (int i = 0; i < maxCarriages; i++) {
            this.carriages[i] = new CarriageRuntimeState();
        }
        this.bogies = new BogieRuntimeState[maxBogies];
        for (int i = 0; i < maxBogies; i++) {
            this.bogies[i] = new BogieRuntimeState();
        }
    }
}
