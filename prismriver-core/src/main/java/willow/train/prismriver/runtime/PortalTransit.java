package willow.train.prismriver.runtime;

import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.AudioSnapshot;

/**
 * When the host supplies the environment at the nose, follow the boundaries in
 * distance, not elapsed seconds. A short tunnel may fit entirely between cars.
 * Keep recent boundaries so changing seats mid-train needs no new trigger.
 */
final class PortalTransit {
    private final double[] boundary = new double[32];
    private final EnvironmentType[] before = new EnvironmentType[boundary.length];
    private int next, count;
    private double distance;
    private EnvironmentType last;
    private VehicleAcousticGraph.TopologySnapshot layout;
    private long epoch;

    EnvironmentType local(AudioSnapshot snap, VehicleAcousticGraph.TopologySnapshot graph,
                          EnvironmentType atHead, float dt) {
        if (!snap.environmentAtTrainHead || snap.carriageCount == 0) {
            last = null;
            return atHead;
        }
        if (last == null || layout != graph || epoch != snap.sessionEpoch) {
            layout = graph;
            epoch = snap.sessionEpoch;
            next = count = 0;
            distance = 0;
        } else {
            if (!snap.simulationPaused) distance += Math.abs(snap.trainSpeedMps) * dt;
            if (last != atHead && !snap.simulationPaused && Math.abs(snap.trainSpeedMps) < .1f) {
                // An environment selected at rest is a scene change.
                next = count = 0;
            } else if (last != atHead) {
                boundary[next] = distance;
                before[next] = last;
                next = (next + 1) % boundary.length;
                count = Math.min(count + 1, boundary.length);
            }
        }
        last = atHead;
        if (snap.listener.type != ListenerType.PASSENGER_CABIN) return atHead;

        int car = Math.min(snap.carriageCount - 1, Math.max(0, snap.listener.carriageIndex));
        double position = distance - graph.centerFromHead[car];
        EnvironmentType local = atHead;
        for (int i = 1; i <= count; i++) {
            int slot = (next - i + boundary.length) % boundary.length;
            if (position >= boundary[slot]) break;
            local = before[slot];
        }
        return local != EnvironmentType.TUNNEL && atHead != EnvironmentType.TUNNEL ? atHead : local;
    }
}
