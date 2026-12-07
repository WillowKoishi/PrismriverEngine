package willow.train.prismriver.graph;

import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.CarriageRuntimeState;

/**
 * Zero-allocation local cabin VVVF source resolver (Section 6.2 + v0.2 dual constraint).
 * Resolves only the listener's own carriage plus adjacent carriages bounded by BOTH
 * topological hop limit and physical distance limit, guaranteeing O(1) cost even on 128-car consists.
 */
public final class LocalSourceResolver {

    public static final int MAX_RESOLVED_CARRIAGES = 8;

    public final int[] resolvedCarriageIndices = new int[MAX_RESOLVED_CARRIAGES];
    public final int[] resolvedHopDistance = new int[MAX_RESOLVED_CARRIAGES];
    public int resolvedCount = 0;

    // Pre-allocated BFS workspace (zero allocation on audio thread)
    private final int[] bfsQueueCar = new int[MAX_RESOLVED_CARRIAGES * 2];
    private final int[] bfsQueueHop = new int[MAX_RESOLVED_CARRIAGES * 2];
    private final int[] visitedStamp;
    private int currentStamp = 1;

    public LocalSourceResolver(int maxCarriages) {
        this.visitedStamp = new int[Math.max(16, maxCarriages)];
    }

    /**
     * Resolves current carriage (hop=0) and adjacent coupled carriages within
     * {@code maxHops} and {@code maxDistanceMeters}.
     */
    public int resolve(VehicleAcousticGraph.TopologySnapshot topo, AudioSnapshot snap,
                       int listenerCarriageIndex, int maxHops, float maxDistanceMeters) {
        resolvedCount = 0;
        if (topo == null || listenerCarriageIndex < 0 || listenerCarriageIndex >= topo.carriageCount
                || listenerCarriageIndex >= snap.carriageCount) {
            return 0;
        }

        currentStamp++;
        if (currentStamp == Integer.MAX_VALUE) {
            for (int i = 0; i < visitedStamp.length; i++) visitedStamp[i] = 0;
            currentStamp = 1;
        }

        CarriageRuntimeState origin = snap.carriages[listenerCarriageIndex];
        float maxDistSq = maxDistanceMeters * maxDistanceMeters;

        int head = 0, tail = 0;
        bfsQueueCar[tail] = listenerCarriageIndex;
        bfsQueueHop[tail] = 0;
        tail++;
        if (listenerCarriageIndex < visitedStamp.length) {
            visitedStamp[listenerCarriageIndex] = currentStamp;
        }

        while (head < tail && resolvedCount < MAX_RESOLVED_CARRIAGES) {
            int carIdx = bfsQueueCar[head];
            int hop = bfsQueueHop[head];
            head++;

            resolvedCarriageIndices[resolvedCount] = carIdx;
            resolvedHopDistance[resolvedCount] = hop;
            resolvedCount++;

            if (hop >= maxHops) {
                continue;
            }
            int[] neighbors = topo.adjacentCarriages[carIdx];
            for (int i = 0; i < neighbors.length; i++) {
                int nb = neighbors[i];
                if (nb < 0 || nb >= topo.carriageCount || nb >= snap.carriageCount) continue;
                if (nb < visitedStamp.length && visitedStamp[nb] == currentStamp) continue;

                // Dual constraint: allow immediate hop=1 OR short-car multi-hop within distance threshold
                CarriageRuntimeState nbState = snap.carriages[nb];
                float dx = nbState.x - origin.x;
                float dy = nbState.y - origin.y;
                float dz = nbState.z - origin.z;
                float distSq = dx * dx + dy * dy + dz * dz;
                if (hop == 0 || distSq <= maxDistSq) {
                    if (nb < visitedStamp.length) {
                        visitedStamp[nb] = currentStamp;
                    }
                    if (tail < bfsQueueCar.length) {
                        bfsQueueCar[tail] = nb;
                        bfsQueueHop[tail] = hop + 1;
                        tail++;
                    }
                }
            }
        }
        return resolvedCount;
    }
}
