package willow.train.prismriver.aggregation;

import willow.train.prismriver.api.TractionMode;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.BogieRuntimeState;
import willow.train.prismriver.physics.MotorState;
import willow.train.prismriver.profile.ExteriorLineSourceConfig;

/**
 * Dominant bogie profile selector and zero-allocation traction cluster aggregator (Section 7.1 + v0.2).
 * Groups powered bogies by (bogieProfileId, tractionMode, frequencyCluster) so wheel-slip,
 * isolated traction units, or mixed-profile bogies are NEVER falsely averaged into an invalid frequency.
 */
public final class TractionClusterAggregator {

    public static final int MAX_CLUSTERS = 4;

    public static final class TractionCluster {
        public String bogieProfileId;
        public TractionMode tractionMode = TractionMode.OFF;
        public final MotorState representativeMotor = new MotorState();
        public int bogieCount;
        /** Incoherent energy-normalized amplitude weight: sqrt(bogieCount). */
        public float energyWeight;
        public float shareOfPowered;
        public boolean isDominant;
        // Spatial span along train (weighted centroid)
        public float centroidX, centroidY, centroidZ;
        public float minX, maxX;
        public float vx, vy, vz;

        void reset() {
            bogieProfileId = null;
            tractionMode = TractionMode.OFF;
            bogieCount = 0;
            energyWeight = 0.0f;
            shareOfPowered = 0.0f;
            isDominant = false;
            centroidX = centroidY = centroidZ = 0.0f;
            vx = vy = vz = 0.0f;
        }
    }

    public final TractionCluster[] clusters = new TractionCluster[MAX_CLUSTERS];
    public int activeClusterCount = 0;

    // Cached dominant profile metadata (recomputed only when topologyVersion changes)
    private VehicleAcousticGraph.TopologySnapshot lastTopology;
    private String dominantProfileId = null;
    private String secondaryProfileId = null;
    private float dominantShare = 0.0f;
    private int totalPoweredInTopology = 0;

    public TractionClusterAggregator() {
        for (int i = 0; i < MAX_CLUSTERS; i++) {
            clusters[i] = new TractionCluster();
        }
    }

    public String getDominantProfileId() { return dominantProfileId; }
    public String getSecondaryProfileId() { return secondaryProfileId; }
    public float getDominantShare() { return dominantShare; }

    /**
     * Recomputes dominant & secondary profile IDs only when vehicle topology changes.
     */
    public void updateTopologyStatsIfNeeded(VehicleAcousticGraph.TopologySnapshot topo) {
        if (topo == null || topo == lastTopology) return;
        lastTopology = topo;
        totalPoweredInTopology = topo.totalPoweredBogies;
        dominantProfileId = null;
        secondaryProfileId = null;
        int bestCount = -1;
        int secondCount = -1;

        String[] keys = topo.poweredProfileKeys;
        int[] vals = topo.poweredProfileValues;
        for (int i = 0; i < keys.length; i++) {
            int c = vals[i];
            if (c > bestCount) {
                secondCount = bestCount;
                secondaryProfileId = dominantProfileId;
                bestCount = c;
                dominantProfileId = keys[i];
            } else if (c > secondCount) {
                secondCount = c;
                secondaryProfileId = keys[i];
            }
        }
        dominantShare = (totalPoweredInTopology > 0 && bestCount > 0)
                ? (float) bestCount / (float) totalPoweredInTopology
                : 0.0f;
    }

    /**
     * Aggregates runtime bogie states into up to {@code cfg.maxTractionClusters} zero-allocation clusters.
     */
    public int aggregate(VehicleAcousticGraph.TopologySnapshot topo, AudioSnapshot snap,
                         ExteriorLineSourceConfig cfg, boolean nearLod) {
        return aggregate(topo, snap, cfg, nearLod, null);
    }

    /** Optional per-bogie routing table, indexed by snapshot slot. */
    public int aggregate(VehicleAcousticGraph.TopologySnapshot topo, AudioSnapshot snap,
                         ExteriorLineSourceConfig cfg, boolean nearLod, int[] routes) {
        updateTopologyStatsIfNeeded(topo);
        activeClusterCount = 0;
        for (int i = 0; i < MAX_CLUSTERS; i++) {
            clusters[i].reset();
        }
        if (snap == null || snap.bogieCount == 0) return 0;

        int maxClusters = Math.min(MAX_CLUSTERS, Math.max(1, cfg.maxTractionClusters));
        float freqTol = Math.max(0.005f, cfg.frequencyClusterTolerance);
        // Spec Section 7.1 three-tier profile selection heuristic at medium/far distance:
        // >= dominantThreshold (80%): dominant only; 50%-80%: dominant + secondary; <50%: keep top primary profiles
        boolean foldAllToDominant = !nearLod && dominantShare >= cfg.dominantThreshold;
        boolean foldMinorToDominant = !nearLod && !foldAllToDominant && dominantShare >= cfg.secondaryThreshold;

        int totalActivePowered = 0;
        for (int i = 0; i < snap.bogieCount; i++) {
            if (routes != null) routes[i] = -1;
            BogieRuntimeState b = snap.bogies[i];
            if (!b.active || !b.powered || b.bogieProfileId == null) continue;
            totalActivePowered++;

            String effectiveProfile = b.bogieProfileId;
            if (cfg.vvvfAggregationEnabled && dominantProfileId != null) {
                if (foldAllToDominant) {
                    effectiveProfile = dominantProfileId;
                } else if (foldMinorToDominant
                        && !effectiveProfile.equals(dominantProfileId)
                        && (secondaryProfileId == null || !effectiveProfile.equals(secondaryProfileId))) {
                    effectiveProfile = dominantProfileId;
                }
            }

            // Try matching an existing cluster by (profileId, tractionMode, frequency tolerance)
            int matchIdx = -1;
            for (int c = 0; c < activeClusterCount; c++) {
                TractionCluster cl = clusters[c];
                if (!effectiveProfile.equals(cl.bogieProfileId)) continue;
                if (b.motor.tractionMode != cl.tractionMode) continue;
                float refFreq = Math.max(2.0f, cl.representativeMotor.statorFreqHz);
                float diff = Math.abs(b.motor.statorFreqHz - cl.representativeMotor.statorFreqHz) / refFreq;
                if (diff <= freqTol) {
                    matchIdx = c;
                    break;
                }
            }

            if (routes != null) {
                routes[i] = matchIdx >= 0 ? matchIdx : (activeClusterCount < maxClusters ? activeClusterCount : 0);
            }
            if (matchIdx >= 0) {
                TractionCluster cl = clusters[matchIdx];
                int n = cl.bogieCount;
                float invNext = 1.0f / (n + 1);
                // Running mean only within matching operating cluster (<=3% spread)
                cl.representativeMotor.mechanicalRpm += (b.motor.mechanicalRpm - cl.representativeMotor.mechanicalRpm) * invNext;
                cl.representativeMotor.statorFreqHz += (b.motor.statorFreqHz - cl.representativeMotor.statorFreqHz) * invNext;
                cl.representativeMotor.slipHz += (b.motor.slipHz - cl.representativeMotor.slipHz) * invNext;
                cl.representativeMotor.torqueNormalized += (b.motor.torqueNormalized - cl.representativeMotor.torqueNormalized) * invNext;
                cl.representativeMotor.fluxNormalized += (b.motor.fluxNormalized - cl.representativeMotor.fluxNormalized) * invNext;
                cl.representativeMotor.modulationIndex += (b.motor.modulationIndex - cl.representativeMotor.modulationIndex) * invNext;
                cl.representativeMotor.speedMps += (b.motor.speedMps - cl.representativeMotor.speedMps) * invNext;

                cl.centroidX += (b.x - cl.centroidX) * invNext;
                cl.centroidY += (b.y - cl.centroidY) * invNext;
                cl.centroidZ += (b.z - cl.centroidZ) * invNext;
                cl.vx += (b.vx - cl.vx) * invNext;
                cl.vy += (b.vy - cl.vy) * invNext;
                cl.vz += (b.vz - cl.vz) * invNext;
                if (b.x < cl.minX) cl.minX = b.x;
                if (b.x > cl.maxX) cl.maxX = b.x;
                cl.bogieCount = n + 1;
            } else if (activeClusterCount < maxClusters) {
                TractionCluster cl = clusters[activeClusterCount++];
                cl.bogieProfileId = effectiveProfile;
                cl.tractionMode = b.motor.tractionMode;
                cl.representativeMotor.copyFrom(b.motor);
                cl.bogieCount = 1;
                cl.centroidX = b.x; cl.centroidY = b.y; cl.centroidZ = b.z;
                cl.minX = b.x; cl.maxX = b.x;
                cl.vx = b.vx; cl.vy = b.vy; cl.vz = b.vz;
                cl.isDominant = effectiveProfile.equals(dominantProfileId);
            }
        }

        // Normalize incoherent energy weights: L_total = 10*log10(sum 10^(L_i/10)) => amplitude ~ sqrt(N_cluster / N_ref)
        float invTotal = totalActivePowered > 0 ? (1.0f / totalActivePowered) : 1.0f;
        for (int c = 0; c < activeClusterCount; c++) {
            TractionCluster cl = clusters[c];
            cl.shareOfPowered = cl.bogieCount * invTotal;
            // Energy-preserving normalization preventing unrealistic loudness bloat with 28+ bogies
            cl.energyWeight = (float) Math.sqrt(cl.shareOfPowered);
        }
        return activeClusterCount;
    }
}
