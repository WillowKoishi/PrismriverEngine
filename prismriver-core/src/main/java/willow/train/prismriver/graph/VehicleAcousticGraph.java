package willow.train.prismriver.graph;

import willow.train.prismriver.profile.VehiclePreset;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Vehicle assembly connection topology graph (Section 3.5).
 * Uses explicit coupling edges (supporting splits, recoupling, branching, or non-linear formations)
 * and publishes a flat, immutable, zero-allocation {@link TopologySnapshot} whenever structure changes.
 */
public final class VehicleAcousticGraph {

    public static final class CarriageNode {
        public final int index;
        public final String carriageId;
        public String carbodyProfileId;
        public float lengthMeters;
        public boolean hasRoofEquipment;
        public boolean roofRaised;
        public final List<Integer> bogieIndices = new ArrayList<>();

        public CarriageNode(int index, String carriageId, String carbodyProfileId, float lengthMeters, boolean hasRoofEquipment) {
            this.index = index;
            this.carriageId = carriageId;
            this.carbodyProfileId = carbodyProfileId;
            this.lengthMeters = lengthMeters;
            this.hasRoofEquipment = hasRoofEquipment;
            this.roofRaised = hasRoofEquipment;
        }
    }

    public static final class BogieNode {
        public final int index;
        public final String bogieId;
        public final int carriageIndex;
        public float localOffsetMeters;
        public String bogieProfileId;
        public String driveGroupId;
        public boolean powered;

        public BogieNode(int index, String bogieId, int carriageIndex, float localOffsetMeters,
                         String bogieProfileId, String driveGroupId, boolean powered) {
            this.index = index;
            this.bogieId = bogieId;
            this.carriageIndex = carriageIndex;
            this.localOffsetMeters = localOffsetMeters;
            this.bogieProfileId = bogieProfileId;
            this.driveGroupId = driveGroupId;
            this.powered = powered;
        }
    }

    public static final class DriveGroupNode {
        public final String driveGroupId;
        public final int mountCarriageIndex;
        public final float localOffsetMeters;
        public final List<Integer> controlledBogieIndices = new ArrayList<>();

        public DriveGroupNode(String driveGroupId, int mountCarriageIndex, float localOffsetMeters) {
            this.driveGroupId = driveGroupId;
            this.mountCarriageIndex = mountCarriageIndex;
            this.localOffsetMeters = localOffsetMeters;
        }
    }

    /**
     * Immutable flat-array topology snapshot safe for lock-free reading on the audio thread.
     */
    public static final class TopologySnapshot {
        public final long version;
        public final int carriageCount;
        public final int bogieCount;
        public final int[][] adjacentCarriages;
        public final int[][] carriageBogies;
        public final float[] carriageLengths;
        public final float[] centerFromHead;
        public final float trainLength;
        public final String[] bogieProfileIds;
        public final boolean[] bogiePowered;
        public final int[] bogieCarriageIndex;
        public final Map<String, Integer> poweredProfileCounts;
        public final String[] poweredProfileKeys;
        public final int[] poweredProfileValues;
        public final int totalPoweredBogies;

        TopologySnapshot(long version, int carriageCount, int bogieCount,
                         int[][] adjacentCarriages, int[][] carriageBogies,
                         float[] carriageLengths, String[] bogieProfileIds,
                         boolean[] bogiePowered, int[] bogieCarriageIndex,
                         Map<String, Integer> poweredProfileCounts, int totalPoweredBogies) {
            this.version = version;
            this.carriageCount = carriageCount;
            this.bogieCount = bogieCount;
            this.adjacentCarriages = adjacentCarriages;
            this.carriageBogies = carriageBogies;
            this.carriageLengths = carriageLengths;
            centerFromHead = new float[carriageCount];
            float distance = 0;
            for (int i = 0; i < carriageCount; i++) {
                centerFromHead[i] = distance + carriageLengths[i] * 0.5f;
                distance += carriageLengths[i];
            }
            trainLength = distance;
            this.bogieProfileIds = bogieProfileIds;
            this.bogiePowered = bogiePowered;
            this.bogieCarriageIndex = bogieCarriageIndex;
            this.poweredProfileCounts = Collections.unmodifiableMap(poweredProfileCounts);
            this.poweredProfileKeys = new String[poweredProfileCounts.size()];
            this.poweredProfileValues = new int[poweredProfileCounts.size()];
            int pk = 0;
            for (Map.Entry<String, Integer> e : poweredProfileCounts.entrySet()) {
                this.poweredProfileKeys[pk] = e.getKey();
                this.poweredProfileValues[pk] = e.getValue();
                pk++;
            }
            this.totalPoweredBogies = totalPoweredBogies;
        }
    }

    private final List<CarriageNode> carriages = new ArrayList<>();
    private final List<BogieNode> bogies = new ArrayList<>();
    private final Map<String, DriveGroupNode> driveGroups = new LinkedHashMap<>();
    private final List<Set<Integer>> adjacency = new ArrayList<>();
    private final List<CarriageNode> carriageView = Collections.unmodifiableList(carriages);
    private final List<BogieNode> bogieView = Collections.unmodifiableList(bogies);
    private long version = 0L;
    private volatile TopologySnapshot cachedSnapshot;

    public CarriageNode addCarriage(String carriageId, String carbodyProfileId, float lengthMeters, boolean hasRoofEquipment) {
        int idx = carriages.size();
        CarriageNode node = new CarriageNode(idx, carriageId, carbodyProfileId, lengthMeters, hasRoofEquipment);
        carriages.add(node);
        adjacency.add(new LinkedHashSet<>());
        invalidate();
        return node;
    }

    public BogieNode addBogie(String bogieId, int carriageIndex, float localOffsetMeters,
                              String bogieProfileId, String driveGroupId, boolean powered) {
        int idx = bogies.size();
        BogieNode node = new BogieNode(idx, bogieId, carriageIndex, localOffsetMeters, bogieProfileId, driveGroupId, powered);
        bogies.add(node);
        carriages.get(carriageIndex).bogieIndices.add(idx);
        if (driveGroupId != null && !driveGroupId.isEmpty()) {
            DriveGroupNode dg = driveGroups.computeIfAbsent(driveGroupId,
                    id -> new DriveGroupNode(id, carriageIndex, 0.0f));
            dg.controlledBogieIndices.add(idx);
        }
        invalidate();
        return node;
    }

    public void coupleCarriages(int carA, int carB) {
        if (carA == carB || carA < 0 || carB < 0 || carA >= carriages.size() || carB >= carriages.size()) {
            return;
        }
        adjacency.get(carA).add(carB);
        adjacency.get(carB).add(carA);
        invalidate();
    }

    public void decoupleCarriages(int carA, int carB) {
        if (carA < 0 || carB < 0 || carA >= carriages.size() || carB >= carriages.size()) {
            return;
        }
        adjacency.get(carA).remove(carB);
        adjacency.get(carB).remove(carA);
        invalidate();
    }

    public void setBogieProfile(int bogieIndex, String newProfileId, boolean powered) {
        BogieNode b = bogies.get(bogieIndex);
        b.bogieProfileId = newProfileId;
        b.powered = powered;
        invalidate();
    }

    public void clear() {
        carriages.clear();
        bogies.clear();
        driveGroups.clear();
        adjacency.clear();
        invalidate();
    }

    public List<CarriageNode> getCarriages() { return carriageView; }
    public List<BogieNode> getBogies() { return bogieView; }
    public Map<String, DriveGroupNode> getDriveGroups() { return Collections.unmodifiableMap(driveGroups); }
    public long getVersion() { return version; }

    private void invalidate() {
        version++;
        cachedSnapshot = buildSnapshot();
    }

    public TopologySnapshot getSnapshot() {
        TopologySnapshot s = cachedSnapshot;
        if (s == null) {
            s = buildSnapshot();
            cachedSnapshot = s;
        }
        return s;
    }

    private TopologySnapshot buildSnapshot() {
        int nc = carriages.size();
        int nb = bogies.size();
        int[][] adj = new int[nc][];
        int[][] carBogies = new int[nc][];
        float[] lengths = new float[nc];

        for (int i = 0; i < nc; i++) {
            Set<Integer> neighbors = adjacency.get(i);
            adj[i] = new int[neighbors.size()];
            int k = 0;
            for (int n : neighbors) {
                if (n != i) adj[i][k++] = n;
            }
            List<Integer> bList = carriages.get(i).bogieIndices;
            carBogies[i] = new int[bList.size()];
            for (int j = 0; j < bList.size(); j++) {
                carBogies[i][j] = bList.get(j);
            }
            lengths[i] = carriages.get(i).lengthMeters;
        }

        String[] profIds = new String[nb];
        boolean[] powered = new boolean[nb];
        int[] bCarIdx = new int[nb];
        Map<String, Integer> counts = new LinkedHashMap<>();
        int totalPow = 0;

        for (int i = 0; i < nb; i++) {
            BogieNode b = bogies.get(i);
            profIds[i] = b.bogieProfileId;
            powered[i] = b.powered;
            bCarIdx[i] = b.carriageIndex;
            if (b.powered && b.bogieProfileId != null) {
                counts.merge(b.bogieProfileId, 1, Integer::sum);
                totalPow++;
            }
        }

        return new TopologySnapshot(version, nc, nb, adj, carBogies, lengths,
                profIds, powered, bCarIdx, counts, totalPow);
    }

    /**
     * Helper to build a standard linear N-car EMU formation (e.g. 16-car 14M2T, 64-car, 128-car)
     * with optional mixed bogies and roof pantograph cars.
     */
    public static VehicleAcousticGraph buildFormation(VehiclePreset p) {
        return buildFormation(p, p.defaultCars);
    }

    public static VehicleAcousticGraph buildFormation(VehiclePreset p, int cars) {
        String body = p.defaultCarbodyProfileRef != null ? p.defaultCarbodyProfileRef : p.carbodies.keySet().iterator().next();
        String motor = p.defaultPoweredBogieProfileRef != null ? p.defaultPoweredBogieProfileRef : p.bogies.keySet().iterator().next();
        String trailer = p.defaultTrailerBogieProfileRef != null ? p.defaultTrailerBogieProfileRef : motor;
        if (cars < 1 || p.getCarbody(body) == null || p.getBogie(motor) == null || p.getBogie(trailer) == null) {
            throw new IllegalArgumentException("Invalid formation size or missing carbody/bogie profile");
        }
        float pitch = p.getCarbody(body).lengthMeters;
        if (!(pitch > 0) || !Float.isFinite(pitch)) throw new IllegalArgumentException("Invalid car length");
        VehiclePreset layout = p;
        if (cars != p.defaultCars && ("crh380a".equals(p.id) || "crh380al_6041l".equals(p.id))) {
            layout = new VehiclePreset();
            layout.endCarLengthMeters = p.endCarLengthMeters;
            layout.bogieSpacingMeters = p.bogieSpacingMeters;
            layout.pantographCars = cars == 8 ? new int[]{4, 6} : new int[]{5, 13};
            layout.raisedPantographCars = cars == 8 ? new int[]{6} : layout.pantographCars;
        }
        return buildLinearFormation(cars, body, pitch, motor, trailer, true, layout);
    }

    private static boolean contains(int[] numbers, int car) {
        for (int n : numbers) if (n == car) return true;
        return false;
    }

    public static VehicleAcousticGraph buildLinearFormation(int carCount,
                                                            String carbodyProfileId,
                                                            float carLengthMeters,
                                                            String poweredBogieId,
                                                            String trailerBogieId,
                                                            boolean trailerEnds) {
        return buildLinearFormation(carCount, carbodyProfileId, carLengthMeters,
                poweredBogieId, trailerBogieId, trailerEnds, null);
    }

    private static VehicleAcousticGraph buildLinearFormation(int carCount, String carbodyProfileId,
            float carLengthMeters, String poweredBogieId, String trailerBogieId,
            boolean trailerEnds, VehiclePreset layout) {
        VehicleAcousticGraph graph = new VehicleAcousticGraph();
        for (int c = 0; c < carCount; c++) {
            boolean isEnd = (c == 0 || c == carCount - 1);
            boolean isPowered = !trailerEnds || !isEnd || carCount <= 2;
            boolean hasPantograph = (c == 3 || c == 5 || c == 12) || (carCount > 16 && c % 8 == 3);
            if (layout != null && layout.pantographCars != null) {
                hasPantograph = contains(layout.pantographCars, c + 1);
            }
            float length = isEnd && layout != null && layout.endCarLengthMeters > 0
                    ? layout.endCarLengthMeters : carLengthMeters;
            CarriageNode car = graph.addCarriage("car_" + c, carbodyProfileId, length, hasPantograph);
            if (layout != null && layout.raisedPantographCars != null) {
                car.roofRaised = hasPantograph && contains(layout.raisedPantographCars, c + 1);
            }

            String bogieProf = isPowered ? poweredBogieId : trailerBogieId;
            int motorIndex = trailerEnds && carCount > 2 ? c - 1 : c;
            String driveGroup = isPowered ? ("dg_unit_" + motorIndex / 2) : null;
            float offset = layout != null && layout.bogieSpacingMeters > 0
                    ? layout.bogieSpacingMeters * 0.5f : carLengthMeters * 0.34f;
            graph.addBogie("bogie_" + c + "_A", c, +offset, bogieProf, driveGroup, isPowered);
            graph.addBogie("bogie_" + c + "_B", c, -offset, bogieProf, driveGroup, isPowered);

            if (c > 0) {
                graph.coupleCarriages(c - 1, c);
            }
        }
        return graph;
    }
}
