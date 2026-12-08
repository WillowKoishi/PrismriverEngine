package willow.train.prismriver.runtime;

import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.api.SourceBus;

import java.util.Arrays;

/**
 * Lock-free / low-overhead telemetry snapshot for monitoring real-time DSP block timings
 * (Avg / P95 / P99 / Max), underruns, active LOD, active traction clusters, and bus levels.
 */
public final class RenderStats {

    private static final int HISTORY_SIZE = 256;
    private final long[] blockNanosRing = new long[HISTORY_SIZE];
    private final long[] sortScratch = new long[HISTORY_SIZE];
    private int ringCursor = 0;
    private int filledCount = 0;

    public volatile long totalBlocksRendered = 0;
    public volatile long underrunCount = 0;
    public volatile long impactEventsRendered, impactEventsLate, impactEventsDuplicate, impactEventsCulled, impactVoiceOverflows, impactVoiceSteals;
    public volatile int activeImpactVoices, impactQueueHighWater;
    public volatile float lastBlockMs = 0.0f;
    public volatile String activeModulationStage = "OFF";
    public volatile ListenerType activeListenerType = ListenerType.PASSENGER_CABIN;
    public volatile willow.train.prismriver.api.EnvironmentType activeEnvironmentType = willow.train.prismriver.api.EnvironmentType.VIADUCT;
    public volatile float earPressureAmount = 0.0f;
    public volatile int activeLodSegments = 0;
    public volatile int activeTractionClusters = 0;
    public volatile int resolvedCabinCarriages = 0;
    public volatile String dominantBogieProfile = "";
    public volatile float dominantBogieShare = 0.0f;
    public volatile float masterPeakL = 0.0f;
    public volatile float masterPeakR = 0.0f;
    public final float[] busPeaks = new float[SourceBus.COUNT];

    public void recordBlockNanos(long nanos) {
        blockNanosRing[ringCursor] = nanos;
        ringCursor = (ringCursor + 1) & (HISTORY_SIZE - 1);
        if (filledCount < HISTORY_SIZE) filledCount++;
        totalBlocksRendered++;
        lastBlockMs = nanos * 1.0e-6f;
    }

    public void incrementUnderruns() {
        underrunCount++;
    }

    public static final class TimingSummary {
        public final float avgMs;
        public final float p95Ms;
        public final float p99Ms;
        public final float maxMs;
        public final long totalBlocks;
        public final long underruns;

        public TimingSummary(float avgMs, float p95Ms, float p99Ms, float maxMs, long totalBlocks, long underruns) {
            this.avgMs = avgMs;
            this.p95Ms = p95Ms;
            this.p99Ms = p99Ms;
            this.maxMs = maxMs;
            this.totalBlocks = totalBlocks;
            this.underruns = underruns;
        }
    }

    /**
     * Called off the audio thread (e.g. GUI timer or benchmark reporter) to compute latency percentiles.
     */
    public TimingSummary computeTimingSummary() {
        int n = filledCount;
        if (n == 0) {
            return new TimingSummary(0, 0, 0, 0, totalBlocksRendered, underrunCount);
        }
        long sum = 0;
        for (int i = 0; i < n; i++) {
            long v = blockNanosRing[i];
            sortScratch[i] = v;
            sum += v;
        }
        Arrays.sort(sortScratch, 0, n);
        float avg = (sum / (float) n) * 1.0e-6f;
        float p95 = sortScratch[Math.min(n - 1, (int) (n * 0.95f))] * 1.0e-6f;
        float p99 = sortScratch[Math.min(n - 1, (int) (n * 0.99f))] * 1.0e-6f;
        float max = sortScratch[n - 1] * 1.0e-6f;
        return new TimingSummary(avg, p95, p99, max, totalBlocksRendered, underrunCount);
    }
}
