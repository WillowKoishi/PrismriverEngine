package willow.train.prismriver.runtime;

import willow.train.prismriver.api.AudioBlockRenderer;
import willow.train.prismriver.api.AudioConfig;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.SoftLimiter;

import java.util.concurrent.atomic.AtomicLong;

/**
 * Zero-allocation multi-train linear PCM amplitude mixer (Spec Section 9.4, 11.4 #3, 16.3).
 * Mixes multiple independent {@link PrismriverEngine} vehicle instances in the linear amplitude domain
 * {@code y(t) = sum(g_i * x_i(t))} and applies a single transparent safety limiter on the master output.
 *
 * Implements {@link AudioBlockRenderer} so it can directly drive {@code OpenAlStreamingOutput}
 * or {@code JavaSoundOutput}, automatically validates AudioConfig consistency and rejects duplicates,
 * and deduplicates the shared stationary environment wind bed so ambient floor never scales with vehicle count.
 */
public final class MultiVehicleAudioMixer implements AudioBlockRenderer {

    private final AudioConfig config;
    private final float[] mixL;
    private final float[] mixR;
    private final SoftLimiter masterLimiter;
    private final AtomicLong underrunCount = new AtomicLong(0);
    private volatile PrismriverEngine[] engines = new PrismriverEngine[0];
    private volatile float masterGain = 1.0f;
    private volatile long eventSchedulingDelayNanos;

    public MultiVehicleAudioMixer(AudioConfig config, float limiterThreshold) {
        this.config = config;
        this.mixL = new float[config.blockSamples];
        this.mixR = new float[config.blockSamples];
        this.masterLimiter = new SoftLimiter(limiterThreshold);
    }

    @Override
    public AudioConfig getConfig() {
        return config;
    }

    @Override
    public void recordOutputUnderrun() {
        underrunCount.incrementAndGet();
    }

    @Override
    public void setEventSchedulingDelayNanos(long delayNanos) {
        eventSchedulingDelayNanos = Math.max(0, delayNanos);
        for (PrismriverEngine engine : engines) engine.setEventSchedulingDelayNanos(eventSchedulingDelayNanos);
    }

    public long getUnderrunCount() {
        return underrunCount.get();
    }

    public void setMasterGain(float gain) {
        this.masterGain = FastMath.clamp(gain, 0.0f, 2.0f);
    }

    /**
     * Replaces the active set of vehicle engines (called off the audio thread when trains spawn/despawn).
     * Validates AudioConfig compatibility, rejects duplicate instances, enables shared stationary ambient bed
     * on only the first active vehicle (preventing N-times wind floor stacking), and publishes an immutable
     * array snapshot for lock-free audio-thread iteration.
     */
    public void setEngines(PrismriverEngine... activeEngines) {
        if (activeEngines == null || activeEngines.length == 0) {
            this.engines = new PrismriverEngine[0];
            return;
        }
        int nonNullCount = 0;
        for (PrismriverEngine eng : activeEngines) {
            if (eng != null) nonNullCount++;
        }
        PrismriverEngine[] copy = new PrismriverEngine[nonNullCount];
        int idx = 0;
        for (PrismriverEngine eng : activeEngines) {
            if (eng == null) continue;
            AudioConfig ec = eng.getConfig();
            if (ec.sampleRate != config.sampleRate || ec.blockSamples != config.blockSamples) {
                throw new IllegalArgumentException(String.format(
                        "Engine AudioConfig mismatch: mixer=(%d Hz, %d frames), engine=(%d Hz, %d frames)",
                        config.sampleRate, config.blockSamples, ec.sampleRate, ec.blockSamples));
            }
            for (int prev = 0; prev < idx; prev++) {
                if (copy[prev] == eng) {
                    throw new IllegalArgumentException("Duplicate PrismriverEngine instance passed to MultiVehicleAudioMixer");
                }
            }
            // Only the primary active vehicle renders the shared stationary natural wind / open-field floor
            eng.setSharedEnvironmentBedEnabled(idx == 0);
            eng.setEventSchedulingDelayNanos(eventSchedulingDelayNanos);
            copy[idx++] = eng;
        }
        this.engines = copy;
    }

    public int getEngineCount() {
        return engines.length;
    }

    /**
     * Audio-thread hot path: sums all active vehicles in linear PCM domain with zero heap allocation.
     */
    @Override
    public void renderBlock(float[] interleavedStereoOut, int frames) {
        int n = Math.min(frames, config.blockSamples);
        for (int i = 0; i < n; i++) {
            mixL[i] = 0.0f;
            mixR[i] = 0.0f;
        }

        PrismriverEngine[] list = this.engines;
        for (int e = 0; e < list.length; e++) {
            PrismriverEngine eng = list[e];
            if (eng != null) {
                eng.renderBlockAddLinear(mixL, mixR, n);
            }
        }

        float g = this.masterGain;
        for (int i = 0; i < n; i++) {
            interleavedStereoOut[i * 2] = masterLimiter.processSample(mixL[i] * g);
            interleavedStereoOut[i * 2 + 1] = masterLimiter.processSample(mixR[i] * g);
        }
    }
}
