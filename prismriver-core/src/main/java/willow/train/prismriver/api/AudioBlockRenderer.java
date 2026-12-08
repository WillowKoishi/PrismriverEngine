package willow.train.prismriver.api;

/**
 * Minimal unified stereo Float32 block rendering contract shared by single-vehicle
 * ({@code PrismriverEngine}), multi-vehicle ({@code MultiVehicleAudioMixer}), and
 * in-cabin passing ({@code TrainMeetingCoupler}) renderers.
 *
 * Contract:
 * - Audio format: interleaved stereo Float32 PCM (L0, R0, L1, R1, ...), bounded to [-1, +1].
 * - Block size: {@code frames <= getConfig().blockSamples}, sample rate = {@code getConfig().sampleRate}.
 * - Semantics: overwrites {@code interleavedStereoOut[0 .. frames*2 - 1]} with zero steady-state heap allocation.
 * - Thread ownership: an instance with mutable DSP state must be rendered by only one audio thread at a time.
 */
public interface AudioBlockRenderer {

    AudioConfig getConfig();

    void renderBlock(float[] interleavedStereoOut, int frames);

    /** Output backend's event-scheduling lookback, including its queued PCM and producer tick margin. */
    default void setEventSchedulingDelayNanos(long delayNanos) {}

    /**
     * Optional notification from an output backend when a hardware/OpenAL underrun occurs.
     * Implementations that track engine-level {@code RenderStats} may increment their underrun counter.
     */
    default void recordOutputUnderrun() {
    }
}
