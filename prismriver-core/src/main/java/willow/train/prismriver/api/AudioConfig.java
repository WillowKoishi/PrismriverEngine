package willow.train.prismriver.api;

/**
 * Core audio engine rendering configuration.
 */
public final class AudioConfig {
    public final int sampleRate;
    public final int blockSamples;
    public final int channels;
    public final float speedOfSoundMps;
    public final float maxDelayDistanceMeters;
    public final int maxCarriages;
    public final int maxBogies;
    public final int cabinMaxHops;
    public final float cabinMaxDistanceMeters;

    public AudioConfig(int sampleRate, int blockSamples, int channels,
                       float speedOfSoundMps, float maxDelayDistanceMeters,
                       int maxCarriages, int maxBogies,
                       int cabinMaxHops, float cabinMaxDistanceMeters) {
        this.sampleRate = sampleRate;
        this.blockSamples = blockSamples;
        this.channels = channels;
        this.speedOfSoundMps = speedOfSoundMps;
        this.maxDelayDistanceMeters = maxDelayDistanceMeters;
        this.maxCarriages = maxCarriages;
        this.maxBogies = maxBogies;
        this.cabinMaxHops = cabinMaxHops;
        this.cabinMaxDistanceMeters = cabinMaxDistanceMeters;
    }

    public static AudioConfig defaults() {
        return new AudioConfig(
                48_000,
                256,
                2,
                343.0f,
                240.0f,
                160,
                320,
                1,
                38.0f
        );
    }

    public float blockDurationSeconds() {
        return (float) blockSamples / (float) sampleRate;
    }
}
