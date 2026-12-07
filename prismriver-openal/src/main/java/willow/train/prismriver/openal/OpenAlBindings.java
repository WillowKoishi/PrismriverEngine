package willow.train.prismriver.openal;

import java.nio.FloatBuffer;
import java.nio.ShortBuffer;

/**
 * Low-level OpenAL bindings abstraction.
 * Allows {@link OpenAlStreamingOutput} to run directly on NeoForge 1.20/1.21's LWJGL3 OpenAL
 * via {@link LwjglOpenAlBindings} OR be unit-tested offline using a mock binding.
 */
public interface OpenAlBindings {

    int AL_TRUE = 1;
    int AL_SOURCE_RELATIVE = 0x202;
    int AL_POSITION = 0x1004;
    int AL_VELOCITY = 0x1006;
    int AL_GAIN = 0x100A;
    int AL_ROLLOFF_FACTOR = 0x1021;
    int AL_SOURCE_STATE = 0x1010;
    int AL_PLAYING = 0x1012;
    int AL_PAUSED = 0x1013;
    int AL_BUFFERS_QUEUED = 0x1015;
    int AL_BUFFERS_PROCESSED = 0x1016;
    int AL_FORMAT_STEREO16 = 0x1103;
    int AL_FORMAT_STEREO_FLOAT32 = 0x10011; // AL_EXT_FLOAT32

    int alGenSources();
    void alDeleteSources(int source);
    int alGenBuffers();
    void alDeleteBuffers(int buffer);

    void alSourcei(int source, int param, int value);
    void alSourcef(int source, int param, float value);
    void alSource3f(int source, int param, float v1, float v2, float v3);
    int alGetSourcei(int source, int param);

    void alSourcePlay(int source);
    void alSourcePause(int source);
    void alSourceStop(int source);

    void alSourceQueueBuffers(int source, int buffer);
    int alSourceUnqueueBuffers(int source);

    void alBufferData(int buffer, int format, ShortBuffer data, int sampleRate);
    void alBufferData(int buffer, int format, FloatBuffer data, int sampleRate);

    boolean alIsExtensionPresent(String extensionName);
    int alGetError();
}
