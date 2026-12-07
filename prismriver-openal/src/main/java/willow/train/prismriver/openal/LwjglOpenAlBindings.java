package willow.train.prismriver.openal;

import java.lang.invoke.MethodHandle;
import java.lang.invoke.MethodHandles;
import java.lang.invoke.MethodType;
import java.nio.FloatBuffer;
import java.nio.ShortBuffer;

/**
 * Runtime LWJGL3 OpenAL binding bridge for NeoForge 1.20.x & 1.21.x.
 * Uses {@link MethodHandle} resolved once at startup so the library requires zero compile-time
 * LWJGL dependencies and introduces zero heap allocation during audio buffer streaming.
 */
public final class LwjglOpenAlBindings implements OpenAlBindings {

    private final MethodHandle mhGenSources;
    private final MethodHandle mhDeleteSources;
    private final MethodHandle mhGenBuffers;
    private final MethodHandle mhDeleteBuffers;
    private final MethodHandle mhSourcei;
    private final MethodHandle mhSourcef;
    private final MethodHandle mhSource3f;
    private final MethodHandle mhGetSourcei;
    private final MethodHandle mhSourcePlay;
    private final MethodHandle mhSourcePause;
    private final MethodHandle mhSourceStop;
    private final MethodHandle mhQueueBuffers;
    private final MethodHandle mhUnqueueBuffers;
    private final MethodHandle mhBufferDataShort;
    private final MethodHandle mhBufferDataFloat;
    private final MethodHandle mhIsExtensionPresent;
    private final MethodHandle mhGetError;

    private LwjglOpenAlBindings() throws ReflectiveOperationException {
        Class<?> al10 = Class.forName("org.lwjgl.openal.AL10");
        MethodHandles.Lookup lk = MethodHandles.publicLookup();

        mhGenSources = lk.findStatic(al10, "alGenSources", MethodType.methodType(int.class));
        mhDeleteSources = lk.findStatic(al10, "alDeleteSources", MethodType.methodType(void.class, int.class));
        mhGenBuffers = lk.findStatic(al10, "alGenBuffers", MethodType.methodType(int.class));
        mhDeleteBuffers = lk.findStatic(al10, "alDeleteBuffers", MethodType.methodType(void.class, int.class));

        mhSourcei = lk.findStatic(al10, "alSourcei", MethodType.methodType(void.class, int.class, int.class, int.class));
        mhSourcef = lk.findStatic(al10, "alSourcef", MethodType.methodType(void.class, int.class, int.class, float.class));
        mhSource3f = lk.findStatic(al10, "alSource3f", MethodType.methodType(void.class, int.class, int.class, float.class, float.class, float.class));
        mhGetSourcei = lk.findStatic(al10, "alGetSourcei", MethodType.methodType(int.class, int.class, int.class));

        mhSourcePlay = lk.findStatic(al10, "alSourcePlay", MethodType.methodType(void.class, int.class));
        mhSourcePause = lk.findStatic(al10, "alSourcePause", MethodType.methodType(void.class, int.class));
        mhSourceStop = lk.findStatic(al10, "alSourceStop", MethodType.methodType(void.class, int.class));

        mhQueueBuffers = lk.findStatic(al10, "alSourceQueueBuffers", MethodType.methodType(void.class, int.class, int.class));
        mhUnqueueBuffers = lk.findStatic(al10, "alSourceUnqueueBuffers", MethodType.methodType(int.class, int.class));

        mhBufferDataShort = lk.findStatic(al10, "alBufferData", MethodType.methodType(void.class, int.class, int.class, ShortBuffer.class, int.class));
        mhBufferDataFloat = lk.findStatic(al10, "alBufferData", MethodType.methodType(void.class, int.class, int.class, FloatBuffer.class, int.class));

        mhIsExtensionPresent = lk.findStatic(al10, "alIsExtensionPresent", MethodType.methodType(boolean.class, CharSequence.class));
        mhGetError = lk.findStatic(al10, "alGetError", MethodType.methodType(int.class));
    }

    public static LwjglOpenAlBindings create() {
        try {
            return new LwjglOpenAlBindings();
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("LWJGL3 OpenAL (org.lwjgl.openal.AL10) not found on classpath", e);
        }
    }

    public static boolean isAvailable() {
        try {
            Class.forName("org.lwjgl.openal.AL10");
            return true;
        } catch (ClassNotFoundException e) {
            return false;
        }
    }

    private static RuntimeException wrap(Throwable t) {
        return (t instanceof RuntimeException re) ? re : new RuntimeException("OpenAL invocation failed", t);
    }

    @Override public int alGenSources() { try { return (int) mhGenSources.invokeExact(); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alDeleteSources(int s) { try { mhDeleteSources.invokeExact(s); } catch (Throwable t) { throw wrap(t); } }
    @Override public int alGenBuffers() { try { return (int) mhGenBuffers.invokeExact(); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alDeleteBuffers(int b) { try { mhDeleteBuffers.invokeExact(b); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alSourcei(int s, int p, int v) { try { mhSourcei.invokeExact(s, p, v); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alSourcef(int s, int p, float v) { try { mhSourcef.invokeExact(s, p, v); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alSource3f(int s, int p, float a, float b, float c) { try { mhSource3f.invokeExact(s, p, a, b, c); } catch (Throwable t) { throw wrap(t); } }
    @Override public int alGetSourcei(int s, int p) { try { return (int) mhGetSourcei.invokeExact(s, p); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alSourcePlay(int s) { try { mhSourcePlay.invokeExact(s); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alSourcePause(int s) { try { mhSourcePause.invokeExact(s); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alSourceStop(int s) { try { mhSourceStop.invokeExact(s); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alSourceQueueBuffers(int s, int b) { try { mhQueueBuffers.invokeExact(s, b); } catch (Throwable t) { throw wrap(t); } }
    @Override public int alSourceUnqueueBuffers(int s) { try { return (int) mhUnqueueBuffers.invokeExact(s); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alBufferData(int b, int f, ShortBuffer d, int sr) { try { mhBufferDataShort.invokeExact(b, f, d, sr); } catch (Throwable t) { throw wrap(t); } }
    @Override public void alBufferData(int b, int f, FloatBuffer d, int sr) { try { mhBufferDataFloat.invokeExact(b, f, d, sr); } catch (Throwable t) { throw wrap(t); } }
    @Override public boolean alIsExtensionPresent(String ext) { try { return (boolean) mhIsExtensionPresent.invoke(ext); } catch (Throwable t) { throw wrap(t); } }
    @Override public int alGetError() { try { return (int) mhGetError.invokeExact(); } catch (Throwable t) { throw wrap(t); } }
}
