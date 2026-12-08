package willow.train.prismriver.openal;

import willow.train.prismriver.api.AudioBlockRenderer;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.runtime.PrismriverEngine;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.ShortBuffer;
import java.util.Objects;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;

/**
 * OpenAL Streaming Source output adapter for NeoForge 1.20 / 1.21 and standalone OpenAL hosts.
 *
 * Supports two explicit OpenAL thread-ownership models:
 * 1. {@link ThreadOwnershipMode#HOST_MANAGED} (default, recommended for Minecraft / NeoForge):
 *    The host audio thread owns the OpenAL context and executes {@link #initOpenAlResources()},
 *    {@link #serviceOnce()}, {@link #reloadOpenAlResources()}, and {@link #disposeOpenAlResources()} / {@link #close()}
 *    on the exact same thread. No background thread competes for thread-local OpenAL contexts or LWJGL capabilities.
 * 2. {@link ThreadOwnershipMode#DEDICATED_THREAD} (standalone audio thread):
 *    {@link #start()} spawns a single dedicated thread that binds the OpenAL context (via optional {@link ContextBinder}),
 *    initializes AL resources, services buffers in a loop, and disposes AL resources + releases the context before exit.
 *    Every OpenAL call stays strictly on that single owning thread.
 *
 * Features:
 * - Works with any {@link AudioBlockRenderer} ({@link PrismriverEngine}, {@code MultiVehicleAudioMixer}, {@code TrainMeetingCoupler})
 * - Sets AL_SOURCE_RELATIVE=true, position=(0,0,0), rolloff=0 so OpenAL never applies duplicate attenuation/Doppler
 * - Uses AL_EXT_FLOAT32 when available; automatically falls back to zero-allocation Int16 PCM
 * - Pre-allocated DirectBuffers; zero steady-state heap allocation during buffer streaming
 * - Idempotent start/stop/close, partial-init rollback, safe shutdown (never deletes buffers concurrently),
 *   and structured rate-limited error diagnostics (never silently swallows exceptions)
 */
public final class OpenAlStreamingOutput implements AutoCloseable {

    public enum ThreadOwnershipMode {
        /** Host's audio thread owns the OpenAL context and calls init/serviceOnce/dispose synchronously. */
        HOST_MANAGED,
        /** Dedicated daemon thread binds context, initializes, services, and disposes all OpenAL resources. */
        DEDICATED_THREAD
    }

    public enum State {
        UNINITIALIZED,
        INITIALIZED,
        RUNNING,
        PAUSED,
        STOPPED,
        ERROR
    }

    /**
     * Optional OpenAL context lifecycle hook for {@link ThreadOwnershipMode#DEDICATED_THREAD} mode
     * (e.g. binding/unbinding an ALC context and LWJGL AL capabilities on the dedicated audio thread).
     */
    public interface ContextBinder {
        ContextBinder NO_OP = new ContextBinder() {
            @Override public void bindContext() {}
            @Override public void releaseContext() {}
        };

        void bindContext();
        void releaseContext();
    }

    private static final long DIAG_RATE_LIMIT_NANOS = 2_000_000_000L;

    private final AudioBlockRenderer renderer;
    private final OpenAlBindings al;
    private final ThreadOwnershipMode ownershipMode;
    private final ContextBinder contextBinder;
    private final int bufferCount;
    private final int blocksPerAlBuffer;
    private final int framesPerAlBuffer;

    private final AtomicBoolean running = new AtomicBoolean(false);
    private final AtomicReference<State> state = new AtomicReference<>(State.UNINITIALIZED);
    private final AtomicLong errorCount = new AtomicLong(0);
    private final AtomicLong underrunCount = new AtomicLong(0);
    private volatile float queuedAudioUpperBoundMs = 0;
    private volatile boolean paused = false;
    private volatile float outputGain = 1.0f;
    private volatile boolean usingFloat32 = false;
    private volatile String lastErrorMessage = "";
    private volatile int lastAlErrorCode = 0;
    private volatile Consumer<String> diagnosticListener = null;
    private long lastDiagNanos = 0L;

    private int sourceId = 0;
    private int[] bufferIds;
    private long owningThreadId = -1L;
    private Thread renderThread;

    // Pre-allocated zero-GC staging buffers
    private final float[] blockStereoScratch;
    private final FloatBuffer directFloatBuf;
    private final ShortBuffer directShortBuf;

    public OpenAlStreamingOutput(PrismriverEngine engine, OpenAlBindings al) {
        this((AudioBlockRenderer) engine, al, 4, 2, ThreadOwnershipMode.HOST_MANAGED, ContextBinder.NO_OP);
    }

    public OpenAlStreamingOutput(PrismriverEngine engine, OpenAlBindings al,
                                 int bufferCount, int blocksPerAlBuffer) {
        this((AudioBlockRenderer) engine, al, bufferCount, blocksPerAlBuffer,
                ThreadOwnershipMode.HOST_MANAGED, ContextBinder.NO_OP);
    }

    public OpenAlStreamingOutput(AudioBlockRenderer renderer, OpenAlBindings al) {
        this(renderer, al, 4, 2, ThreadOwnershipMode.HOST_MANAGED, ContextBinder.NO_OP);
    }

    public OpenAlStreamingOutput(AudioBlockRenderer renderer, OpenAlBindings al,
                                 int bufferCount, int blocksPerAlBuffer,
                                 ThreadOwnershipMode ownershipMode,
                                 ContextBinder contextBinder) {
        this.renderer = Objects.requireNonNull(renderer, "renderer");
        this.al = Objects.requireNonNull(al, "al");
        this.ownershipMode = ownershipMode != null ? ownershipMode : ThreadOwnershipMode.HOST_MANAGED;
        this.contextBinder = contextBinder != null ? contextBinder : ContextBinder.NO_OP;
        this.bufferCount = Math.max(2, bufferCount);
        this.blocksPerAlBuffer = Math.max(1, blocksPerAlBuffer);
        int blockFrames = renderer.getConfig().blockSamples;
        this.framesPerAlBuffer = blockFrames * this.blocksPerAlBuffer;

        this.blockStereoScratch = new float[blockFrames * 2];
        int totalStereoSamples = this.framesPerAlBuffer * 2;
        this.directFloatBuf = ByteBuffer.allocateDirect(totalStereoSamples * 4)
                .order(ByteOrder.nativeOrder()).asFloatBuffer();
        this.directShortBuf = ByteBuffer.allocateDirect(totalStereoSamples * 2)
                .order(ByteOrder.nativeOrder()).asShortBuffer();
    }

    public ThreadOwnershipMode getOwnershipMode() { return ownershipMode; }
    public State getState() { return state.get(); }
    public boolean isUsingFloat32() { return usingFloat32; }
    public boolean isRunning() { return running.get(); }
    public boolean isInitialized() { return sourceId != 0; }
    public boolean isPaused() { return paused; }
    public int getFramesPerAlBuffer() { return framesPerAlBuffer; }
    public long getErrorCount() { return errorCount.get(); }
    public long getUnderrunCount() { return underrunCount.get(); }
    /** Queued sample duration upper bound, excluding device latency and current-buffer playback offset. */
    public float getQueuedAudioUpperBoundMs() { return queuedAudioUpperBoundMs; }
    public String getLastErrorMessage() { return lastErrorMessage; }
    public int getLastAlErrorCode() { return lastAlErrorCode; }
    public long getOwningThreadId() { return owningThreadId; }

    public void setDiagnosticListener(Consumer<String> listener) {
        this.diagnosticListener = listener;
    }

    public void setOutputGain(float gain) {
        this.outputGain = FastMath.clamp(gain, 0.0f, 2.0f);
    }

    public void setPaused(boolean paused) {
        this.paused = paused;
        if (paused && state.get() == State.RUNNING) {
            state.set(State.PAUSED);
        } else if (!paused && state.get() == State.PAUSED) {
            state.set(running.get() || sourceId != 0 ? State.RUNNING : State.INITIALIZED);
        }
    }

    public void pause() { setPaused(true); }
    public void resume() { setPaused(false); }

    /**
     * Starts streaming in {@link ThreadOwnershipMode#DEDICATED_THREAD} mode.
     * The dedicated thread itself binds context, initializes OpenAL resources, loops, and disposes on stop.
     * Idempotent when already running.
     *
     * @throws IllegalStateException if invoked in {@link ThreadOwnershipMode#HOST_MANAGED} mode
     */
    public synchronized void start() {
        if (ownershipMode == ThreadOwnershipMode.HOST_MANAGED) {
            throw new IllegalStateException(
                    "OpenAlStreamingOutput is configured in HOST_MANAGED mode; call initOpenAlResources() "
                            + "and serviceOnce() on the host OpenAL audio thread instead of start().");
        }
        if (running.get()) return;

        CountDownLatch initLatch = new CountDownLatch(1);
        AtomicReference<Throwable> initFailure = new AtomicReference<>(null);
        running.set(true);

        renderThread = new Thread(() -> runDedicatedThread(initLatch, initFailure), "Prismriver-OpenAL-Render");
        renderThread.setDaemon(true);
        renderThread.setPriority(Thread.MAX_PRIORITY - 1);
        renderThread.start();

        try {
            boolean ready = initLatch.await(3000, TimeUnit.MILLISECONDS);
            if (!ready) {
                running.set(false);
                recordDiagnostic("Timed out waiting for dedicated OpenAL thread initialization", null);
                state.set(State.ERROR);
                throw new IllegalStateException("Dedicated OpenAL thread failed to initialize within 3000 ms");
            }
        } catch (InterruptedException ie) {
            Thread.currentThread().interrupt();
            running.set(false);
            state.set(State.ERROR);
            throw new IllegalStateException("Interrupted while starting OpenAL streaming thread", ie);
        }

        Throwable err = initFailure.get();
        if (err != null) {
            running.set(false);
            state.set(State.ERROR);
            if (err instanceof RuntimeException re) throw re;
            throw new IllegalStateException("Dedicated OpenAL thread initialization failed: " + err.getMessage(), err);
        }
    }

    private void runDedicatedThread(CountDownLatch initLatch, AtomicReference<Throwable> initFailure) {
        boolean bound = false;
        try {
            contextBinder.bindContext();
            bound = true;
            initOpenAlResourcesInternal();
            state.set(paused ? State.PAUSED : State.RUNNING);
            initLatch.countDown();
        } catch (Throwable t) {
            initFailure.set(t);
            recordDiagnostic("OpenAL dedicated-thread init failed", t);
            safeDisposeInternal();
            if (bound) {
                try { contextBinder.releaseContext(); } catch (Throwable rt) {
                    recordDiagnostic("Context release failed after init error", rt);
                }
            }
            initLatch.countDown();
            return;
        }

        try {
            while (running.get()) {
                try {
                    int refilled = serviceOnceInternal();
                    if (refilled == 0) {
                        Thread.sleep(2);
                    }
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    break;
                } catch (Throwable t) {
                    recordDiagnostic("OpenAL serviceOnce failed on dedicated render thread", t);
                    try { Thread.sleep(10); } catch (InterruptedException ie) {
                        Thread.currentThread().interrupt();
                        break;
                    }
                }
            }
        } finally {
            safeDisposeInternal();
            if (bound) {
                try { contextBinder.releaseContext(); } catch (Throwable rt) {
                    recordDiagnostic("OpenAL context release failed on shutdown", rt);
                }
            }
            state.set(State.STOPPED);
        }
    }

    /**
     * Initializes OpenAL source & buffers synchronously on the current (host OpenAL) thread.
     * Idempotent if already initialized. Rolls back any partial OpenAL allocation on failure.
     */
    public synchronized void initOpenAlResources() {
        if (ownershipMode == ThreadOwnershipMode.DEDICATED_THREAD) {
            throw new IllegalStateException(
                    "In DEDICATED_THREAD mode, call start() so the dedicated thread initializes AL resources.");
        }
        if (sourceId != 0) return;
        initOpenAlResourcesInternal();
        state.set(paused ? State.PAUSED : State.INITIALIZED);
    }

    private void initOpenAlResourcesInternal() {
        long tid = Thread.currentThread().getId();
        owningThreadId = tid;
        int createdSource = 0;
        int[] createdBuffers = null;
        try {
            usingFloat32 = al.alIsExtensionPresent("AL_EXT_FLOAT32");
            createdSource = al.alGenSources();
            if (createdSource == 0) {
                throw new IllegalStateException("alGenSources() returned 0 (no active OpenAL context?)");
            }
            al.alSourcei(createdSource, OpenAlBindings.AL_SOURCE_RELATIVE, OpenAlBindings.AL_TRUE);
            al.alSource3f(createdSource, OpenAlBindings.AL_POSITION, 0.0f, 0.0f, 0.0f);
            al.alSource3f(createdSource, OpenAlBindings.AL_VELOCITY, 0.0f, 0.0f, 0.0f);
            al.alSourcef(createdSource, OpenAlBindings.AL_ROLLOFF_FACTOR, 0.0f);
            al.alSourcef(createdSource, OpenAlBindings.AL_GAIN, paused ? 0.0f : outputGain);

            long queueNanos = Math.round(bufferCount * (double) framesPerAlBuffer * 1_000_000_000.0 / renderer.getConfig().sampleRate);
            renderer.setEventSchedulingDelayNanos(queueNanos + 50_000_000L);
            createdBuffers = new int[bufferCount];
            for (int i = 0; i < bufferCount; i++) {
                int bufId = al.alGenBuffers();
                if (bufId == 0) {
                    throw new IllegalStateException("alGenBuffers() returned 0 at slot " + i);
                }
                createdBuffers[i] = bufId;
                fillAndUploadBuffer(bufId);
                al.alSourceQueueBuffers(createdSource, bufId);
            }
            if (!paused) {
                al.alSourcePlay(createdSource);
            }
            checkAlError("initOpenAlResources");
            this.sourceId = createdSource;
            this.bufferIds = createdBuffers;
            queuedAudioUpperBoundMs = bufferCount * framesPerAlBuffer * 1000.0f / renderer.getConfig().sampleRate;
        } catch (Throwable t) {
            // Strict partial-initialization rollback on the same owning thread
            rollbackPartialInit(createdSource, createdBuffers);
            renderer.setEventSchedulingDelayNanos(0);
            queuedAudioUpperBoundMs = 0;
            this.sourceId = 0;
            this.bufferIds = null;
            this.owningThreadId = -1L;
            this.state.set(State.ERROR);
            recordDiagnostic("OpenAL resource initialization failed; partial allocations rolled back", t);
            throw (t instanceof RuntimeException re) ? re : new IllegalStateException(t);
        }
    }

    private void rollbackPartialInit(int partialSource, int[] partialBuffers) {
        if (partialSource != 0) {
            try {
                al.alSourceStop(partialSource);
                int queued = al.alGetSourcei(partialSource, OpenAlBindings.AL_BUFFERS_QUEUED);
                while (queued-- > 0) {
                    al.alSourceUnqueueBuffers(partialSource);
                }
                al.alDeleteSources(partialSource);
            } catch (Throwable ignored) {}
        }
        if (partialBuffers != null) {
            for (int id : partialBuffers) {
                if (id != 0) {
                    try { al.alDeleteBuffers(id); } catch (Throwable ignored) {}
                }
            }
        }
    }

    /**
     * Performs one non-blocking service pass on the owning host OpenAL thread:
     * unqueues processed buffers, renders fresh PCM from {@link AudioBlockRenderer}, re-queues them,
     * and recovers cleanly from pause or underrun.
     */
    public int serviceOnce() {
        if (ownershipMode == ThreadOwnershipMode.DEDICATED_THREAD) {
            throw new IllegalStateException("serviceOnce() is managed automatically in DEDICATED_THREAD mode.");
        }
        assertOwningThread("serviceOnce");
        return serviceOnceInternal();
    }

    private int serviceOnceInternal() {
        if (sourceId == 0) { queuedAudioUpperBoundMs = 0; return 0; }
        al.alSourcef(sourceId, OpenAlBindings.AL_GAIN, paused ? 0.0f : outputGain);

        int alState = al.alGetSourcei(sourceId, OpenAlBindings.AL_SOURCE_STATE);
        if (paused) {
            if (alState == OpenAlBindings.AL_PLAYING) {
                al.alSourcePause(sourceId);
            }
            state.set(State.PAUSED);
            return 0;
        }

        int processed = al.alGetSourcei(sourceId, OpenAlBindings.AL_BUFFERS_PROCESSED);
        int refilled = 0;
        while (processed > 0) {
            int bufId = al.alSourceUnqueueBuffers(sourceId);
            fillAndUploadBuffer(bufId);
            al.alSourceQueueBuffers(sourceId, bufId);
            processed--;
            refilled++;
        }

        alState = al.alGetSourcei(sourceId, OpenAlBindings.AL_SOURCE_STATE);
        if (alState != OpenAlBindings.AL_PLAYING) {
            if (alState != OpenAlBindings.AL_PAUSED && refilled > 0) {
                underrunCount.incrementAndGet();
                renderer.recordOutputUnderrun();
            }
            al.alSourcePlay(sourceId);
        }
        int queued = al.alGetSourcei(sourceId, OpenAlBindings.AL_BUFFERS_QUEUED);
        queuedAudioUpperBoundMs = Math.max(0, queued) * framesPerAlBuffer * 1000.0f / renderer.getConfig().sampleRate;
        state.set(State.RUNNING);
        checkAlError("serviceOnce");
        return refilled;
    }

    /**
     * Cleanly disposes and recreates OpenAL source/buffers on the host OpenAL thread
     * after a Minecraft SoundManager reload or audio output device switch.
     */
    public synchronized void reloadOpenAlResources() {
        if (ownershipMode == ThreadOwnershipMode.DEDICATED_THREAD) {
            boolean wasRunning = running.get();
            stop();
            if (wasRunning) {
                start();
            }
            return;
        }
        if (sourceId != 0) {
            assertOwningThread("reloadOpenAlResources");
            safeDisposeInternal();
        }
        initOpenAlResourcesInternal();
        state.set(paused ? State.PAUSED : State.INITIALIZED);
    }

    private void fillAndUploadBuffer(int bufferId) {
        int blockFrames = renderer.getConfig().blockSamples;
        int sampleRate = renderer.getConfig().sampleRate;

        if (usingFloat32) {
            directFloatBuf.clear();
            for (int b = 0; b < blocksPerAlBuffer; b++) {
                renderer.renderBlock(blockStereoScratch, blockFrames);
                directFloatBuf.put(blockStereoScratch, 0, blockFrames * 2);
            }
            directFloatBuf.flip();
            al.alBufferData(bufferId, OpenAlBindings.AL_FORMAT_STEREO_FLOAT32, directFloatBuf, sampleRate);
        } else {
            directShortBuf.clear();
            for (int b = 0; b < blocksPerAlBuffer; b++) {
                renderer.renderBlock(blockStereoScratch, blockFrames);
                int len = blockFrames * 2;
                for (int i = 0; i < len; i++) {
                    float s = FastMath.clamp(blockStereoScratch[i], -1.0f, 1.0f);
                    directShortBuf.put((short) Math.round(s * 32767.0f));
                }
            }
            directShortBuf.flip();
            al.alBufferData(bufferId, OpenAlBindings.AL_FORMAT_STEREO16, directShortBuf, sampleRate);
        }
    }

    /**
     * Releases OpenAL source & buffers on the owning host thread. Idempotent.
     */
    public synchronized void disposeOpenAlResources() {
        if (ownershipMode == ThreadOwnershipMode.DEDICATED_THREAD) {
            stop();
            return;
        }
        if (sourceId == 0 && bufferIds == null) return;
        assertOwningThread("disposeOpenAlResources");
        safeDisposeInternal();
        state.set(State.STOPPED);
    }

    private void safeDisposeInternal() {
        renderer.setEventSchedulingDelayNanos(0);
        queuedAudioUpperBoundMs = 0;
        if (sourceId != 0) {
            try {
                al.alSourceStop(sourceId);
                int queued = al.alGetSourcei(sourceId, OpenAlBindings.AL_BUFFERS_QUEUED);
                while (queued-- > 0) {
                    al.alSourceUnqueueBuffers(sourceId);
                }
                al.alDeleteSources(sourceId);
            } catch (Throwable t) {
                recordDiagnostic("Error deleting OpenAL source", t);
            }
            sourceId = 0;
        }
        if (bufferIds != null) {
            for (int id : bufferIds) {
                if (id != 0) {
                    try {
                        al.alDeleteBuffers(id);
                    } catch (Throwable t) {
                        recordDiagnostic("Error deleting OpenAL buffer " + id, t);
                    }
                }
            }
            bufferIds = null;
        }
        owningThreadId = -1L;
    }

    /**
     * Stops streaming and releases resources safely (idempotent).
     * In {@link ThreadOwnershipMode#DEDICATED_THREAD} mode, waits for the worker thread to exit and dispose
     * its own OpenAL resources; if join times out, refuses unsafe cross-thread buffer deletion.
     */
    public synchronized void stop() {
        if (ownershipMode == ThreadOwnershipMode.DEDICATED_THREAD) {
            running.set(false);
            Thread t = renderThread;
            if (t != null) {
                t.interrupt();
                try {
                    t.join(1500);
                } catch (InterruptedException ie) {
                    Thread.currentThread().interrupt();
                }
                if (t.isAlive()) {
                    recordDiagnostic("Dedicated OpenAL render thread did not exit within 1500 ms; "
                            + "skipping unsafe cross-thread AL resource deletion", null);
                    state.set(State.ERROR);
                    return;
                }
                renderThread = null;
            }
            state.set(State.STOPPED);
        } else {
            disposeOpenAlResources();
        }
    }

    @Override
    public synchronized void close() {
        stop();
    }

    private void assertOwningThread(String operation) {
        long cur = Thread.currentThread().getId();
        if (owningThreadId != -1L && owningThreadId != cur) {
            String msg = "OpenAlStreamingOutput." + operation + " called from thread " + cur
                    + " but OpenAL resources are owned by thread " + owningThreadId;
            recordDiagnostic(msg, null);
            throw new IllegalStateException(msg);
        }
    }

    private void checkAlError(String stage) {
        int err = al.alGetError();
        if (err != 0) {
            lastAlErrorCode = err;
            recordDiagnostic("OpenAL error 0x" + Integer.toHexString(err) + " during " + stage, null);
        }
    }

    private void recordDiagnostic(String message, Throwable cause) {
        errorCount.incrementAndGet();
        String full = cause != null ? (message + ": " + cause.getMessage()) : message;
        lastErrorMessage = full;
        Consumer<String> listener = this.diagnosticListener;
        if (listener != null) {
            long now = System.nanoTime();
            if (now - lastDiagNanos >= DIAG_RATE_LIMIT_NANOS) {
                lastDiagNanos = now;
                try { listener.accept(full); } catch (Throwable ignored) {}
            }
        }
    }
}
