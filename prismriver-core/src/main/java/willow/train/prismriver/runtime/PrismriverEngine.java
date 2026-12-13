package willow.train.prismriver.runtime;

import willow.train.prismriver.api.AcousticEventState;
import willow.train.prismriver.api.AcousticEventQueue;
import willow.train.prismriver.api.WheelRailImpactEvent;
import willow.train.prismriver.api.AudioBlockRenderer;
import willow.train.prismriver.api.AudioConfig;
import willow.train.prismriver.api.DopplerMode;
import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.api.OutputMode;
import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.SoftLimiter;
import willow.train.prismriver.dsp.StereoReverb;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.TripleBufferSnapshotExchange;
import willow.train.prismriver.profile.MechanicalAcousticProfile;
import willow.train.prismriver.profile.TuningProfile;
import willow.train.prismriver.profile.VehiclePreset;
import willow.train.prismriver.propagation.CabinTransfer;
import willow.train.prismriver.propagation.DriverCabTransfer;
import willow.train.prismriver.propagation.FiniteLineSource;
import willow.train.prismriver.source.AmbientSource;
import willow.train.prismriver.source.BrakeSourceRouter;
import willow.train.prismriver.source.WheelRailImpactSource;
import willow.train.prismriver.source.TransientEventSource;

import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Main entry point for the CRH Parametric Train Audio Engine JAR.
 * Thread-safe architecture:
 * - Game/Simulation thread writes vehicle physics into {@link #beginSnapshotWrite()} / {@link #commitSnapshotWrite()}
 * - Direct lock-free trigger/switch methods are provided for air compressor, curve flange squeal,
 *   traction cooling blower, rail-switch clack, pantograph detachment arc, and tunnel portal ear pressure.
 * - Audio thread (OpenAL, JavaSound, or offline WAV exporter) invokes {@link #renderBlock(float[], int)}
 *   with zero heap allocations and zero blocking locks.
 */
public final class PrismriverEngine implements AudioBlockRenderer {

    private static final int MAX_TUNED_EQ_BANDS = 6;
    private static final int FFT_RING_SIZE = 4096;

    /**
     * Immutable JMM-safe snapshot of bus mute/solo/gain overrides published from UI/Game thread
     * and read wait-free (zero allocation) once per audio block on the audio thread.
     */
    private static final class BusControlSnapshot {
        final boolean[] muted;
        final boolean[] solo;
        final float[] gainOverrides;
        final boolean anySolo;

        BusControlSnapshot(boolean[] muted, boolean[] solo, float[] gainOverrides) {
            this.muted = muted;
            this.solo = solo;
            this.gainOverrides = gainOverrides;
            boolean s = false;
            for (int i = 0; i < solo.length; i++) {
                if (solo[i]) { s = true; break; }
            }
            this.anySolo = s;
        }

        static BusControlSnapshot defaults() {
            boolean[] m = new boolean[SourceBus.COUNT];
            boolean[] s = new boolean[SourceBus.COUNT];
            float[] g = new float[SourceBus.COUNT];
            for (int i = 0; i < SourceBus.COUNT; i++) g[i] = 1.0f;
            return new BusControlSnapshot(m, s, g);
        }
    }

    private final AudioConfig config;
    private final TripleBufferSnapshotExchange snapshotExchange;
    private final CabinTransfer cabinTransfer;
    private final DriverCabTransfer driverCabTransfer;
    private final FiniteLineSource exteriorLineSource;
    private final AmbientSource ambientSource;
    private final TransientEventSource transientEvents;
    private final AcousticEventQueue impactEvents;
    private final WheelRailImpactSource impactSource;
    private final BrakeSourceRouter brakeSources;
    private int lastLegacySnapshotSwitch, lastLegacyDirectSwitch;
    private final SoftLimiter safetyLimiter;
    private final RenderStats stats = new RenderStats();

    // Shared configuration state (atomic volatile swaps for safe live editing from UI/Game thread)
    private volatile VehiclePreset activePreset;
    private volatile VehicleAcousticGraph.TopologySnapshot activeTopology;
    private volatile OutputMode outputMode = OutputMode.TUNED;
    private volatile DopplerMode dopplerMode = DopplerMode.HYBRID;
    private volatile float masterGain = 1.0f;

    // Direct engine-level event switches & monotonic triggers (merged cleanly with AudioSnapshot.events)
    private volatile boolean directAirCompressorEnabled = false;
    private volatile boolean directTractionBlowerEnabled = true;
    private volatile float directCurveFlangeIntensity = 0.0f;
    private final AtomicInteger directSwitchSeq = new AtomicInteger(0);
    private volatile float directSwitchIntensity = 1.0f;
    private final AtomicInteger directArcSeq = new AtomicInteger(0);
    private volatile float directArcIntensity = 1.0f;
    private final AtomicInteger directTunnelPortalSeq = new AtomicInteger(0);
    private volatile boolean directTunnelEntering = true;
    private volatile float directTunnelSpeedMps;
    private int lastDirectTunnelSeq;
    private final AcousticEventState mergedEvents = new AcousticEventState();

    // Bus mixer controls (immutable JMM-safe snapshot for audio thread; serialized writes via busControlLock)
    private final Object busControlLock = new Object();
    private volatile BusControlSnapshot busControlSnapshot = BusControlSnapshot.defaults();
    private volatile boolean sharedEnvironmentBedEnabled = true;
    private final boolean[] effectiveMuted = new boolean[SourceBus.COUNT];
    private final float[] effectiveBusGains = new float[SourceBus.COUNT];
    private final float[] blockBusPeaks = new float[SourceBus.COUNT];

    // Cabin tunnel ear-pressure temporary high-frequency damping filters (continuous state)
    private final BiquadFilter earPressureLpL = new BiquadFilter();
    private final BiquadFilter subsonicL = new BiquadFilter();
    private final BiquadFilter subsonicR = new BiquadFilter();
    private final BiquadFilter earPressureLpR = new BiquadFilter();

    // TUNED stereo EQ cascade (continuous state)
    private final BiquadFilter[] tunedEqL = new BiquadFilter[MAX_TUNED_EQ_BANDS];
    private final BiquadFilter[] tunedEqR = new BiquadFilter[MAX_TUNED_EQ_BANDS];

    // User-adjustable 3-band Low/Mid/High stereo filter + algorithmic stereo reverb (zero allocation)
    private final BiquadFilter userLowEqL = new BiquadFilter();
    private final BiquadFilter userLowEqR = new BiquadFilter();
    private final BiquadFilter userMidEqL = new BiquadFilter();
    private final BiquadFilter userMidEqR = new BiquadFilter();
    private final BiquadFilter userHighEqL = new BiquadFilter();
    private final BiquadFilter userHighEqR = new BiquadFilter();
    private final StereoReverb stereoReverb;
    private final ListeningSpace listeningSpace;
    private final PortalTransit portalTransit = new PortalTransit();
    private float pressureDamping;
    private long spaceEpoch;

    // Pre-allocated stereo render buffers
    private final float[] mixL;
    private final float[] mixR;

    // Smooth fade on listener context switch (Cabin <-> DriverCab <-> Exterior)
    private ListenerType lastListenerType = null;
    private float listenerSwitchFade = 1.0f;

    // 20 TPS snapshot dead-reckoning / stall resilience tracking
    private long lastSnapshotTimestampNanos = Long.MIN_VALUE;
    private float snapshotAgeSec = 0.0f;
    private static final float MAX_EXTRAPOLATION_SEC = 0.15f;

    // Lock-free mono tap ring buffer for real-time FFT / spectrogram inspection
    private final float[] fftTapRing = new float[FFT_RING_SIZE];
    private volatile int fftTapWritePos = 0;

    public PrismriverEngine(AudioConfig config, VehiclePreset preset, VehicleAcousticGraph graph) {
        this(config, preset, graph, 0L);
    }

    /**
     * Creates a vehicle engine with an explicit reproducible {@code instanceSeed}.
     * Passing distinct seeds for different trains decorrelates broadband noise and phase across multi-train scenes,
     * while reusing the same seed reproduces identical output deterministically.
     */
    public PrismriverEngine(AudioConfig config, VehiclePreset preset, VehicleAcousticGraph graph, long instanceSeed) {
        this(config, preset, graph, instanceSeed, 1024, 16);
    }

    /** Configures bounded SPSC queue and impact voice capacity at construction time. */
    public PrismriverEngine(AudioConfig config, VehiclePreset preset, VehicleAcousticGraph graph, long instanceSeed,
                            int eventQueueCapacity, int impactVoiceCount) {
        long seedMix = instanceSeed * 0x9E3779B97F4A7C15L;
        this.config = config;
        this.activePreset = preset;
        this.activeTopology = graph != null ? graph.getSnapshot() : null;
        this.snapshotExchange = new TripleBufferSnapshotExchange(config.maxCarriages, config.maxBogies);
        this.cabinTransfer = new CabinTransfer(config.maxCarriages, config.blockSamples, instanceSeed);
        this.driverCabTransfer = new DriverCabTransfer(config.maxCarriages, config.blockSamples, instanceSeed);
        this.exteriorLineSource = new FiniteLineSource(
                config.sampleRate, config.blockSamples, config.maxDelayDistanceMeters,
                config.speedOfSoundMps, config.maxCarriages, config.maxBogies, instanceSeed);
        this.ambientSource = new AmbientSource(21001L ^ seedMix);
        this.transientEvents = new TransientEventSource(22003L ^ seedMix);
        this.impactEvents = new AcousticEventQueue(eventQueueCapacity);
        this.impactSource = new WheelRailImpactSource(config.sampleRate, config.speedOfSoundMps, impactVoiceCount, config.maxCarriages, 23003L ^ seedMix);
        this.brakeSources = new BrakeSourceRouter(config.sampleRate, config.maxCarriages, 24001L ^ seedMix, config.speedOfSoundMps);
        this.safetyLimiter = new SoftLimiter(preset != null ? preset.tuning.limiterThreshold : 0.92f);
        this.stereoReverb = new StereoReverb(config.sampleRate);
        this.listeningSpace = new ListeningSpace(config.sampleRate);
        subsonicL.configure(BiquadFilter.FilterType.HIGHPASS, config.sampleRate, 18, 0.707f, 0);
        subsonicR.configure(BiquadFilter.FilterType.HIGHPASS, config.sampleRate, 18, 0.707f, 0);

        this.mixL = new float[config.blockSamples];
        this.mixR = new float[config.blockSamples];

        for (int i = 0; i < MAX_TUNED_EQ_BANDS; i++) {
            tunedEqL[i] = new BiquadFilter();
            tunedEqR[i] = new BiquadFilter();
        }
        if (preset != null) {
            this.outputMode = preset.tuning.defaultMode;
            this.dopplerMode = preset.exterior.defaultDopplerMode;
        }
    }

    @Override
    public AudioConfig getConfig() { return config; }
    @Override
    public void recordOutputUnderrun() { stats.incrementUnderruns(); }
    @Override
    public void setEventSchedulingDelayNanos(long delayNanos) { impactSource.setEventSchedulingDelayNanos(delayNanos); }
    public VehiclePreset getPreset() { return activePreset; }
    public RenderStats getStats() { return stats; }
    /** Single game-thread producer; events must be ordered by timestamp within an epoch. */
    public boolean offerWheelRailImpact(WheelRailImpactEvent event) { return impactEvents.offer(event); }
    public AcousticEventQueue getImpactEventQueue() { return impactEvents; }
    public FiniteLineSource getExteriorLineSource() { return exteriorLineSource; }

    /**
     * Controls whether this engine renders the shared stationary environment bed (open-field floor & natural wind).
     * {@link MultiVehicleAudioMixer} automatically enables this on only one active vehicle so multi-train scenes
     * never multiply ambient background wind by vehicle count.
     */
    public void setSharedEnvironmentBedEnabled(boolean enabled) {
        this.sharedEnvironmentBedEnabled = enabled;
    }

    public boolean isSharedEnvironmentBedEnabled() {
        return sharedEnvironmentBedEnabled;
    }

    public void setPreset(VehiclePreset preset) {
        this.activePreset = preset;
        if (preset != null) {
            this.safetyLimiter.setThreshold(preset.tuning.limiterThreshold);
        }
    }

    public void updateTopology(VehicleAcousticGraph graph) {
        this.activeTopology = graph != null ? graph.getSnapshot() : null;
    }

    public void updateTopologySnapshot(VehicleAcousticGraph.TopologySnapshot snapshot) {
        this.activeTopology = snapshot;
    }

    public OutputMode getOutputMode() { return outputMode; }
    public void setOutputMode(OutputMode mode) { if (mode != null) this.outputMode = mode; }

    public DopplerMode getDopplerMode() { return dopplerMode; }
    public void setDopplerMode(DopplerMode mode) { if (mode != null) this.dopplerMode = mode; }

    public float getMasterGain() { return masterGain; }
    public void setMasterGain(float gain) { this.masterGain = FastMath.clamp(gain, 0.0f, 2.0f); }

    /** Clears internal reverb delay buffers (useful when teleporting/switching scenes in tests). */
    public void resetReverb() {
        this.stereoReverb.reset();
        this.listeningSpace.reset();
    }

    public void setBusMuted(SourceBus bus, boolean muted) {
        synchronized (busControlLock) {
            BusControlSnapshot cur = this.busControlSnapshot;
            if (cur.muted[bus.ordinal()] == muted) return;
            boolean[] nextM = cur.muted.clone();
            nextM[bus.ordinal()] = muted;
            this.busControlSnapshot = new BusControlSnapshot(nextM, cur.solo, cur.gainOverrides);
        }
    }

    public boolean isBusMuted(SourceBus bus) { return busControlSnapshot.muted[bus.ordinal()]; }

    public void setBusSolo(SourceBus bus, boolean solo) {
        synchronized (busControlLock) {
            BusControlSnapshot cur = this.busControlSnapshot;
            if (cur.solo[bus.ordinal()] == solo) return;
            boolean[] nextS = cur.solo.clone();
            nextS[bus.ordinal()] = solo;
            this.busControlSnapshot = new BusControlSnapshot(cur.muted, nextS, cur.gainOverrides);
        }
    }

    public boolean isBusSolo(SourceBus bus) { return busControlSnapshot.solo[bus.ordinal()]; }

    public void setBusGainOverride(SourceBus bus, float gain) {
        float clamped = FastMath.clamp(gain, 0.0f, 2.0f);
        synchronized (busControlLock) {
            BusControlSnapshot cur = this.busControlSnapshot;
            if (Math.abs(cur.gainOverrides[bus.ordinal()] - clamped) < 1.0e-5f) return;
            float[] nextG = cur.gainOverrides.clone();
            nextG[bus.ordinal()] = clamped;
            this.busControlSnapshot = new BusControlSnapshot(cur.muted, cur.solo, nextG);
        }
    }

    // === Mod-facing Event & Auxiliary State Switches / Triggers ===

    /** Turn air compressor ON (spin-up + rhythmic pulse) or OFF (pneumatic unloader exhaust hiss). */
    public void setAirCompressorEnabled(boolean enabled) {
        this.directAirCompressorEnabled = enabled;
    }

    public boolean isAirCompressorEnabled() {
        return directAirCompressorEnabled;
    }

    /** Enable/disable traction motor cooling blower. */
    public void setTractionBlowerEnabled(boolean enabled) {
        this.directTractionBlowerEnabled = enabled;
    }

    public boolean isTractionBlowerEnabled() {
        return directTractionBlowerEnabled;
    }

    /** Set curve wheel-flange squeal intensity in [0, 1] (driven by track curvature / lateral creep). */
    public void setCurveFlangeIntensity(float intensity) {
        this.directCurveFlangeIntensity = FastMath.clamp(intensity, 0.0f, 1.0f);
    }

    public float getCurveFlangeIntensity() {
        return directCurveFlangeIntensity;
    }

    /** Legacy demonstration: trigger one generic frog impact at the listener, not a real wheelset crossing. */
    public void triggerSwitchImpact(float intensity) {
        this.directSwitchIntensity = FastMath.clamp(intensity, 0.0f, 1.5f);
        this.directSwitchSeq.incrementAndGet();
    }

    /** Trigger a high-voltage pantograph detachment arc crackle. */
    public void triggerPantographArc(float intensity) {
        this.directArcIntensity = FastMath.clamp(intensity, 0.25f, 1.5f);
        this.directArcSeq.incrementAndGet();
    }

    /**
     * Explicitly trigger a tunnel entry or exit portal pressure wave + cabin ear-pressure sensation.
     * (Also triggered automatically whenever {@code listener.environmentType} enters or exits {@link EnvironmentType#TUNNEL}.)
     */
    public void triggerTunnelPortal(boolean entering, float speedMps) {
        this.directTunnelEntering = entering;
        this.directTunnelSpeedMps = Math.abs(speedMps);
        this.directTunnelPortalSeq.incrementAndGet();
    }

    /**
     * Game Thread API: obtain private snapshot slot to populate physics state without allocation.
     */
    public AudioSnapshot beginSnapshotWrite() {
        return snapshotExchange.beginWrite();
    }

    /**
     * Game Thread API: atomically publish the populated snapshot to the audio thread.
     */
    public void commitSnapshotWrite() {
        snapshotExchange.commitWrite();
    }

    /**
     * Copies the most recent {@code count} mono samples from the output tap for GUI FFT/Spectrogram rendering.
     */
    public void copyRecentMonoSamples(float[] dest, int count) {
        int n = Math.min(count, FFT_RING_SIZE);
        int wp = fftTapWritePos;
        int start = (wp - n) & (FFT_RING_SIZE - 1);
        for (int i = 0; i < n; i++) {
            dest[i] = fftTapRing[(start + i) & (FFT_RING_SIZE - 1)];
        }
    }

    /**
     * Feeds an externally mixed interleaved stereo block (e.g., from {@link TrainMeetingCoupler})
     * into the lock-free FFT tap ring buffer for real-time Studio spectrum/waterfall inspection.
     * Zero heap allocation.
     */
    public void pushFftTapInterleaved(float[] interleavedStereo, int frames) {
        int wp = fftTapWritePos;
        int mask = FFT_RING_SIZE - 1;
        for (int i = 0; i < frames; i++) {
            fftTapRing[wp] = 0.5f * (interleavedStereo[i * 2] + interleavedStereo[i * 2 + 1]);
            wp = (wp + 1) & mask;
        }
        fftTapWritePos = wp;
    }

    /**
     * Audio Thread hot path: renders {@code frames} stereo Float32 interleaved samples into {@code interleavedStereoOut}.
     * Strictly zero heap allocation and wait-free.
     */
    public void renderBlock(float[] interleavedStereoOut, int frames) {
        long t0 = System.nanoTime();
        int n = Math.min(frames, config.blockSamples);
        renderToInternalMix(n);

        // Apply master gain, listener crossfade, safety anti-clipping limiter, and interleave stereo
        float g = masterGain * listenerSwitchFade;
        float pkL = 0.0f;
        float pkR = 0.0f;
        int wp = fftTapWritePos;
        int mask = FFT_RING_SIZE - 1;

        for (int i = 0; i < n; i++) {
            float l = safetyLimiter.processSample(mixL[i] * g);
            float r = safetyLimiter.processSample(mixR[i] * g);
            interleavedStereoOut[i * 2] = l;
            interleavedStereoOut[i * 2 + 1] = r;

            float al = Math.abs(l);
            float ar = Math.abs(r);
            if (al > pkL) pkL = al;
            if (ar > pkR) pkR = ar;

            fftTapRing[wp] = 0.5f * (l + r);
            wp = (wp + 1) & mask;
        }
        fftTapWritePos = wp;

        // Smooth decay peak meters
        stats.masterPeakL = Math.max(pkL, stats.masterPeakL * 0.86f);
        stats.masterPeakR = Math.max(pkR, stats.masterPeakR * 0.86f);
        for (int b = 0; b < SourceBus.COUNT; b++) {
            stats.busPeaks[b] = Math.max(blockBusPeaks[b], stats.busPeaks[b] * 0.85f);
        }

        stats.recordBlockNanos(System.nanoTime() - t0);
    }

    /**
     * Multi-train linear PCM mixing entry point (Spec Section 9.4 & 11.4):
     * renders this vehicle's block and ADDS its pre-limiter linear stereo signal into {@code dstL}/{@code dstR}.
     * Strictly zero heap allocation.
     */
    public void renderBlockAddLinear(float[] dstL, float[] dstR, int frames) {
        long t0 = System.nanoTime();
        int n = Math.min(frames, config.blockSamples);
        renderToInternalMix(n);

        float g = masterGain * listenerSwitchFade;
        float pkL = 0.0f;
        float pkR = 0.0f;
        for (int i = 0; i < n; i++) {
            float l = mixL[i] * g;
            float r = mixR[i] * g;
            dstL[i] += l;
            dstR[i] += r;
            float al = Math.abs(l);
            float ar = Math.abs(r);
            if (al > pkL) pkL = al;
            if (ar > pkR) pkR = ar;
        }
        stats.masterPeakL = Math.max(pkL, stats.masterPeakL * 0.86f);
        stats.masterPeakR = Math.max(pkR, stats.masterPeakR * 0.86f);
        for (int b = 0; b < SourceBus.COUNT; b++) {
            stats.busPeaks[b] = Math.max(blockBusPeaks[b], stats.busPeaks[b] * 0.85f);
        }
        stats.recordBlockNanos(System.nanoTime() - t0);
    }

    private void renderToInternalMix(int n) {
        for (int i = 0; i < n; i++) {
            mixL[i] = 0.0f;
            mixR[i] = 0.0f;
        }
        for (int b = 0; b < SourceBus.COUNT; b++) {
            blockBusPeaks[b] = 0.0f;
        }

        AudioSnapshot snap = snapshotExchange.acquireLatestRead();
        VehiclePreset preset = this.activePreset;
        VehicleAcousticGraph.TopologySnapshot topo = this.activeTopology;

        if (snap != null && snap.valid && preset != null && topo != null
                && snap.carriageCount == topo.carriageCount && snap.bogieCount == topo.bogieCount
                && snap.carriageCount > 0 && snap.carriageCount <= config.maxCarriages
                && snap.bogieCount >= 0 && snap.bogieCount <= config.maxBogies) {
            float blockDurSec = n / (float) config.sampleRate;
            if (snap.timestampNanos != 0L) {
                if (snap.timestampNanos != lastSnapshotTimestampNanos) {
                    lastSnapshotTimestampNanos = snap.timestampNanos;
                    snapshotAgeSec = 0.0f;
                } else {
                    snapshotAgeSec = Math.min(MAX_EXTRAPOLATION_SEC, snapshotAgeSec + blockDurSec);
                }
            } else {
                snapshotAgeSec = 0.0f;
            }

            // Merge snapshot event state with direct engine-level switches/triggers (zero allocation)
            mergedEvents.airCompressorEnabled = snap.events.airCompressorEnabled || directAirCompressorEnabled;
            mergedEvents.tractionBlowerEnabled = snap.events.tractionBlowerEnabled && directTractionBlowerEnabled;
            mergedEvents.curveFlangeIntensity = Math.max(snap.events.curveFlangeIntensity, directCurveFlangeIntensity);
            mergedEvents.switchImpactSeq = snap.events.switchImpactSeq + directSwitchSeq.get();
            mergedEvents.switchImpactIntensity = Math.max(snap.events.switchImpactIntensity, directSwitchIntensity);
            mergedEvents.pantographArcSeq = snap.events.pantographArcSeq + directArcSeq.get();
            mergedEvents.pantographArcIntensity = Math.max(snap.events.pantographArcIntensity, directArcIntensity);
            int directSeq = directTunnelPortalSeq.get();
            boolean directPortal = directSeq != lastDirectTunnelSeq;
            lastDirectTunnelSeq = directSeq;
            mergedEvents.tunnelPortalSeq = snap.events.tunnelPortalSeq + directSeq;
            mergedEvents.tunnelPortalEntering = directPortal ? directTunnelEntering : snap.events.tunnelPortalEntering;
            mergedEvents.tunnelPortalSpeedMps = directPortal ? directTunnelSpeedMps : snap.events.tunnelPortalSpeedMps;

            // Temporarily mirror merged continuous switches into snap.events for routers
            float origFlange = snap.events.curveFlangeIntensity;
            boolean origBlower = snap.events.tractionBlowerEnabled;
            snap.events.curveFlangeIntensity = mergedEvents.curveFlangeIntensity;
            snap.events.tractionBlowerEnabled = mergedEvents.tractionBlowerEnabled;

            // Read immutable bus control snapshot once per block (strict JMM happens-before, 0 B allocation)
            BusControlSnapshot busCtrl = this.busControlSnapshot;
            for (int b = 0; b < SourceBus.COUNT; b++) {
                effectiveMuted[b] = busCtrl.anySolo ? !busCtrl.solo[b] : busCtrl.muted[b];
                effectiveBusGains[b] = preset.tuning.busGains[b] * busCtrl.gainOverrides[b];
            }

            ListenerType lisType = snap.listener.type;
            EnvironmentType reported = snap.listener.environmentType != null
                    ? snap.listener.environmentType : EnvironmentType.VIADUCT;
            EnvironmentType envType = portalTransit.local(snap, topo, reported, blockDurSec);
            if (lastListenerType != lisType || spaceEpoch != snap.sessionEpoch) {
                transientEvents.resetPortals();
                spaceEpoch = snap.sessionEpoch;
                listeningSpace.reset();
                pressureDamping = 0;
                lastListenerType = lisType;
                listenerSwitchFade = 0.0f;
                if (lisType == ListenerType.EXTERIOR) {
                    exteriorLineSource.resetTransientState();
                }
            }
            if (listenerSwitchFade < 1.0f) {
                listenerSwitchFade = Math.min(1.0f, listenerSwitchFade + blockDurSec / 0.045f);
            }

            stats.activeListenerType = lisType;
            stats.activeEnvironmentType = envType;

            switch (lisType) {
                case PASSENGER_CABIN -> {
                    cabinTransfer.renderBlock(preset, topo, snap,
                            config.cabinMaxHops, config.cabinMaxDistanceMeters,
                            effectiveBusGains, effectiveMuted,
                            mixL, mixR, blockBusPeaks, n, config.sampleRate, envType == EnvironmentType.TUNNEL);
                    stats.activeModulationStage = cabinTransfer.getLastActiveStageId();
                    stats.resolvedCabinCarriages = cabinTransfer.getLastResolvedCarriages();
                    stats.activeLodSegments = 0;
                    stats.activeTractionClusters = 0;
                }
                case DRIVER_CAB -> {
                    driverCabTransfer.renderBlock(preset, topo, snap,
                            effectiveBusGains, effectiveMuted,
                            mixL, mixR, blockBusPeaks, n, config.sampleRate);
                    stats.activeModulationStage = driverCabTransfer.getLastActiveStageId();
                    stats.resolvedCabinCarriages = 1;
                    stats.activeLodSegments = 0;
                    stats.activeTractionClusters = 0;
                }
                case EXTERIOR -> {
                    exteriorLineSource.renderBlock(preset, topo, snap,
                            this.dopplerMode, config.speedOfSoundMps, snapshotAgeSec,
                            effectiveBusGains, effectiveMuted,
                            mixL, mixR, blockBusPeaks, n, config.sampleRate);
                    stats.activeModulationStage = exteriorLineSource.getLastActiveStageId();
                    stats.activeLodSegments = exteriorLineSource.getActiveLodSegments();
                    stats.activeTractionClusters = exteriorLineSource.getActiveClusterCount();
                    stats.dominantBogieProfile = exteriorLineSource.getDominantProfileId();
                    stats.dominantBogieShare = exteriorLineSource.getDominantShare();
                    stats.resolvedCabinCarriages = 0;
                }
            }

            // Restore snapshot fields
            snap.events.curveFlangeIntensity = origFlange;
            snap.events.tractionBlowerEnabled = origBlower;

            // AMBIENT environment soundscape (natural wind, viaduct rumble, noise barrier, platform canopy, tunnel roar)
            float ambBusGain = effectiveMuted[SourceBus.AMBIENT.ordinal()] ? 0.0f : effectiveBusGains[SourceBus.AMBIENT.ordinal()];
            float mechBusGain = effectiveMuted[SourceBus.MOTOR_MECHANICAL.ordinal()] ? 0.0f : effectiveBusGains[SourceBus.MOTOR_MECHANICAL.ordinal()];
            float extDist = (lisType == ListenerType.EXTERIOR)
                    ? (exteriorLineSource.getActiveLodSegments() > 0 ? exteriorLineSource.vizNearestDistanceMeters : Float.POSITIVE_INFINITY)
                    : 0.0f;

            float proximity = lisType == ListenerType.EXTERIOR ? exteriorLineSource.getProximity() : 1.0f;
            ambientSource.renderStereoAdd(preset.ambient, envType, lisType,
                    snap.listener.ambientWindSpeedMps(), snap.trainSpeedMps, extDist,
                    sharedEnvironmentBedEnabled,
                    ambBusGain, mixL, mixR, blockBusPeaks, SourceBus.AMBIENT.ordinal(),
                    n, config.sampleRate);

            // Check whether current carriage (or consist) has pantograph equipped
            boolean pantoPresent = false;
            if (lisType == ListenerType.EXTERIOR) {
                for (int c = 0; c < snap.carriageCount; c++) {
                    if (snap.carriages[c].roofEquipmentActive) { pantoPresent = true; break; }
                }
            } else if (snap.carriageCount > 0) {
                int ci = Math.max(0, Math.min(snap.carriageCount - 1, snap.listener.carriageIndex));
                pantoPresent = snap.carriages[ci].roofEquipmentActive;
            }
            MechanicalAcousticProfile defaultMech = preset.getFallbackMechanical();

            // Legacy counters have no individual timestamps or amplitudes; the real event queue does.
            int snapshotSwitch = snap.events.switchImpactSeq;
            if (snapshotSwitch != lastLegacySnapshotSwitch) {
                lastLegacySnapshotSwitch = snapshotSwitch;
                impactSource.triggerDemo(snap, snap.events.switchImpactIntensity, stats);
            }
            int directSwitch = directSwitchSeq.get();
            if (directSwitch != lastLegacyDirectSwitch) {
                int count = Math.min(32, Math.max(1, directSwitch - lastLegacyDirectSwitch));
                lastLegacyDirectSwitch = directSwitch;
                for (int i = 0; i < count; i++) impactSource.triggerDemo(snap, directSwitchIntensity, stats);
            }
            int wheelBus = SourceBus.WHEEL_RAIL.ordinal();
            float wheelGain = effectiveMuted[wheelBus] ? 0 : effectiveBusGains[wheelBus];
            float impactGain = preset.wheelRailImpact != null ? preset.wheelRailImpact.masterGain
                    : (defaultMech != null ? defaultMech.switchImpactGain : .58f);
            if (!Float.isFinite(impactGain)) impactGain = 0;
            impactGain = Math.max(0, Math.min(4, impactGain));
            impactSource.render(impactEvents, snap, topo, wheelGain, impactGain, mixL, mixR, blockBusPeaks,
                    wheelBus, n, stats, preset);
            int brakeBus = SourceBus.BRAKE.ordinal();
            brakeSources.render(preset, snap, topo, effectiveMuted[brakeBus] ? 0 : effectiveBusGains[brakeBus],
                    mixL, mixR, blockBusPeaks, brakeBus, n);

            // Discrete/stateful events: compressor, pantograph arc, tunnel pressure and ear pressure
            // Pressure starts at the nose. Reflection and airflow changes follow the occupied car.
            transientEvents.processBlockAdd(mergedEvents, reported, lisType,
                    defaultMech, preset.ambient, snap.simulationPaused ? 0 : snap.trainSpeedMps, pantoPresent,
                    mechBusGain * proximity, ambBusGain * proximity, mixL, mixR, blockBusPeaks,
                    SourceBus.MOTOR_MECHANICAL.ordinal(), SourceBus.AMBIENT.ordinal(),
                    n, config.sampleRate, topo.trainLength);

            // Apply subtle cabin ear-pressure high-frequency damping when entering/exiting tunnel
            float earP = transientEvents.getEarPressureAmount();
            stats.earPressureAmount = earP;
            pressureDamping += (earP - pressureDamping) * (1 - (float) Math.exp(-blockDurSec / .065f));
            if (lisType != ListenerType.EXTERIOR && pressureDamping > 0.01f) {
                // Smoothly dips ear clarity down to ~1.4 kHz at peak pressure and pops back open
                float earCutoff = 18000 / (1 + pressureDamping * 7.5f);
                earPressureLpL.configure(BiquadFilter.FilterType.LOWPASS, config.sampleRate, earCutoff, 0.72f, 0.0f);
                earPressureLpR.configure(BiquadFilter.FilterType.LOWPASS, config.sampleRate, earCutoff, 0.72f, 0.0f);
                earPressureLpL.processBlockInPlace(mixL, n);
                earPressureLpR.processBlockInPlace(mixR, n);
            }

            // Apply TUNED mode bounded aesthetic EQ (bypassed cleanly in RAW mode for exact A/B)
            if (this.outputMode == OutputMode.TUNED) {
                List<TuningProfile.EqBand> bands = preset.tuning.tunedEqBands;
                int bc = Math.min(MAX_TUNED_EQ_BANDS, bands.size());
                for (int i = 0; i < bc; i++) {
                    TuningProfile.EqBand band = bands.get(i);
                    BiquadFilter.FilterType ft = band.filterType != null ? band.filterType : BiquadFilter.FilterType.PEAKING;
                    tunedEqL[i].configure(ft, config.sampleRate, band.freqHz, band.q, band.gainDb);
                    tunedEqR[i].configure(ft, config.sampleRate, band.freqHz, band.q, band.gainDb);
                    tunedEqL[i].processBlockInPlace(mixL, n);
                    tunedEqR[i].processBlockInPlace(mixR, n);
                }
            }

            // Apply user-adjustable 3-band Low / Mid / High filter (cabin & cab interior tone shaping;
            // exterior uses its own dedicated open-air speed-regime balance so cabin bass boost never muddies trackside audio)
            TuningProfile tp = preset.tuning;
            if (tp.userEqEnabled && lisType != ListenerType.EXTERIOR) {
                if (Math.abs(tp.lowEqGainDb) > 0.02f) {
                    userLowEqL.configure(BiquadFilter.FilterType.LOWSHELF, config.sampleRate, tp.lowEqFreqHz, 0.707f, tp.lowEqGainDb);
                    userLowEqR.configure(BiquadFilter.FilterType.LOWSHELF, config.sampleRate, tp.lowEqFreqHz, 0.707f, tp.lowEqGainDb);
                    userLowEqL.processBlockInPlace(mixL, n);
                    userLowEqR.processBlockInPlace(mixR, n);
                }
                if (Math.abs(tp.midEqGainDb) > 0.02f) {
                    userMidEqL.configure(BiquadFilter.FilterType.PEAKING, config.sampleRate, tp.midEqFreqHz, tp.midEqQ, tp.midEqGainDb);
                    userMidEqR.configure(BiquadFilter.FilterType.PEAKING, config.sampleRate, tp.midEqFreqHz, tp.midEqQ, tp.midEqGainDb);
                    userMidEqL.processBlockInPlace(mixL, n);
                    userMidEqR.processBlockInPlace(mixR, n);
                }
                if (Math.abs(tp.highEqGainDb) > 0.02f) {
                    userHighEqL.configure(BiquadFilter.FilterType.HIGHSHELF, config.sampleRate, tp.highEqFreqHz, 0.707f, tp.highEqGainDb);
                    userHighEqR.configure(BiquadFilter.FilterType.HIGHSHELF, config.sampleRate, tp.highEqFreqHz, 0.707f, tp.highEqGainDb);
                    userHighEqL.processBlockInPlace(mixL, n);
                    userHighEqR.processBlockInPlace(mixR, n);
                }
            }

            subsonicL.processBlockInPlace(mixL, n);
            subsonicR.processBlockInPlace(mixR, n);

            listeningSpace.process(mixL, mixR, n, lisType, envType,
                    this.outputMode == OutputMode.TUNED, tp.reverbEnabled);
            // Apply stereo reverb: cabin uses user's tuned coach reverb; exterior adapts to open-air / platform canopy / tunnel
            if (lisType == ListenerType.EXTERIOR) {
                float extWet, extRoom, extDamp;
                switch (envType) {
                    case STATION_PLATFORM -> { extWet = 0.14f; extRoom = 0.56f; extDamp = 0.45f; }
                    case NOISE_BARRIER -> { extWet = 0.16f; extRoom = 0.38f; extDamp = 0.55f; }
                    case TUNNEL -> { extWet = 0.26f; extRoom = 0.84f; extDamp = 0.32f; }
                    default -> { extWet = 0.025f; extRoom = 0.32f; extDamp = 0.65f; }
                }
                stereoReverb.processStereoInPlace(mixL, mixR, n, tp.reverbEnabled, extWet, extRoom, extDamp, 0.88f);
            } else {
                stereoReverb.processStereoInPlace(mixL, mixR, n,
                        tp.reverbEnabled, tp.reverbWet, tp.reverbRoomSize, tp.reverbDamping, tp.reverbWidth);
            }
        }
    }
}
