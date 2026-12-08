package willow.train.prismriver.source;

import willow.train.prismriver.api.AcousticEventQueue;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.api.TrackImpactType;
import willow.train.prismriver.api.WheelRailImpactEvent;
import willow.train.prismriver.dsp.ModalResonatorBank;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.graph.LocalSourceResolver;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.BogieRuntimeState;
import willow.train.prismriver.runtime.RenderStats;
import willow.train.prismriver.profile.VehiclePreset;
import willow.train.prismriver.profile.TrackAcousticProfile;

/** Bounded, allocation-free wheelset impacts; the rail and wheel have separate modal and spatial paths. */
public final class WheelRailImpactSource {
    private static final long MAX_LATE_NANOS = 50_000_000L;
    private static final int RECENT_IDS = 256;
    private final Voice[] voices;
    private final int voiceBudget;
    private final long[] recentIds = new long[RECENT_IDS];
    private int recentCount, recentCursor;
    private final LocalSourceResolver resolver;
    private final int sampleRate;
    private final float soundSpeed;
    private long epoch = Long.MIN_VALUE, topology = Long.MIN_VALUE;
    private double simulationNanos;
    private boolean clockReady;
    private volatile long requestedDelayNanos;
    private long appliedDelayNanos;
    private long lastClockSnapshotNanos = Long.MIN_VALUE;

    /** Set by an output backend before rendering; zero keeps offline sample-time tests exact. */
    public void setEventSchedulingDelayNanos(long delay) { requestedDelayNanos = Math.max(0, Math.min(1_000_000_000L, delay)); }

    private static final class Voice {
        final ModalResonatorBank rail = new ModalResonatorBank(5);
        final ModalResonatorBank wheel = new ModalResonatorBank(5);
        final NoiseGenerator noise;
        final BiquadFilter structuralLow = new BiquadFilter();
        final BiquadFilter structuralMid = new BiquadFilter();
        final float textureDecay;
        float textureEnvelope;
        boolean active;
        int age, delay, fadeSamples, attackSamples, carriageIndex;
        long bogieId;
        double railX, railY, railZ, wheelX, wheelY, wheelZ;
        float vx, vy, vz, strength, railL, railR, wheelL, wheelR;
        Voice(int rate, long seed) {
            noise = new NoiseGenerator(seed);
            structuralLow.configure(BiquadFilter.FilterType.LOWPASS, rate, 210, .8f, 0);
            structuralMid.configure(BiquadFilter.FilterType.BANDPASS, rate, 520, .7f, 0);
            textureDecay = (float) Math.exp(-1.0 / (rate * .032));
            // Aperiodic structure response carries the bass. Only short metal modes remain;
            // fixed low-frequency sinusoids made every strike sound like the same tuned drum.
            add(rail, rate, 410, .014f, .035f); add(rail, rate, 760, .010f, .020f);
            add(rail, rate, 1050, .007f, .012f);
            add(wheel, rate, 1750, .008f, .015f); add(wheel, rate, 2630, .006f, .008f);
            add(wheel, rate, 3870, .004f, .004f);
        }
        private static void add(ModalResonatorBank bank, int sr, float f, float tau, float gain) {
            if (f < sr * .45f) bank.addMode(sr, f, tau, gain);
        }
        void clear() { active = false; rail.reset(); wheel.reset(); structuralLow.resetState(); structuralMid.resetState(); }
    }

    public WheelRailImpactSource(int sampleRate, float soundSpeed, int voiceCount, int maxCarriages, long seed) {
        this.sampleRate = sampleRate; this.soundSpeed = Math.max(1, soundSpeed);
        resolver = new LocalSourceResolver(maxCarriages);
        voiceBudget = Math.max(1, voiceCount);
        // Two reserve voices allow a quiet old voice to fade while a near strike starts immediately.
        voices = new Voice[voiceBudget + 2];
        for (int i = 0; i < voices.length; i++) voices[i] = new Voice(sampleRate, seed + i * 997L);
    }

    private void epochChanged(AudioSnapshot snap) {
        epoch = snap.sessionEpoch; topology = snap.topologyVersion;
        recentCount = recentCursor = 0;
        fadeOldVoices();
        appliedDelayNanos = requestedDelayNanos;
        simulationNanos = (double) snap.timestampNanos - appliedDelayNanos;
        clockReady = snap.timestampNanos != 0;
        lastClockSnapshotNanos = snap.timestampNanos;
    }

    private void fadeOldVoices() {
        for (Voice v : voices) if (v.active) {
            if (v.delay > 0) v.clear(); // an old, not-yet-audible wave must never play after relocation
            else v.fadeSamples = Math.max(1, sampleRate / 100);
        }
    }

    /** Legacy API creates a single immediate demonstration impact, never a simulated second axle. */
    public void triggerDemo(AudioSnapshot snap, float intensity, RenderStats stats) {
        if (snap == null || snap.simulationPaused) return;
        if (epoch != snap.sessionEpoch) epochChanged(snap);
        WheelRailImpactEvent e = demo;
        e.sessionEpoch = snap.sessionEpoch; e.topologyRevision = snap.topologyVersion;
        e.carriageIndex = snap.listener.carriageIndex; e.bogieId = 0;
        e.x = snap.listener.x; e.y = snap.listener.y; e.z = snap.listener.z;
        e.vx = e.vy = e.vz = 0; e.speedMps = Math.max(1, Math.abs(snap.trainSpeedMps));
        e.severity = Float.isFinite(intensity) ? Math.max(0, Math.min(1.5f, intensity)) : 0;
        e.type = TrackImpactType.FIXED_FROG;
        e.discontinuityHeightM = e.discontinuityLengthM = e.effectiveUnsprungMassKg = Float.NaN;
        startVoice(e, snap, stats, false, null);
    }
    private final WheelRailImpactEvent demo = new WheelRailImpactEvent();

    private boolean seen(long id) {
        for (int i = 0; i < recentCount; i++) if (recentIds[i] == id) return true;
        recentIds[recentCursor] = id;
        recentCursor = (recentCursor + 1) % RECENT_IDS;
        if (recentCount < RECENT_IDS) recentCount++;
        return false;
    }

    private void startVoice(WheelRailImpactEvent e, AudioSnapshot snap, RenderStats stats, boolean late, VehiclePreset preset) {
        if (snap.listener.type != ListenerType.EXTERIOR && e.carriageIndex >= 0
                && e.carriageIndex != snap.listener.carriageIndex) {
            boolean local = false;
            for (int c = 0; c < resolver.resolvedCount; c++)
                if (resolver.resolvedCarriageIndices[c] == e.carriageIndex) { local = true; break; }
            if (!local) { stats.impactEventsCulled++; return; }
        }
        if (snap.listener.type == ListenerType.EXTERIOR) {
            double dx = e.x - snap.listener.x, dy = e.y - snap.listener.y, dz = e.z - snap.listener.z;
            if (dx * dx + dy * dy + dz * dz > 240.0 * 240.0) { stats.impactEventsCulled++; return; }
        }
        float severity = Math.max(0, Math.min(1.5f, e.severity));
        float speed = Math.abs(e.speedMps);
        if (severity == 0 || speed < 1.0e-4f) return;
        float response;
        if (Float.isFinite(e.discontinuityHeightM) && Float.isFinite(e.discontinuityLengthM)
                && e.discontinuityLengthM > 0) {
            float slope = Math.min(.15f, Math.abs(e.discontinuityHeightM) / e.discontinuityLengthM);
            float mass = Float.isFinite(e.effectiveUnsprungMassKg)
                    ? Math.max(10, Math.min(2000, e.effectiveUnsprungMassKg)) : 450;
            response = Math.min(5.5f, mass * speed * slope / 112.5f);
        } else {
            response = Math.min(5.5f, speed / 25.0f);
        }
        TrackAcousticProfile track = preset == null ? null : preset.getTrackAcoustic(e.trackProfileRef);
        response *= track != null ? track.gain(e.type)
                : e.type == TrackImpactType.WELD_IRREGULARITY || e.type == TrackImpactType.MOVABLE_FROG ? .5f : 1;
        if (response <= 0) return;
        float strength = Math.min(4.0f, response * severity) * .45f;
        float incomingPriority = strength * attenuation(e.x, e.y, e.z, snap);
        Voice chosen = null, victim = null;
        float weakest = Float.POSITIVE_INFINITY;
        int active = 0;
        for (Voice candidate : voices) {
            if (!candidate.active) { if (chosen == null) chosen = candidate; continue; }
            active++;
            if (candidate.fadeSamples > 0) continue;
            float priority = candidate.strength * attenuation(candidate.wheelX, candidate.wheelY, candidate.wheelZ, snap)
                    * (.04f + candidate.textureEnvelope);
            if (priority < weakest) { weakest = priority; victim = candidate; }
        }
        if (active >= voiceBudget) {
            if (victim == null || incomingPriority <= weakest) { stats.impactVoiceOverflows++; return; }
            if (victim.delay > 0) { victim.clear(); chosen = victim; }
            else if (chosen != null) { victim.fadeSamples = Math.max(1, sampleRate / 100); }
            else { stats.impactVoiceOverflows++; return; }
            stats.impactVoiceSteals++;
        }
        if (chosen == null) { stats.impactVoiceOverflows++; return; }
        Voice v = chosen;
        v.rail.reset(); v.wheel.reset(); v.structuralLow.resetState(); v.structuralMid.resetState();
        v.textureEnvelope = 1; v.active = true; v.age = 0; v.fadeSamples = 0;
        v.attackSamples = late ? Math.max(1, sampleRate / 200) : 0;
        v.carriageIndex = e.carriageIndex; v.bogieId = e.bogieId;
        v.railX = v.wheelX = e.x; v.railY = v.wheelY = e.y; v.railZ = v.wheelZ = e.z;
        v.vx = e.vx; v.vy = e.vy; v.vz = e.vz;
        v.strength = strength;
        if (snap.listener.type == ListenerType.EXTERIOR) {
            double dx = e.x - snap.listener.x, dy = e.y - snap.listener.y, dz = e.z - snap.listener.z;
            double distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
            v.delay = (int) Math.min(sampleRate * 2L, Math.round(distance / soundSpeed * sampleRate));
        } else v.delay = 0;
        spatialize(v, snap, true);
        stats.impactEventsRendered++;
    }

    private void spatialize(Voice v, AudioSnapshot snap, boolean initial) {
        if (!initial && v.bogieId != 0) {
            for (int i = 0; i < snap.bogieCount; i++) {
                BogieRuntimeState b = snap.bogies[i];
                if (b.active && b.stableId == v.bogieId) { v.wheelX = b.x; v.wheelY = b.y; v.wheelZ = b.z; break; }
            }
        }
        float railPan = pan(v.railX, v.railZ, snap), wheelPan = pan(v.wheelX, v.wheelZ, snap);
        float railGain = attenuation(v.railX, v.railY, v.railZ, snap);
        float wheelGain = attenuation(v.wheelX, v.wheelY, v.wheelZ, snap);
        if (snap.listener.type != ListenerType.EXTERIOR) { railGain *= .35f; wheelGain *= .7f; }
        v.railL = railGain * (1 - railPan) * .5f; v.railR = railGain * (1 + railPan) * .5f;
        v.wheelL = wheelGain * (1 - wheelPan) * .5f; v.wheelR = wheelGain * (1 + wheelPan) * .5f;
    }
    private static float pan(double x, double z, AudioSnapshot s) {
        double dx = x - s.listener.x, dz = z - s.listener.z;
        double d = Math.sqrt(dx * dx + dz * dz);
        if (d < 1.0e-4) return 0;
        return (float) Math.max(-1, Math.min(1, (dx * -s.listener.forwardZ + dz * s.listener.forwardX) / d));
    }
    private static float attenuation(double x, double y, double z, AudioSnapshot s) {
        double dx = x - s.listener.x, dy = y - s.listener.y, dz = z - s.listener.z;
        double distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
        return (float) (1.0 / Math.sqrt(1.0 + distance * distance / 100.0));
    }

    /** Processes queued contacts at sample offsets and advances even when the bus is muted. */
    public void render(AcousticEventQueue queue, AudioSnapshot snap, VehicleAcousticGraph.TopologySnapshot topo,
                       float busGain, float masterGain, float[] outL, float[] outR, float[] peaks,
                       int bus, int frames, RenderStats stats) {
        render(queue, snap, topo, busGain, masterGain, outL, outR, peaks, bus, frames, stats, null);
    }
    public void render(AcousticEventQueue queue, AudioSnapshot snap, VehicleAcousticGraph.TopologySnapshot topo,
                       float busGain, float masterGain, float[] outL, float[] outR, float[] peaks,
                       int bus, int frames, RenderStats stats, VehiclePreset preset) {
        if (epoch != snap.sessionEpoch) epochChanged(snap);
        if (topology != snap.topologyVersion) {
            topology = snap.topologyVersion;
            fadeOldVoices();
        }
        if (!clockReady && snap.timestampNanos != 0) {
            appliedDelayNanos = requestedDelayNanos;
            simulationNanos = (double) snap.timestampNanos - appliedDelayNanos;
            clockReady = true;
        }
        long delay = requestedDelayNanos;
        if (clockReady && delay != appliedDelayNanos) {
            simulationNanos += (double) appliedDelayNanos - delay;
            appliedDelayNanos = delay;
        }
        // A stopped/reloaded output may resume long after the latest rendered block.
        // Re-anchor only on a new snapshot and a large discontinuity; ordinary tick jitter never snaps the clock.
        if (clockReady && !snap.simulationPaused && snap.timestampNanos != 0
                && snap.timestampNanos != lastClockSnapshotNanos) {
            double desired = (double) snap.timestampNanos - appliedDelayNanos;
            if (Math.abs(simulationNanos - desired) > 500_000_000.0) {
                simulationNanos = desired;
                fadeOldVoices();
            }
            lastClockSnapshotNanos = snap.timestampNanos;
        }
        double nanosPerSample = 1_000_000_000.0 / sampleRate;
        boolean anyVoice = false;
        for (Voice v : voices) if (v.active) { anyVoice = true; break; }
        if (!anyVoice && queue.peek() == null) {
            if (!snap.simulationPaused && clockReady) simulationNanos += frames * nanosPerSample;
            stats.activeImpactVoices = 0; stats.impactQueueHighWater = queue.highWaterMark();
            return;
        }
        if (snap.listener.type != ListenerType.EXTERIOR)
            resolver.resolve(topo, snap, snap.listener.carriageIndex, 1, 38);
        for (Voice v : voices) if (v.active) spatialize(v, snap, false);
        float peak = peaks[bus];
        int active = 0;
        for (int i = 0; i < frames; i++) {
            if (!snap.simulationPaused && clockReady) {
                double now = simulationNanos + i * nanosPerSample;
                for (int limit = 0; limit < queue.capacity(); limit++) {
                    WheelRailImpactEvent e = queue.peek();
                    if (e == null || e.sessionEpoch > epoch) break;
                    if (e.sessionEpoch < epoch) { queue.remove(); continue; }
                    if (e.timestampNanos > now + nanosPerSample * .5) break;
                    if (now - e.timestampNanos > MAX_LATE_NANOS || e.topologyRevision != snap.topologyVersion) {
                        stats.impactEventsLate++; queue.remove(); continue;
                    }
                    if (seen(e.eventId)) stats.impactEventsDuplicate++;
                    else startVoice(e, snap, stats, now - e.timestampNanos > nanosPerSample * 1.5, preset);
                    queue.remove();
                }
            }
            float left = 0, right = 0;
            for (Voice v : voices) {
                if (!v.active) continue;
                if (v.delay > 0) { v.delay--; continue; }
                float excite = v.age == 0 ? v.strength : 0;
                float rail = v.rail.process(excite), wheel = v.wheel.process(excite);
                int pulseSamples = Math.max(1, sampleRate / 500); // 2 ms contact detail
                float contact = 0, structural = 0;
                if (v.age < sampleRate / 8) {
                    float noise = v.noise.nextWhite();
                    float low = v.structuralLow.processSample(noise);
                    float mid = v.structuralMid.processSample(noise);
                    float attack = Math.min(1, (v.age + 1) / (sampleRate * .0005f));
                    structural = (low * 4.2f + mid * .26f) * v.textureEnvelope * attack * v.strength;
                    v.textureEnvelope *= v.textureDecay;
                    if (v.age < pulseSamples)
                        contact = noise * (1.0f - v.age / (float) pulseSamples) * v.strength * .018f;
                }
                float fade = v.attackSamples > 0 && v.age < v.attackSamples
                        ? v.age / (float) v.attackSamples : 1;
                if (v.fadeSamples > 0) { fade *= v.fadeSamples / (float) Math.max(1, sampleRate / 100); v.fadeSamples--; if (v.fadeSamples == 0) { v.clear(); continue; } }
                boolean audible = true;
                if (snap.listener.type != ListenerType.EXTERIOR && v.carriageIndex >= 0) {
                    audible = false;
                    for (int c = 0; c < resolver.resolvedCount; c++)
                        if (resolver.resolvedCarriageIndices[c] == v.carriageIndex) { audible = true; break; }
                }
                int fadeStart = sampleRate * 19 / 100;
                int fadeEnd = sampleRate / 5;
                if (v.age > fadeStart) fade *= Math.max(0, (fadeEnd - v.age) / (float) Math.max(1, fadeEnd - fadeStart));
                if (audible) {
                    left += ((rail + contact) * v.railL + (wheel + structural) * v.wheelL) * fade;
                    right += ((rail + contact) * v.railR + (wheel + structural) * v.wheelR) * fade;
                }
                v.age++;
                if (v.age >= sampleRate / 5) v.clear();
            }
            left *= busGain * masterGain; right *= busGain * masterGain;
            outL[i] += left; outR[i] += right;
            peak = Math.max(peak, Math.max(Math.abs(left), Math.abs(right)));
        }
        if (!snap.simulationPaused && clockReady) simulationNanos += frames * nanosPerSample;
        for (Voice v : voices) if (v.active) { active++; v.wheelX += v.vx * frames / sampleRate; v.wheelY += v.vy * frames / sampleRate; v.wheelZ += v.vz * frames / sampleRate; }
        stats.activeImpactVoices = active; stats.impactQueueHighWater = queue.highWaterMark(); peaks[bus] = peak;
    }
}
