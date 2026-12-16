package willow.train.prismriver.bench;

import willow.train.prismriver.api.*;
import willow.train.prismriver.dsp.FftAnalyzer;
import willow.train.prismriver.dsp.ModalResonatorBank;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.*;
import willow.train.prismriver.profile.*;
import willow.train.prismriver.runtime.PrismriverEngine;
import willow.train.prismriver.runtime.RenderStats;
import willow.train.prismriver.runtime.WavExporter;
import willow.train.prismriver.source.WheelRailImpactSource;
import willow.train.prismriver.source.WheelRailSource;
import willow.train.prismriver.source.BrakeSquealSource;
import willow.train.prismriver.source.BrakeActuatorSource;

import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;

/** Focused checks; every measurement isolates the new source rather than the full train mix. */
public final class AcousticVerificationSuite {
    private static int checks;
    private static void check(boolean value, String description) {
        if (!value) throw new AssertionError(description);
        checks++; System.out.println("[PASS] " + description);
    }
    private static VehicleAcousticGraph graph() {
        VehicleAcousticGraph g = new VehicleAcousticGraph();
        g.addCarriage("car_0", "crh380al_coach_body", 25, false);
        g.addBogie("trailer_0", 0, 0, "crh380al_trailer_bogie", null, false);
        return g;
    }
    private static AudioSnapshot snapshot(VehicleAcousticGraph g, int sr) {
        AudioSnapshot s = new AudioSnapshot(2, 4);
        s.valid = true; s.carriageCount = 1; s.bogieCount = 1; s.sessionEpoch = 1;
        s.topologyVersion = g.getVersion(); s.timestampNanos = 1_000_000_000L;
        s.carriages[0].carriageId = "car_0"; s.listener.carriageIndex = 0;
        s.listener.type = ListenerType.PASSENGER_CABIN;
        return s;
    }
    private static WheelRailImpactEvent impact(long id, long timestamp, long topology, float speed) {
        WheelRailImpactEvent e = new WheelRailImpactEvent();
        e.sessionEpoch = 1; e.eventId = id; e.timestampNanos = timestamp; e.topologyRevision = topology;
        e.carriageIndex = 0; e.speedMps = speed; e.severity = 1; e.type = TrackImpactType.JOINT;
        return e;
    }
    private static void queueTests() {
        AcousticEventQueue q = new AcousticEventQueue(2);
        WheelRailImpactEvent e = impact(11, 100, 1, 20);
        check(q.offer(e), "queue accepts event"); e.eventId = 12; e.timestampNanos = 101;
        check(q.offer(e), "queue copies reused producer object");
        e.eventId = 13; e.timestampNanos = 102;
        check(!q.offer(e) && q.droppedCount() == 1 && q.highWaterMark() == 2, "full queue rejects and counts without overwriting");
        check(q.peek().eventId == 11, "queue preserves first event"); q.remove();
        e.timestampNanos = 100;
        check(!q.offer(e) && q.outOfOrderCount() == 1, "queue rejects out-of-order timestamps");
        check(q.peek().eventId == 12, "second queue event remains intact"); q.remove();
    }
    private static void crossingTests() {
        TrackCrossingCollector collector = new TrackCrossingCollector(12);
        TrackCrossingCollector.AxleSweep sweep = new TrackCrossingCollector.AxleSweep();
        sweep.template.bogieId = 77; sweep.template.axleIndex = 0; sweep.template.speedMps = -10;
        sweep.s0 = sweep.x0 = 10; sweep.s1 = sweep.x1 = -10; sweep.time0Nanos = 1000; sweep.time1Nanos = 3000;
        double[] positions = {-5, 5, 0}; long[] ids = {3, 1, 2};
        collector.begin(1, 9, 1); collector.addFeatures(sweep, positions, ids, 3); collector.addFeatures(sweep, positions, ids, 3);
        AcousticEventQueue q = new AcousticEventQueue(12); collector.drainTo(q);
        check(q.size() == 3 && q.peek().trackFeatureId == 1 && q.peek().timestampNanos == 1500,
                "reverse sweep sorts crossings and deduplicates a shared bogie");
        q.remove(); check(q.peek().trackFeatureId == 2 && q.peek().timestampNanos == 2000, "reverse sweep middle crossing has interpolated time");
        q.remove(); check(q.peek().trackFeatureId == 3 && q.peek().timestampNanos == 2500, "reverse sweep final crossing has interpolated time");
        collector.begin(1, 9, 10); sweep.relocated = true; collector.addFeatures(sweep, positions, ids, 3);
        check(collector.size() == 0, "teleport sweep does not emit a line of false crossings");
        sweep.relocated = false; collector.begin(1, 9, 20);
        for (int axle = 0; axle < 3; axle++) { sweep.template.axleIndex = axle; collector.addFeatures(sweep, positions, ids, 1); }
        check(collector.size() == 3, "three distinct axles crossing the same feature remain distinct");
        collector.begin(1, 9, 30); sweep.template.axleIndex = 0;
        collector.addWheelFlat(sweep, .2, 4 * Math.PI + .2);
        check(collector.size() == 2, "wheel flat follows two real wheel revolutions");
        collector.begin(1, 9, 40); collector.addWheelFlat(sweep, 1, 1);
        check(collector.size() == 0, "stationary wheel angle cannot generate flat impacts");
        WheelRailAcousticProfile profile = new WheelRailAcousticProfile("legacy");
        WheelRailSource one = new WheelRailSource(4), two = new WheelRailSource(4);
        float[] a = new float[8192], b = new float[8192];
        profile.railJointStrength = 0; one.renderBlock(profile, 80, a, a.length, 48000);
        profile.railJointStrength = 1; two.renderBlock(profile, 80, b, b.length, 48000);
        check(Arrays.equals(a, b), "legacy periodic joint parameters cannot create fictitious rolling impacts");
    }
    private static void pausedAndEpochTests() {
        VehicleAcousticGraph g = graph(); AudioSnapshot s = snapshot(g, 48000);
        AcousticEventQueue q = new AcousticEventQueue(8);
        q.offer(impact(1, s.timestampNanos + 10_000_000L, g.getVersion(), 20));
        WheelRailImpactSource source = new WheelRailImpactSource(48000, 343, 8, 2, 3);
        float[] l = new float[256], r = new float[256], peaks = new float[SourceBus.COUNT]; RenderStats stats = new RenderStats();
        s.simulationPaused = true;
        for (int i = 0; i < 20; i++) source.render(q, s, g.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, stats);
        check(stats.impactEventsRendered == 0 && q.size() == 1, "pause freezes simulation event clock");
        s.simulationPaused = false;
        source.render(q, s, g.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, stats);
        source.render(q, s, g.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, stats);
        check(stats.impactEventsRendered == 1 && q.size() == 0, "resume fires pending event once at simulation time");
        g = graph(); s = snapshot(g, 48000); s.listener.type = ListenerType.EXTERIOR;
        q = new AcousticEventQueue(8); WheelRailImpactEvent far = impact(1, s.timestampNanos, g.getVersion(), 20); far.x = 100; q.offer(far);
        source = new WheelRailImpactSource(48000, 343, 8, 2, 3); stats = new RenderStats();
        Arrays.fill(l, 0); Arrays.fill(r, 0);
        source.render(q, s, g.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, stats);
        s.sessionEpoch = 2; s.timestampNanos += 1_000_000_000L;
        double energy = 0;
        for (int j = 0; j < 100; j++) {
            Arrays.fill(l, 0); Arrays.fill(r, 0);
            source.render(q, s, g.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, stats);
            for (float value : l) energy += value * value;
        }
        check(energy == 0, "epoch reset discards old propagation-delayed impacts");
    }
    private static void bufferedHighSpeedTests() {
        VehicleAcousticGraph graph = graph(); AudioSnapshot snap = snapshot(graph, 48000);
        float[] l = new float[256], r = new float[256], peaks = new float[SourceBus.COUNT];
        AcousticEventQueue[] queues = {new AcousticEventQueue(8), new AcousticEventQueue(8)};
        WheelRailImpactSource[] sources = {new WheelRailImpactSource(48000, 343, 8, 2, 1), new WheelRailImpactSource(48000, 343, 8, 2, 1)};
        RenderStats[] stats = {new RenderStats(), new RenderStats()};
        sources[1].setEventSchedulingDelayNanos(100_000_000L);
        for (int i = 0; i < 12; i++) for (int j = 0; j < 2; j++)
            sources[j].render(queues[j], snap, graph.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, stats[j]);
        for (AcousticEventQueue q : queues) q.offer(impact(1, snap.timestampNanos, graph.getVersion(), 350 / 3.6f));
        for (int i = 0; i < 12; i++) for (int j = 0; j < 2; j++)
            sources[j].render(queues[j], snap, graph.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, stats[j]);
        check(stats[0].impactEventsLate == 1 && stats[0].impactEventsRendered == 0,
                "reproduced: 64 ms output prebuffer without scheduling delay loses an event");
        check(stats[1].impactEventsRendered == 1 && stats[1].impactEventsLate == 0,
                "output-aware scheduling preserves the high-speed buffered event");
        snap.timestampNanos += 3_000_000_000L;
        queues[1].offer(impact(2, snap.timestampNanos, graph.getVersion(), 97));
        for (int i = 0; i < 30; i++) sources[1].render(queues[1], snap, graph.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, stats[1]);
        check(stats[1].impactEventsRendered == 2, "output restart reanchors an old clock to a new snapshot");

        VehicleAcousticGraph g = new VehicleAcousticGraph();
        for (int c = 0; c < 4; c++) { g.addCarriage("c" + c, "crh380al_coach_body", 25, false); if (c > 0) g.coupleCarriages(c-1,c); }
        AudioSnapshot local = new AudioSnapshot(4, 1); local.valid = true; local.carriageCount = 4; local.bogieCount = 0;
        local.timestampNanos = 1_000_000_000L; local.sessionEpoch = 1; local.topologyVersion = g.getVersion();
        local.listener.type = ListenerType.PASSENGER_CABIN; local.listener.carriageIndex = 0;
        AcousticEventQueue q = new AcousticEventQueue(32);
        for (int i = 0; i < 16; i++) { WheelRailImpactEvent e = impact(i+1, local.timestampNanos, g.getVersion(), 97); e.carriageIndex = 3; q.offer(e); }
        WheelRailImpactEvent near = impact(17, local.timestampNanos, g.getVersion(), 97); q.offer(near);
        RenderStats st = new RenderStats(); WheelRailImpactSource src = new WheelRailImpactSource(48000, 343, 4, 4, 1);
        src.render(q, local, g.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, st);
        check(st.impactEventsCulled == 16 && st.impactEventsRendered == 1 && st.impactVoiceOverflows == 0,
                "distant-car impacts cannot exhaust the local passenger's voice pool");

        AudioSnapshot exterior = snapshot(graph, 48000); exterior.listener.type = ListenerType.EXTERIOR;
        q = new AcousticEventQueue(8); WheelRailImpactEvent far = impact(1, exterior.timestampNanos, graph.getVersion(), 97); far.x = 80;
        q.offer(far); near = impact(2, exterior.timestampNanos + 1_000_000, graph.getVersion(), 97); q.offer(near);
        st = new RenderStats(); src = new WheelRailImpactSource(48000, 343, 1, 2, 1);
        src.render(q, exterior, graph.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, st);
        check(st.impactEventsRendered == 2 && st.impactVoiceSteals == 1,
                "near impact replaces a quiet distant voice when the pool is full");
    }
    private static double impactToRollingRatio(float speed) throws Exception {
        VehiclePreset p = ProfileLoader.loadBuiltin("crh380al_6041l"); VehicleAcousticGraph g = graph();
        PrismriverEngine a = engine(p, g), b = engine(p, g);
        a.setBusSolo(SourceBus.BRAKE, false); b.setBusSolo(SourceBus.BRAKE, false);
        a.setBusSolo(SourceBus.WHEEL_RAIL, true); b.setBusSolo(SourceBus.WHEEL_RAIL, true);
        publish(a, g, speed, false, false, false, -1); publish(b, g, speed, false, false, false, -1);
        WheelRailImpactEvent ev = impact(1, 1_100_000_000L, g.getVersion(), speed); a.offerWheelRailImpact(ev);
        float[] with = new float[512], without = new float[512]; double signal = 0, background = 0;
        for (int block = 0; block < 38; block++) {
            a.renderBlock(with, 256); b.renderBlock(without, 256);
            for (int i = 0; i < 256; i++) {
                int frame = block * 256 + i;
                if (frame >= 4800 && frame < 8640) {
                    double d = with[i*2] - without[i*2]; signal += d*d; background += without[i*2] * without[i*2];
                }
            }
        }
        return Math.sqrt(signal / Math.max(1.0e-20, background));
    }
    private static void highSpeedAudibility() throws Exception {
        double slow = impactToRollingRatio(80 / 3.6f), fast = impactToRollingRatio(350 / 3.6f);
        System.out.printf("  Impact / rolling RMS (80 ms): 80km/h=%.3f, 350km/h=%.3f%n", slow, fast);
        check(slow > .1 && fast > .1, "impacts remain measurable over isolated rolling sound at 80 and 350 km/h");
    }
    // Compare band powers at fixed load. Use equal-length windows after attack
    // and repeat the same surfaces at each speed to average over contact patches.
    private static void discSpectrum(int rate) {
        BrakeAcousticProfile p = new BrakeAcousticProfile("disc");
        p.type = BrakeAcousticProfile.Type.DISC;
        BrakeSquealSource source = new BrakeSquealSource(rate, 123);
        FftAnalyzer fft = new FftAnalyzer(4096);
        float[] samples = new float[fft.size()], db = new float[fft.bins()];
        // Resonance transitions follow pad speed. The final fade follows tread speed.
        float ratio = p.wheelRadiusM / p.discRadiusM;
        float[] wheelSpeeds = {3.2f * ratio, 2.45f * ratio, 1.85f * ratio,
                2f / 3.6f, 1f / 3.6f, .5f / 3.6f, .25f / 3.6f};
        double[] lower = new double[wheelSpeeds.length], upper = new double[wheelSpeeds.length];
        double[] line = new double[wheelSpeeds.length];
        double ringBand = 0, centre = 0, flanks = 0, rub = 0;
        for (int seed : new int[]{123, 456, 789, 1001}) {
            for (int j = 0; j < wheelSpeeds.length; j++) {
                source.reset(seed);
                float wheelSpeed = wheelSpeeds[j];
                for (int i = 0; i < rate / 2; i++) source.process(p, .4f, wheelSpeed);
                for (int block = 0; block < 8; block++) {
                    for (int i = 0; i < samples.length; i++) samples[i] = source.process(p, .4f, wheelSpeed);
                    fft.computeMagnitudeDb(samples, db);
                    for (int k = 0; k < db.length; k++) {
                        float hz = k * (float) rate / fft.size();
                        if (hz < 2800 || hz >= 6000) continue;
                        double power = Math.pow(10, db[k] / 10);
                        if (hz >= 4000 && hz < 5000) lower[j] += power;
                        if (hz >= 5000) upper[j] += power;
                        if (j != 1 && j != 2) continue;
                        if (hz < 3400) rub += power;
                        if (j == 2 && hz >= 3350 && hz < 3890) ringBand += power;
                        if (Math.abs(hz - 3760) < 80) line[j] += power;
                        // Compare equal-width bands in the two active speed ranges.
                        if (hz >= 4950 && hz < 5150) centre += power;
                        if ((hz >= 4500 && hz < 4700) || (hz >= 5400 && hz < 5600)) flanks += power;
                    }
                }
            }
        }
        double high = lower[1] + lower[2] + upper[1] + upper[2];
        System.out.printf("  Disc at %d Hz, 5 kHz relative to flanks %.1f dB, rub relative to 4-6 kHz %.1f dB%n",
                rate, 10 * Math.log10(2 * centre / flanks), 10 * Math.log10(rub / high));
        check(2 * centre > .32 * flanks && 2 * centre < 2 * flanks,
                "Overlapping modes avoid a persistent notch or spike near 5 kHz at " + rate);
        check(rub > .005 * high && rub < .1 * high, "Secondary rubbing band at 2.8-3.4 kHz at " + rate);
        check(line[2] > 3 * line[1], "The 3.76 kHz line builds late at " + rate);
        check(line[2] > .6 * ringBand && ringBand > .001 * upper[2],
                "Distinct metallic line around 3.76 kHz under the rough squeal at " + rate);
        check(lower[1] > 4 * lower[0] && lower[1] > 1.5 * upper[1],
                "Disc squeal emerges in the 4-5 kHz band at " + rate);
        check(upper[2] > 1.5 * lower[2], "Slower sliding favours 5-6 kHz at " + rate);
        System.out.printf("  Disc 5-6 kHz relative to 2 km/h at 1, 0.5 and 0.25 km/h: %.1f, %.1f, %.1f dB%n",
                10 * Math.log10(upper[4] / upper[3]), 10 * Math.log10(upper[5] / upper[3]),
                10 * Math.log10(upper[6] / upper[3]));
        check(upper[3] > .5 * upper[2] && upper[4] > .5 * upper[3] && upper[4] > .5 * upper[2],
                "Disc squeal holds through 2 and 1 km/h at " + rate);
        check(upper[5] > .08 * upper[4] && upper[5] < .5 * upper[4] && upper[6] < .25 * upper[5],
                "Disc squeal fades progressively below 1 km/h at " + rate);
        double tail = 0;
        for (int i = 0; i < 2 * rate; i++) {
            float v = source.process(p, .4f, 0);
            if (i >= rate * 1.5) tail += v * v;
        }
        check(!source.active() && tail < 1e-10, "No sustained squeal at standstill at " + rate);
    }

    private static void squealDeterminism() {
        BrakeAcousticProfile p = new BrakeAcousticProfile("test"); p.type = BrakeAcousticProfile.Type.DISC; p.squealRatePerSecond = 8;
        BrakeSquealSource a = new BrakeSquealSource(48000, 123), b = new BrakeSquealSource(48000, 123);
        float[] reference = new float[48000], grouped = new float[48000];
        for (int i = 0; i < reference.length; i++) reference[i] = a.process(p, .8f, 2);
        for (int base = 0; base < grouped.length; base += 127)
            for (int j = base; j < Math.min(grouped.length, base + 127); j++) grouped[j] = b.process(p, .8f, 2);
        check(Arrays.equals(reference, grouped), "seeded squeal and hazard timing are independent of block partition");
        double loaded = 0;
        for (float sample : reference) loaded += sample * sample;
        check(loaded > 1e-6, "low-speed disc contact excites structural bands");
        // At a given wheel speed, changing the effective disc radius changes
        // pad speed. No station timer, no drive or electrical excitation.
        double[] power = new double[3];
        for (int j = 0; j < power.length; j++) {
            a.reset(123);
            p.discRadiusM = j == 0 ? .25f : .36f;
            float v = j == 2 ? 8 * .25f / .36f : 8;
            for (int i = 0; i < 48000; i++) {
                double sample = a.process(p, .8f, v);
                power[j] += sample * sample;
            }
        }
        check(power[0] > 1e-6 && power[1] == 0 && power[2] > 1e-6,
                "Disc vibration follows sliding at the pad, not a fixed vehicle speed cutoff");
        p.discRadiusM = .25f;
        for (float speed : new float[]{0, 2, 25}) {
            a.reset(123);
            double energy = 0;
            for (int i = 0; i < 48000; i++) {
                float sample = a.process(p, speed == 2 ? 0 : .8f, speed);
                energy += sample * sample;
            }
            check(energy == 0, "disc ring requires sliding, load and low speed (control speed " + speed + ")");
        }
    }
    private static void modalTest(int sr) {
        ModalResonatorBank b = new ModalResonatorBank(1); b.addMode(sr, 1000, .05f, 1);
        double early = 0, late = 0;
        for (int i = 0; i < sr / 5; i++) {
            float y = b.process(i == 0 ? 1 : 0);
            checkFinite(y);
            if (i >= sr / 100 && i < sr / 50) early += y * y;
            if (i >= 11 * sr / 100 && i < 12 * sr / 100) late += y * y;
        }
        double ratio = Math.sqrt(late / early);
        check(ratio > .11 && ratio < .16, "modal 1 kHz amplitude decay follows tau=50 ms at " + sr + " Hz (ratio=" + ratio + ")");
        boolean rejected = false;
        try { new ModalResonatorBank(1).addMode(sr, sr, .1f, 1); } catch (IllegalArgumentException expected) { rejected = true; }
        check(rejected, "Nyquist protection rejects invalid modes");
    }
    private static void checkFinite(float value) { if (!Float.isFinite(value)) throw new AssertionError("nonfinite PCM"); }
    private static int firstImpactSample(int sr, int block, double seconds) {
        VehicleAcousticGraph g = graph(); AudioSnapshot snap = snapshot(g, sr);
        AcousticEventQueue q = new AcousticEventQueue(16);
        q.offer(impact(1, snap.timestampNanos + Math.round(seconds * 1_000_000_000.0), g.getVersion(), 20));
        WheelRailImpactSource source = new WheelRailImpactSource(sr, 343, 16, 2, 9);
        RenderStats stats = new RenderStats(); float[] l = new float[block], r = new float[block], peaks = new float[SourceBus.COUNT];
        int frames = (int) Math.ceil(seconds * sr) + block * 2;
        for (int offset = 0; offset < frames; offset += block) {
            Arrays.fill(l, 0); Arrays.fill(r, 0);
            source.render(q, snap, g.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), block, stats);
            for (int i = 0; i < block; i++) if (Math.abs(l[i]) > 1.0e-12 || Math.abs(r[i]) > 1.0e-12) return offset + i;
        }
        return -1;
    }
    private static void timingTests() {
        for (int sr : new int[]{44100, 48000}) {
            for (double kmh : new double[]{5, 80, 350, 486.1}) {
                double seconds = 2.5 / (kmh / 3.6);
                int expected = (int) Math.round(seconds * sr);
                int got = firstImpactSample(sr, sr == 48000 ? 256 : 127, seconds);
                check(Math.abs(got - expected) <= 1, String.format("wheelset crossing %.1f km/h at %d Hz: sample %d expected %d", kmh, sr, got, expected));
            }
        }
        VehicleAcousticGraph g = graph(); AudioSnapshot snap = snapshot(g, 48000);
        AcousticEventQueue q = new AcousticEventQueue(8);
        q.offer(impact(1, snap.timestampNanos + 500_000, g.getVersion(), 20));
        q.offer(impact(2, snap.timestampNanos + 600_000, g.getVersion(), 20));
        q.offer(impact(2, snap.timestampNanos + 700_000, g.getVersion(), 20));
        RenderStats stats = new RenderStats(); float[] l = new float[256], r = new float[256];
        WheelRailImpactSource src = new WheelRailImpactSource(48000, 343, 16, 2, 9);
        src.render(q, snap, g.getSnapshot(), 1, 1, l, r, new float[SourceBus.COUNT], SourceBus.WHEEL_RAIL.ordinal(), 256, stats);
        check(stats.impactEventsRendered == 2 && stats.impactEventsDuplicate == 1 && q.size() == 0, "same-block events remain distinct; duplicate eventId suppressed");
        check(l[0] == 0 && l[23] == 0 && l[24] != 0, "impact begins at its sample offset, not the block boundary");
    }
    private static PrismriverEngine engine(VehiclePreset preset, VehicleAcousticGraph g) {
        preset.tuning.reverbEnabled = false; preset.tuning.userEqEnabled = false;
        PrismriverEngine e = new PrismriverEngine(new AudioConfig(48000, 256, 2, 343, 240, 2, 4, 1, 38), preset, g, 73);
        e.setOutputMode(OutputMode.RAW); e.setBusSolo(SourceBus.BRAKE, true); return e;
    }
    private static void publish(PrismriverEngine e, VehicleAcousticGraph g, float speed, boolean friction,
                                boolean wheelSpeedKnown, boolean wsp, float exhaust) {
        AudioSnapshot s = e.beginSnapshotWrite(); s.carriageCount = 1; s.bogieCount = 1;
        s.timestampNanos = 1_000_000_000L; s.topologyVersion = g.getVersion(); s.sessionEpoch = 1;
        s.trainSpeedMps = speed; s.listener.type = ListenerType.PASSENGER_CABIN;
        s.listener.carriageIndex = 0; s.listener.carriageId = "car_0";
        CarriageRuntimeState c = s.carriages[0]; c.carriageId = "car_0"; c.carriageIndex = 0; c.x = c.y = c.z = 0;
        if (exhaust >= 0) {
            c.brakeActuator.valid = true; c.brakeActuator.validMask = BrakeActuatorRuntimeState.EXHAUST_FLOW;
            c.brakeActuator.brakeProfileId = "estimated_disc_brake"; c.brakeActuator.exhaustFlowNormalized = exhaust;
        }
        BogieRuntimeState b = s.bogies[0]; b.stableId = 777; b.bogieIndex = 0; b.carriageIndex = 0;
        b.active = true; b.powered = false; b.bogieProfileId = "crh380al_trailer_bogie"; b.x = b.y = b.z = 0;
        b.motor.tractionMode = TractionMode.REGEN_BRAKING;
        if (friction) {
            b.brake.valid = true; b.brake.validMask = BrakeRuntimeState.FORCE;
            b.brake.frictionBrakeForceN = 50000; b.brake.wheelSlideProtectionActive = wsp;
            if (wheelSpeedKnown) { b.brake.validMask |= BrakeRuntimeState.WHEEL_ANGULAR_SPEED; b.brake.wheelAngularSpeedRadS = speed / .43f; }
            else b.brake.validMask |= BrakeRuntimeState.ASSUME_PURE_ROLLING;
        }
        e.commitSnapshotWrite();
    }
    private static double renderRms(PrismriverEngine e, int blocks) {
        float[] pcm = new float[512]; double sum = 0;
        for (int b = 0; b < blocks; b++) { e.renderBlock(pcm, 256); for (float x : pcm) { checkFinite(x); sum += x*x; } }
        return Math.sqrt(sum / (blocks * pcm.length));
    }
    private static void stationOwnership(VehiclePreset p) {
        float[] left = new float[256], right = new float[256], peaks = new float[SourceBus.COUNT];
        float[] still = new float[256], far = new float[256];
        var stopped = new willow.train.prismriver.source.AmbientSource(42L);
        var moving = new willow.train.prismriver.source.AmbientSource(42L);
        for (int i = 0; i < 160; i++) {
            stopped.renderStereoAdd(p.ambient, EnvironmentType.STATION_PLATFORM, ListenerType.EXTERIOR,
                    3, 0, 200, 1, still, far, peaks, 0, 256, 48000);
            moving.renderStereoAdd(p.ambient, EnvironmentType.STATION_PLATFORM, ListenerType.EXTERIOR,
                    3, 90, 5, 1, left, right, peaks, 0, 256, 48000);
        }
        check(peaks[0] > 0 && Arrays.equals(still, left) && Arrays.equals(far, right),
                "Station ambient alone is independent of train speed and distance");

        // Only bogie 13 has friction force. Sound must arrive after 34.3 / 343 seconds.
        var router = new willow.train.prismriver.source.BrakeSourceRouter(48000, 8, 31L);
        var snap = new AudioSnapshot(8, 16);
        snap.listener.type = ListenerType.EXTERIOR;
        snap.listener.environmentType = EnvironmentType.STATION_PLATFORM;
        snap.carriageCount = 8;
        snap.bogieCount = 13;
        for (int b = 0; b < snap.bogieCount; b++) {
            var v = snap.bogies[b];
            v.bogieIndex = b;
            v.carriageIndex = b / 2;
            v.active = v.brake.valid = true;
            v.bogieProfileId = "crh380al_trailer_bogie";
            v.x = b == 12 ? 34.3f : b + 1;
            v.brake.validMask = BrakeRuntimeState.FORCE | BrakeRuntimeState.WHEEL_ANGULAR_SPEED;
            v.brake.wheelAngularSpeedRadS = 15;
            v.brake.frictionBrakeForceN = b == 12 ? 5000 : 0;
        }
        int first = -1;
        for (int block = 0; block < 25; block++) {
            Arrays.fill(left, 0);
            Arrays.fill(right, 0);
            router.render(p, snap, null, 1, left, right, peaks, SourceBus.BRAKE.ordinal(), 256);
            for (int i = 0; i < 256; i++)
                if (first < 0 && (Math.abs(left[i]) + Math.abs(right[i]) > 1e-9)) first = block * 256 + i;
        }
        check(first >= 4799 && first <= 4810, "Exterior bogie 13 audible at physical arrival time, first sample " + first);
        snap.sessionEpoch++;
        snap.carriageCount = snap.bogieCount = 0;
        Arrays.fill(left, 0);
        Arrays.fill(right, 0);
        router.render(p, snap, null, 1, left, right, peaks, SourceBus.BRAKE.ordinal(), 256);
        check(Arrays.equals(left, new float[256]) && Arrays.equals(right, new float[256]),
                "A new session clears queued exterior brake sound");
    }

    private static void movingBrakeTiming() {
        var path = new willow.train.prismriver.propagation.BrakePropagation(48000, 343, 240, 256);
        var listener = new ListenerContext();
        var ears = new willow.train.prismriver.dsp.EarPath(48000, 343);
        for (int sign : new int[]{-1, 1}) {
            path.reset();
            ears.reset();
            float[] l = new float[11000], r = new float[11000];
            // A pair of emissions 100 ms apart at 10% of sound speed.
            path.begin(34.3f, 0, 0, sign * 34.3f, 0, 0, listener, 0, 4800);
            path.add(ears, 1, 0, 1, 0);
            path.add(ears, 1, 0, 1, 4800);
            path.receive(l, r, l.length, 1);
            int expected = 9600 + sign * 480;
            check(l[4800] > .7f && l[expected] > .7f && !path.pending(),
                    "Brake arrival spacing follows motion, samples " + (expected - 4800));
        }
    }

    private static void brakeTests(VehiclePreset preset) {
        VehicleAcousticGraph g = graph(); PrismriverEngine e = engine(preset, g);
        publish(e, g, 20, false, false, false, -1);
        check(renderRms(e, 20) == 0, "pure electric braking without friction or valve input is silent on BRAKE bus");
        publish(e, g, 20, true, true, false, -1);
        check(renderRms(e, 50) > .0001, "unpowered trailer with actual force and wheel speed produces friction");
        publish(e, g, 0, true, true, false, -1);
        renderRms(e, 150);
        check(renderRms(e, 30) < .000001, "static held brake settles to silence");
        PrismriverEngine slide = engine(preset, g); publish(slide, g, 20, true, false, true, -1);
        check(renderRms(slide, 30) == 0, "WSP with unknown wheel speed never assumes pure rolling");
        PrismriverEngine valve = engine(preset, g); publish(valve, g, 0, false, false, false, 1);
        check(renderRms(valve, 40) > .0001, "stationary explicit exhaust flow produces pneumatic sound");
        publish(valve, g, 0, false, false, false, 0); renderRms(valve, 150);
        check(renderRms(valve, 30) < .000001, "zero valve flow settles to silence");
        PrismriverEngine invalid = engine(preset, g); publish(invalid, g, 20, false, false, false, -1);
        AudioSnapshot next = invalid.beginSnapshotWrite();
        check(!next.bogies[0].brake.valid && !next.carriages[0].brakeActuator.valid, "snapshot writer resets optional brake fields");
    }
    private static void pressureAndSpatialTests() {
        BrakeAcousticProfile p = new BrakeAcousticProfile("test"); p.actuator = BrakeAcousticProfile.Actuator.PNEUMATIC;
        BrakeActuatorRuntimeState state = new BrakeActuatorRuntimeState(); state.valid = true;
        state.validMask = BrakeActuatorRuntimeState.CYLINDER_PRESSURE; state.cylinderGaugePa = 100_000;
        BrakeActuatorSource valve = new BrakeActuatorSource(48000, 1);
        valve.prepare(state, p, 1_000_000_000L);
        double initial = 0; for (int i = 0; i < 256; i++) initial += Math.abs(valve.process());
        state.cylinderGaugePa = 200_000; valve.prepare(state, p, 1_050_000_000L);
        double changing = 0; for (int i = 0; i < 2400; i++) changing += Math.abs(valve.process());
        valve.prepare(state, p, 1_100_000_000L); for (int i = 0; i < 48000; i++) valve.process();
        double stable = 0; for (int i = 0; i < 256; i++) stable += Math.abs(valve.process());
        check(initial == 0 && changing > .01 && stable < .000001, "pressure proxy sounds on change, then becomes quiet at steady pressure");
        VehicleAcousticGraph g = graph(); AudioSnapshot snap = snapshot(g, 48000); snap.listener.type = ListenerType.EXTERIOR;
        AcousticEventQueue q = new AcousticEventQueue(8); WheelRailImpactEvent event = impact(1, snap.timestampNanos, g.getVersion(), 20);
        event.z = 5; q.offer(event); WheelRailImpactSource src = new WheelRailImpactSource(48000, 343, 8, 2, 5);
        float[] l = new float[256], r = new float[256], peaks = new float[SourceBus.COUNT]; RenderStats stats = new RenderStats();
        double left = 0, right = 0;
        for (int b = 0; b < 50; b++) { Arrays.fill(l,0); Arrays.fill(r,0);
            src.render(q, snap, g.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), 256, stats);
            for (int i = 0; i < 256; i++) { left += l[i]*l[i]; right += r[i]*r[i]; }
        }
        check(right > left * 4 && right > 0, "exterior localized impact is stronger in the source-side channel");
        TripleBufferSnapshotExchange exchange = new TripleBufferSnapshotExchange(1, 1);
        for (int i = 0; i < 9; i++) {
            AudioSnapshot write = exchange.beginWrite();
            if (write.bogies[0].brake.valid || write.carriages[0].brakeActuator.valid) throw new AssertionError("stale brake slot");
            write.bogies[0].brake.valid = true; write.carriages[0].brakeActuator.valid = true; exchange.commitWrite();
            exchange.acquireLatestRead();
        }
        check(true, "all reused triple-buffer slots clear prior brake states");
    }
    private static void roundTrip(VehiclePreset p) {
        p.trackAcoustics.put("test_track", new TrackAcousticProfile("test_track"));
        p.trackAcoustics.get("test_track").weldGain = .17f;
        p.wheelRailImpact = new WheelRailImpactProfile(); p.wheelRailImpact.masterGain = .43f;
        VehiclePreset next = ProfileLoader.fromJson(ProfileLoader.toJson(p));
        check(next.getTrackAcoustic("test_track") != null && Math.abs(next.getTrackAcoustic("test_track").weldGain - .17f) < .0001f
                && next.wheelRailImpact != null && Math.abs(next.wheelRailImpact.masterGain - .43f) < .0001f,
                "track and impact calibration survive JSON round-trip");
        BrakeAcousticProfile b = next.getBrake("estimated_disc_brake");
        check(b != null && b.type == BrakeAcousticProfile.Type.DISC && b.actuator == BrakeAcousticProfile.Actuator.PNEUMATIC
                        && "estimated_disc_brake".equals(next.getBogie("crh380al_trailer_bogie").brakeProfileRef)
                        && Math.abs(b.referencePowerW - 500000) < 1,
                "brake profile and trailer reference survive JSON round-trip");
        VehiclePreset legacy = ProfileLoader.fromJson("{\"id\":\"old\",\"bogies\":{\"b\":{}}}");
        check(legacy.brakes.isEmpty() && legacy.getBogie("b").brakeProfileRef == null, "legacy preset defaults to no new brake sound");
    }
    private static void allocation(VehiclePreset p) {
        java.lang.management.ThreadMXBean bean = ManagementFactory.getThreadMXBean();
        if (!(bean instanceof com.sun.management.ThreadMXBean a) || !a.isThreadAllocatedMemorySupported()) {
            System.out.println("[SKIP] JVM allocation counter unavailable"); return;
        }
        a.setThreadAllocatedMemoryEnabled(true); VehicleAcousticGraph g = graph(); PrismriverEngine e = engine(p, g);
        publish(e, g, 12, true, true, false, .3f); float[] pcm = new float[512];
        for (int i = 0; i < 500; i++) e.renderBlock(pcm, 256);
        long id = Thread.currentThread().getId(); long before = a.getThreadAllocatedBytes(id);
        for (int i = 0; i < 200; i++) e.renderBlock(pcm, 256);
        long bytes = a.getThreadAllocatedBytes(id) - before;
        check(bytes == 0, "active friction and valve audio render allocates 0 bytes (" + bytes + " B / 200 blocks)");
    }
    private static void exportSamples(VehiclePreset p) throws Exception {
        Path dir = Path.of("build", "acoustic-samples"); Files.createDirectories(dir);
        VehicleAcousticGraph g = graph(); AudioSnapshot snap = snapshot(g, 48000);
        AcousticEventQueue q = new AcousticEventQueue(8);
        q.offer(impact(1, snap.timestampNanos, g.getVersion(), 20));
        q.offer(impact(2, snap.timestampNanos + 125_000_000L, g.getVersion(), 20));
        WheelRailImpactSource src = new WheelRailImpactSource(48000, 343, 16, 2, 1);
        float[] pcm = new float[48000 * 2], l = new float[256], r = new float[256], peaks = new float[SourceBus.COUNT];
        for (int offset = 0; offset < 48000; offset += 256) {
            int n = Math.min(256, 48000 - offset); Arrays.fill(l, 0); Arrays.fill(r, 0);
            src.render(q, snap, g.getSnapshot(), 1, 1, l, r, peaks, SourceBus.WHEEL_RAIL.ordinal(), n, newStats);
            for (int i = 0; i < n; i++) { pcm[(offset + i) * 2] = l[i]; pcm[(offset + i) * 2 + 1] = r[i]; }
        }
        WavExporter.writePcm16Stereo(dir.resolve("impact_new_cabin.wav"), 48000, pcm, 48000);
        PrismriverEngine e = engine(p, g); publish(e, g, 8, true, true, false, -1); float[] block = new float[512];
        pcm = new float[48000 * 4];
        for (int offset = 0; offset < 96000; offset += 256) {
            int n = Math.min(256, 96000 - offset); e.renderBlock(block, n);
            System.arraycopy(block, 0, pcm, offset * 2, n * 2);
        }
        WavExporter.writePcm16Stereo(dir.resolve("brake_trailer_disc_cabin.wav"), 48000, pcm, 96000);
        VehiclePreset highPreset = ProfileLoader.loadBuiltin("crh380al_6041l");
        PrismriverEngine high = engine(highPreset, g); high.setBusSolo(SourceBus.BRAKE, false);
        publish(high, g, 350 / 3.6f, false, false, false, -1);
        WheelRailImpactEvent first = impact(1, 1_500_000_000L, g.getVersion(), 350 / 3.6f);
        high.offerWheelRailImpact(first);
        first.eventId = 2; first.timestampNanos += Math.round(2.5 / (350 / 3.6) * 1_000_000_000.0); high.offerWheelRailImpact(first);
        pcm = new float[48000 * 4];
        for (int offset = 0; offset < 96000; offset += 256) {
            int n = Math.min(256, 96000 - offset); high.renderBlock(block, n);
            System.arraycopy(block, 0, pcm, offset * 2, n * 2);
        }
        WavExporter.writePcm16Stereo(dir.resolve("impact_350kmh_cabin_context.wav"), 48000, pcm, 96000);
        System.out.println("Samples: " + dir.toAbsolutePath());
    }
    private static final RenderStats newStats = new RenderStats();
    public static void main(String[] args) throws Exception {
        queueTests(); crossingTests(); pausedAndEpochTests(); bufferedHighSpeedTests(); squealDeterminism();
        discSpectrum(44100); discSpectrum(48000); modalTest(44100); modalTest(48000); timingTests();
        VehiclePreset p = ProfileLoader.loadBuiltin("crh380al_6041l"); roundTrip(p); stationOwnership(p); movingBrakeTiming(); brakeTests(p); pressureAndSpatialTests(); highSpeedAudibility(); allocation(p); exportSamples(p);
        System.out.println("Acoustics checks passed: " + checks);
    }
}
