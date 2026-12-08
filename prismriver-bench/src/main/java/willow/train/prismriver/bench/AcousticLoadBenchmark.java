package willow.train.prismriver.bench;

import willow.train.prismriver.api.*;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.*;
import willow.train.prismriver.profile.*;
import willow.train.prismriver.runtime.*;
import java.lang.management.ManagementFactory;
import java.util.Arrays;

/** Reproducible synthetic pressure scenes; reports observations, not real-time device guarantees. */
public final class AcousticLoadBenchmark {
    private static final int SR = 48000, BLOCK = 256, WARM = 400, MEASURE = 800;
    private static final long BASE = 1_000_000_000L;
    private static final class Scene {
        final PrismriverEngine[] engines;
        final WheelRailImpactEvent[] events;
        final MultiVehicleAudioMixer mixer;
        final float[] pcm = new float[BLOCK * 2];
        Scene(int trains, int cars) throws Exception {
            AudioConfig cfg = new AudioConfig(SR, BLOCK, 2, 343, 240, cars, cars * 2, 1, 38);
            VehiclePreset preset = ProfileLoader.loadBuiltin("crh380al_6041l");
            preset.tuning.reverbEnabled = false; preset.tuning.userEqEnabled = false;
            VehicleAcousticGraph graph = new VehicleAcousticGraph();
            for (int c = 0; c < cars; c++) {
                graph.addCarriage("car_" + c, "crh380al_coach_body", 25, false);
                graph.addBogie("bogie_" + c + "a", c, -8, "crh380al_trailer_bogie", null, false);
                graph.addBogie("bogie_" + c + "b", c, 8, "crh380al_trailer_bogie", null, false);
                if (c > 0) graph.coupleCarriages(c - 1, c);
            }
            engines = new PrismriverEngine[trains]; events = new WheelRailImpactEvent[trains];
            for (int t = 0; t < trains; t++) {
                PrismriverEngine e = new PrismriverEngine(cfg, preset, graph, 100 + t);
                e.setOutputMode(OutputMode.RAW);
                for (SourceBus bus : SourceBus.values()) if (bus != SourceBus.BRAKE && bus != SourceBus.WHEEL_RAIL) e.setBusMuted(bus, true);
                AudioSnapshot s = e.beginSnapshotWrite(); s.sessionEpoch = 1; s.timestampNanos = BASE;
                s.topologyVersion = graph.getVersion(); s.carriageCount = cars; s.bogieCount = cars * 2; s.trainSpeedMps = 20;
                s.listener.type = ListenerType.EXTERIOR; s.listener.x = 0; s.listener.y = 1.5f; s.listener.z = 8 + t * 2;
                s.listener.setOrientation(0, 0, -1, 0, 1, 0);
                for (int c = 0; c < cars; c++) {
                    CarriageRuntimeState car = s.carriages[c]; car.carriageIndex = c; car.carriageId = "car_" + c;
                    car.carbodyProfileId = "crh380al_coach_body"; car.x = -25 * c;
                }
                for (int b = 0; b < cars * 2; b++) {
                    BogieRuntimeState bogie = s.bogies[b]; bogie.stableId = b + 1; bogie.bogieIndex = b;
                    bogie.active = true; bogie.carriageIndex = b / 2; bogie.bogieProfileId = "crh380al_trailer_bogie";
                    bogie.x = -25 * (b / 2) + (b % 2 == 0 ? -8 : 8); bogie.y = .5f;
                    bogie.brake.valid = true; bogie.brake.validMask = BrakeRuntimeState.FORCE | BrakeRuntimeState.WHEEL_ANGULAR_SPEED;
                    bogie.brake.frictionBrakeForceN = 40000; bogie.brake.wheelAngularSpeedRadS = 20 / .43f;
                }
                e.commitSnapshotWrite(); engines[t] = e;
                WheelRailImpactEvent event = new WheelRailImpactEvent(); event.sessionEpoch = 1;
                event.topologyRevision = graph.getVersion(); event.carriageIndex = 0; event.speedMps = 20;
                event.bogieId = 2; event.x = 0; event.y = .5; event.z = 0; event.type = TrackImpactType.JOINT;
                events[t] = event;
            }
            mixer = new MultiVehicleAudioMixer(cfg, .92f); mixer.setEngines(engines);
        }
        void emit(int block) {
            if (block % 24 != 0) return;
            long timestamp = BASE + Math.round(block * (double) BLOCK / SR * 1_000_000_000.0);
            for (int i = 0; i < engines.length; i++) {
                WheelRailImpactEvent e = events[i]; e.eventId++; e.timestampNanos = timestamp;
                engines[i].offerWheelRailImpact(e);
                e.eventId++; e.timestampNanos = timestamp + 1_000_000;
                engines[i].offerWheelRailImpact(e);
            }
        }
    }
    private static void measure(int trains, int cars) throws Exception {
        Scene s = new Scene(trains, cars);
        for (int b = 0; b < WARM; b++) { s.emit(b); s.mixer.renderBlock(s.pcm, BLOCK); }
        long[] times = new long[MEASURE];
        java.lang.management.ThreadMXBean raw = ManagementFactory.getThreadMXBean();
        com.sun.management.ThreadMXBean bean = raw instanceof com.sun.management.ThreadMXBean b && b.isThreadAllocatedMemorySupported() ? b : null;
        if (bean != null) bean.setThreadAllocatedMemoryEnabled(true);
        long thread = Thread.currentThread().getId(), allocated = bean == null ? -1 : bean.getThreadAllocatedBytes(thread);
        int maxVoices = 0;
        for (int i = 0; i < MEASURE; i++) {
            s.emit(WARM + i); long t = System.nanoTime(); s.mixer.renderBlock(s.pcm, BLOCK); times[i] = System.nanoTime() - t;
            if (!Float.isFinite(s.pcm[(i % BLOCK) * 2])) throw new AssertionError("nonfinite sample");
            int voices = 0; for (PrismriverEngine e : s.engines) voices += e.getStats().activeImpactVoices;
            maxVoices = Math.max(maxVoices, voices);
        }
        long bytes = bean == null ? -1 : bean.getThreadAllocatedBytes(thread) - allocated;
        long overflows = 0, queueDrops = 0; int highWater = 0;
        for (PrismriverEngine e : s.engines) {
            overflows += e.getStats().impactVoiceOverflows; queueDrops += e.getImpactEventQueue().droppedCount();
            highWater = Math.max(highWater, e.getImpactEventQueue().highWaterMark());
        }
        Arrays.sort(times);
        System.out.printf("trains=%d cars/train=%d P50=%.3f ms P95=%.3f ms P99=%.3f ms max=%.3f ms allocated=%d B/800 blocks maxImpactVoices=%d voiceOverflow=%d queueHighWater=%d queueDrops=%d underruns=%d%n",
                trains, cars, times[MEASURE/2]/1e6, times[(int)(MEASURE*.95)]/1e6, times[(int)(MEASURE*.99)]/1e6,
                times[MEASURE-1]/1e6, bytes, maxVoices, overflows, highWater, queueDrops, s.mixer.getUnderrunCount());
    }
    public static void main(String[] args) throws Exception {
        System.out.println("JVM=" + System.getProperty("java.version") + ", arch=" + System.getProperty("os.arch") + ", sr=48000, block=256, warm=400, measured=800");
        System.out.println("Exterior, active trailer disc brakes, two impacts every 24 blocks per train; no physical audio device.");
        for (int trains : new int[]{1, 2, 4, 8}) measure(trains, 8);
        measure(1, 16); measure(1, 128);
    }
}
