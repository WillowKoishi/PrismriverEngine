package willow.train.prismriver.studio;

import willow.train.prismriver.api.AudioConfig;
import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.profile.ProfileLoader;
import willow.train.prismriver.runtime.PrismriverEngine;
import willow.train.prismriver.runtime.TrainMeetingCoupler;
import willow.train.prismriver.runtime.WavExporter;
import willow.train.prismriver.studio.StudioSimulator.Scenario;
import willow.train.prismriver.studio.TrainMeetingSimulator.MeetingPreset;

import java.io.IOException;
import java.nio.file.Path;

/** Render the actual Studio controls at sample time, with one gain scale across all previews. */
public final class StudioAuditions {
    private static final AudioConfig CONFIG = AudioConfig.defaults();
    private final PrismriverEngine engine;
    private final StudioSimulator sim;
    private final float[] block = new float[2 * CONFIG.blockSamples];
    private TrainMeetingCoupler coupler;
    private TrainMeetingSimulator meeting;

    private StudioAuditions(Scenario scenario) throws IOException {
        this(scenario, "crh380a");
    }

    private StudioAuditions(Scenario scenario, String model) throws IOException {
        var preset = ProfileLoader.loadBuiltin(model);
        var graph = VehicleAcousticGraph.buildFormation(preset);
        engine = new PrismriverEngine(CONFIG, preset, graph, 1001L);
        sim = new StudioSimulator(engine, graph);
        sim.setScenario(scenario);
    }

    private void setMeeting(MeetingPreset preset) {
        if (coupler == null) {
            var graph = VehicleAcousticGraph.buildFormation(engine.getPreset());
            var other = new PrismriverEngine(CONFIG, engine.getPreset(), graph, 2002L);
            coupler = new TrainMeetingCoupler(engine, other);
            meeting = new TrainMeetingSimulator(sim, other, graph, coupler);
            meeting.autoLoop = false;
        }
        meeting.applyPreset(preset);
    }

    private void render(float dt, int frames) {
        sim.stepAndPublish(dt);
        if (meeting != null) {
            meeting.stepAndPublish(dt);
            coupler.renderBlock(block, frames);
        } else {
            engine.renderBlock(block, frames);
        }
        for (int i = 0; i < frames * 2; i++) {
            if (!Float.isFinite(block[i]) || Math.abs(block[i]) >= 1f)
                throw new AssertionError("Invalid signal in " + sim.scenario);
        }
    }

    private void export(String name, int seconds) throws IOException {
        export(name, seconds, false);
    }

    private void export(String name, int seconds, boolean shortTunnel) throws IOException {
        int sr = CONFIG.sampleRate;
        int total = seconds * sr;
        float[] pcm = new float[2 * total];
        float peak = 0;
        for (int i = 0; i < total; i += CONFIG.blockSamples) {
            if (shortTunnel) {
                sim.environmentType = i >= sr && i < 4 * sr ? EnvironmentType.TUNNEL : EnvironmentType.VIADUCT;
            }
            int n = Math.min(total - i, CONFIG.blockSamples);
            render(i == 0 ? 0 : CONFIG.blockSamples / (float) sr, n);
            for (int frame = 0; frame < n; frame++) {
                int pos = i + frame;
                float fade = Math.min(1, Math.min(pos, total - 1 - pos) / (.04f * sr));
                for (int ch = 0; ch < 2; ch++) {
                    float v = block[2 * frame + ch] * fade;
                    pcm[2 * pos + ch] = v;
                    peak = Math.max(peak, Math.abs(v));
                }
            }
        }
        if (peak < .001f) throw new AssertionError("Silent preview " + name);
        WavExporter.writePcm16Stereo(Path.of("build", "auditions", name + ".wav"), sr, pcm, total);
        System.out.printf("%s  %ds  peak %.3f%n", name, seconds, peak);
    }

    private static void verifyArrival(float dt) throws IOException {
        var arrival = new StudioAuditions(Scenario.PLATFORM_ARRIVE);
        // Advance the approach on the simulator timeline, then render the final metres.
        for (int i = 0; i < 250; i++) arrival.sim.stepAndPublish(.1f);
        arrival.engine.setBusSolo(SourceBus.BRAKE, true);
        int stopped = 0;
        float rub = 0, vent = 0, settled = 0;
        for (int i = 0; i < 5 / dt; i++) {
            arrival.render(dt, CONFIG.blockSamples);
            float brake = arrival.engine.getStats().busPeaks[SourceBus.BRAKE.ordinal()];
            if (arrival.sim.speedKmh > 0) {
                rub = Math.max(rub, brake);
            } else {
                float elapsed = stopped++ * dt;
                if (elapsed >= .22f && elapsed < .7f) vent = Math.max(vent, brake);
                if (elapsed >= 2) settled = Math.max(settled, brake);
            }
        }
        float target = arrival.sim.getGraph().getSnapshot().trainLength * .46f;
        if (arrival.sim.speedKmh != 0 || Math.abs(target - arrival.sim.trainHeadX) > .1f)
            throw new AssertionError("Station stop missed the platform");
        if (rub < .001f || vent < .001f || settled > .001f)
            throw new AssertionError("Friction, exhaust, settled levels: " + rub + ", " + vent + ", " + settled);
    }

    // Exercise the actual raster, including the leading edge below one pixel/frame.
    // No wall-clock thresholds: the same motion must work on a headless build.
    private static void verifySlowMotion() throws IOException {
        var live = new StudioAuditions(Scenario.PLATFORM_SLOW_ARRIVAL);
        var platform = new PlatformTestPanel(live.engine, live.sim, () -> {});
        var track = new TrackVisualizerPanel(live.engine, live.sim);
        var image = new java.awt.image.BufferedImage(640, 220, java.awt.image.BufferedImage.TYPE_INT_RGB);
        var g = image.createGraphics();
        try {
            for (var view : new java.awt.Component[]{platform.getComponent(0), track}) {
                view.setSize(640, 220);
                int[] previous = null;
                int changed = 0;
                for (int i = 0; i <= 60; i++) {
                    live.sim.trainHeadX = -115 + i * (3 / 3.6f) / 60;
                    view.paint(g);
                    int[] edge = image.getRGB(200, view == track ? 114 : 96, 30, 1, null, 0, 30);
                    if (previous != null && !java.util.Arrays.equals(edge, previous)) changed++;
                    previous = edge;
                }
                if (changed < 35) throw new AssertionError("Low-speed train edge snapped to whole pixels: " + changed);
            }
        } finally {
            g.dispose();
        }
    }

    private static void verifyServiceStop() throws IOException {
        var live = new StudioAuditions(Scenario.PLATFORM_SLOW_ARRIVAL);
        var offline = new StudioAuditions(Scenario.MANUAL);
        for (int i = 0; i < 1800; i++) live.sim.stepAndPublish(1f / 60);
        float position = live.sim.trainHeadX;
        var copy = live.sim.copyForPlatformExport(offline.engine);
        if (copy.speedKmh != 40 || copy.listenerExtZ != 7 ||
                copy.platformFrames(CONFIG.sampleRate) != CONFIG.sampleRate * (StudioSimulator.SLOW_STOP_SECONDS + 3))
            throw new AssertionError("Service approach export must restart at the entrance");
        float previous = copy.speedKmh;
        int steps = StudioSimulator.SLOW_STOP_SECONDS * 50;
        for (int i = 0; i <= steps; i++) {
            copy.stepAndPublish(.02f);
            if (copy.speedKmh < 0 || copy.speedKmh > previous) throw new AssertionError("Arrival speed");
            previous = copy.speedKmh;
        }
        float expected = copy.getGraph().getSnapshot().trainLength * .46f;
        if (copy.speedKmh != 0 || Math.abs(copy.trainHeadX - expected) > .02f ||
                live.sim.trainHeadX != position || copy.torqueNormalized != 0)
            throw new AssertionError("Service approach did not settle independently of live train");
    }

    private static void verifyBrakePreview(String model) throws IOException {
        var preview = new StudioAuditions(Scenario.PLATFORM_BRAKE_PREVIEW, model);
        var slow = new StudioAuditions(Scenario.PLATFORM_SLOW_ARRIVAL, model);
        slow.sim.stepAndPublish(StudioSimulator.SLOW_STOP_SECONDS - StudioSimulator.BRAKE_PREVIEW_SECONDS);
        if (preview.sim.speedKmh != 16 || preview.sim.listenerExtZ != 7
                || preview.sim.trainHeadX != slow.sim.trainHeadX
                || preview.sim.platformFrames(CONFIG.sampleRate) != 33 * CONFIG.sampleRate)
            throw new AssertionError("Preview must start on the last 30 seconds of the slow arrival");
        // Publish every three audio blocks, close to the live Studio timer.
        // Compare with the identical friction/rolling input and squeal disabled.
        var quiet = new StudioAuditions(Scenario.PLATFORM_BRAKE_PREVIEW, model);
        quiet.engine.getPreset().getBrake("estimated_disc_brake").squealGain = 0;
        double sharp = 0, baseline = 0;
        float dt = 3f * CONFIG.blockSamples / CONFIG.sampleRate;
        for (int i = 0; i < 90; i++) {
            if (i % 3 == 0) {
                preview.sim.stepAndPublish(dt);
                quiet.sim.stepAndPublish(dt);
            }
            preview.engine.renderBlock(preview.block, CONFIG.blockSamples);
            quiet.engine.renderBlock(quiet.block, CONFIG.blockSamples);
            // A second difference suppresses slow rolling and motor components.
            for (int j = 4; j < preview.block.length; j++) {
                float a = preview.block[j] - 2 * preview.block[j - 2] + preview.block[j - 4];
                float b = quiet.block[j] - 2 * quiet.block[j - 2] + quiet.block[j - 4];
                sharp += a * a;
                baseline += b * b;
            }
        }
        if (!(sharp > 2 * baseline && preview.engine.getStats().busPeaks[SourceBus.BRAKE.ordinal()] > .001f))
            throw new AssertionError(model + " missing brake squeal at 7 m: " + sharp + " / " + baseline);
        System.out.printf("%s brake preview, 7 m: high-pass power ratio %.2f%n", model, sharp / baseline);
    }

    private static void verifyDeparture(String model, Scenario departure) throws IOException {
        var live = new StudioAuditions(departure, model);
        var offline = new StudioAuditions(Scenario.MANUAL, model);
        float start = live.sim.trainHeadX;
        for (int i = 0; i < 350; i++) live.sim.stepAndPublish(.02f);
        float atSeven = live.sim.trainHeadX;
        var copy = live.sim.copyForPlatformExport(offline.engine);
        if (copy.speedKmh != 0 || copy.trainHeadX != start || atSeven <= start)
            throw new AssertionError("Departure export must begin from its own standstill");
        float length = copy.getGraph().getSnapshot().trainLength;
        float previous = start;
        int steps = copy.platformFrames(CONFIG.sampleRate) / (CONFIG.sampleRate / 50);
        float crossing = 0;
        for (int i = 1; i <= steps; i++) {
            copy.stepAndPublish(.02f);
            if (copy.trainHeadX < previous || (i <= 50 && copy.speedKmh > 0))
                throw new AssertionError("Departure must stay put during release and never wrap");
            if (previous < length && copy.trainHeadX >= length) crossing = i / 50f;
            previous = copy.trainHeadX;
        }
        float expected = model.equals("crh380al") ? 42.2f : 32.2f;
        if (departure == Scenario.PLATFORM_SERVICE_DEPART && Math.abs(crossing - expected) > .5f)
            throw new AssertionError("Unexpected service departure tail crossing " + crossing);
        if (previous < length + offline.engine.getPreset().exterior.cullDistMeters || live.sim.trainHeadX != atSeven)
            throw new AssertionError("Incomplete or destructive departure export");
    }

    private static void verifyStationRun(String model) throws IOException {
        var train = new StudioAuditions(Scenario.PLATFORM_SERVICE_ARRIVAL, model);
        float start = train.sim.trainHeadX;
        float previous = 72;
        for (int i = 0; i < 2001; i++) {
            train.sim.stepAndPublish(.02f);
            if (train.sim.speedKmh > previous || train.sim.speedKmh < 0 || train.sim.torqueNormalized > 0)
                throw new AssertionError("Non-monotone service brake");
            previous = train.sim.speedKmh;
            if (i == 999 && (Math.abs(previous - 36) > .01f || train.sim.torqueNormalized >= 0))
                throw new AssertionError("Midpoint speed or regenerative effort");
        }
        if (previous != 0 || train.sim.torqueNormalized != 0 || Math.abs(train.sim.trainHeadX - start - 400) > .01)
            throw new AssertionError("Expected stop after 400 m");

        var topology = train.sim.getGraph().getSnapshot();
        var run = new StationRun(topology);
        run.brake(36, .5f);
        float recovered = run.residualPerBogie - run.torque * 2 * 9280;
        if (Math.abs(recovered - run.frictionPerTrailerBogie) > .01f || run.residualPerBogie <= 0)
            throw new AssertionError("Friction and regeneration do not sum to the required braking force");
        run.brake(3, .5f);
        if (run.torque != 0 || run.residualPerBogie != run.frictionPerTrailerBogie)
            throw new AssertionError("Regeneration should have cut out before standstill");

        var preview = new StudioAuditions(Scenario.PLATFORM_DEPART, model);
        train.sim.setScenario(Scenario.PLATFORM_SERVICE_DEPART);
        float previousLoad = 1;
        for (int target : new int[]{60, 70}) {
            for (var scene : new StudioAuditions[]{train, preview}) {
                for (int i = 0; i < 3000 && scene.sim.speedKmh < target; i++) scene.sim.stepAndPublish(.02f);
                for (int i = 0; i < 4; i++) scene.render(0, CONFIG.blockSamples);
                String stage = scene.engine.getStats().activeModulationStage;
                if (Math.abs(scene.sim.speedKmh - target) > .13f ||
                        !(target == 60 ? "async_400" : "async_1000").equals(stage))
                    throw new AssertionError(scene.sim.scenario + " at " + scene.sim.speedKmh + " km/h: " + stage);
            }
            float load = train.sim.torqueNormalized;
            if (load < .8f || load >= previousLoad || Math.abs(load - preview.sim.torqueNormalized) > .001f)
                throw new AssertionError("Same speed requires the same traction envelope");
            previousLoad = load;
        }
    }

    public static void main(String[] args) throws IOException {
        var check = new StudioAuditions(Scenario.MANUAL);
        float dt = CONFIG.blockSamples / (float) CONFIG.sampleRate;
        verifyArrival(dt);
        verifyServiceStop();
        for (String model : new String[]{"crh380a", "crh380al"}) {
            verifyStationRun(model);
            verifyBrakePreview(model);
            verifyDeparture(model, Scenario.PLATFORM_SERVICE_DEPART);
            verifyDeparture(model, Scenario.PLATFORM_DEPART);
        }
        try {
            javax.swing.SwingUtilities.invokeAndWait(() -> {
                try {
                    verifySlowMotion();
                } catch (IOException e) {
                    throw new java.io.UncheckedIOException(e);
                }
            });
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            throw new IOException(e);
        } catch (java.lang.reflect.InvocationTargetException e) {
            throw new IOException(e.getCause());
        }
        for (Scenario scenario : Scenario.values()) {
            check.sim.setScenario(scenario);
            for (int i = 0; i < 16; i++) check.render(dt, CONFIG.blockSamples);
        }
        for (MeetingPreset preset : MeetingPreset.values()) {
            check.setMeeting(preset);
            if (check.meeting.topology().carriageCount != preset.oncomingCars)
                throw new AssertionError("Wrong oncoming formation for " + preset);
            for (int i = 0; i < 16; i++) check.render(dt, CONFIG.blockSamples);
        }
        check.setMeeting(MeetingPreset.HIGH_350);
        check.meeting.triggerPassSoon(2.3f);
        for (int i = 0; i < 400; i++) check.meeting.stepAndPublish(.02f);
        if (check.meeting.oncomingHeadRelX + check.meeting.topology().trainLength > -500)
            throw new AssertionError("Meeting stopped with the tail still in acoustic range");
        System.out.printf("Studio: %d scenarios, %d meetings%n", Scenario.values().length, MeetingPreset.values().length);
        if (args.length == 1 && "--check".equals(args[0])) {
            StudioPassBalance.verify();
            return;
        }

        new StudioAuditions(Scenario.PLATFORM_DEPART).export("crh380a_platform_depart", 13);
        var departure = new StudioAuditions(Scenario.PLATFORM_SERVICE_DEPART, "crh380al");
        departure.export("crh380al_platform_service_depart", departure.sim.platformFrames(CONFIG.sampleRate) / CONFIG.sampleRate);
        new StudioAuditions(Scenario.STATION_DEPART).export("crh380a_cabin_depart", 26);
        var stop = new StudioAuditions(Scenario.MIXED_BRAKE);
        stop.sim.listenerType = ListenerType.EXTERIOR;
        stop.sim.environmentType = EnvironmentType.OPEN_FIELD;
        stop.sim.listenerExtZ = 6;
        stop.sim.trainHeadX = 55;
        stop.sim.speedKmh = 30;
        stop.export("crh380a_blended_stop", 13);
        if (stop.sim.speedKmh != 0) throw new AssertionError("Failed to stop");
        new StudioAuditions(Scenario.PLATFORM_HIGH_FLYBY).export("crh380a_platform_350", 9);
        var platform = new StudioAuditions(Scenario.PLATFORM_PASS_270, "crh380al");
        platform.export("crh380al_platform_270", platform.sim.platformFrames(CONFIG.sampleRate) / CONFIG.sampleRate);
        new StudioAuditions(Scenario.PLATFORM_SERVICE_ARRIVAL).export("crh380a_platform_service_arrival",
                StationRun.STOP_SECONDS + 3);
        new StudioAuditions(Scenario.PLATFORM_SLOW_ARRIVAL).export("crh380a_platform_arrival",
                StudioSimulator.SLOW_STOP_SECONDS + 3);
        var preview = new StudioAuditions(Scenario.PLATFORM_BRAKE_PREVIEW);
        preview.export("crh380a_brake_preview", preview.sim.platformFrames(CONFIG.sampleRate) / CONFIG.sampleRate);
        var pass = new StudioAuditions(Scenario.MANUAL);
        pass.setMeeting(MeetingPreset.HIGH_350);
        pass.meeting.triggerPassSoon(2.3f);
        pass.export("crh380a_meeting_350", 8);
        var tunnel = new StudioAuditions(Scenario.MANUAL, "crh380al");
        tunnel.sim.speedKmh = 350;
        tunnel.sim.listenerCarriageIndex = 15;
        tunnel.sim.listenerType = ListenerType.PASSENGER_CABIN;
        tunnel.sim.tractionMode = willow.train.prismriver.api.TractionMode.COASTING;
        tunnel.sim.torqueNormalized = 0;
        tunnel.export("crh380al_rear_short_tunnel", 11, true);
    }
}
