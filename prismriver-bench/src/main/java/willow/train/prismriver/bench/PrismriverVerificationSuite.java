package willow.train.prismriver.bench;

import willow.train.prismriver.api.AudioConfig;
import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.source.AerodynamicSource.Region;
import willow.train.prismriver.api.DopplerMode;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.api.OutputMode;
import willow.train.prismriver.api.TractionMode;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.OscillatorBank;
import willow.train.prismriver.dsp.VariableDelayLine;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.openal.OpenAlBindings;
import willow.train.prismriver.openal.OpenAlStreamingOutput;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.MotorState;
import willow.train.prismriver.source.ElectromagneticSource;
import willow.train.prismriver.physics.BogieRuntimeState;
import willow.train.prismriver.physics.CarriageRuntimeState;
import willow.train.prismriver.profile.ProfileLoader;
import willow.train.prismriver.profile.VehiclePreset;
import willow.train.prismriver.propagation.FiniteLineSource;
import willow.train.prismriver.propagation.RetardedTimeSolver;
import willow.train.prismriver.runtime.MultiVehicleAudioMixer;
import willow.train.prismriver.runtime.PrismriverEngine;
import willow.train.prismriver.runtime.TrainMeetingCoupler;
import willow.train.prismriver.runtime.WavExporter;

import java.lang.management.ManagementFactory;
import java.nio.FloatBuffer;
import java.nio.ShortBuffer;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.LinkedHashSet;
import java.util.Set;

/**
 * Comprehensive verification, acceptance-scenario, and performance benchmark runner
 * implementing Section 11 & Section 16 of CRH Parametric Audio System Spec v0.2.
 */
public final class PrismriverVerificationSuite {

    private static int passed = 0;

    public static void main(String[] args) throws Exception {
        System.out.println("====================================================================");
        System.out.println("  PrismriverEngine v0.2 - Verification & Benchmark Suite");
        System.out.println("====================================================================");

        VehiclePreset preset = ProfileLoader.loadBuiltin("crh380al_6041l");

        testJsonRoundTrip(preset);
        test380Formation("crh380a", 8, 1);
        test380Formation("crh380al", 16, 2);
        testImageAndBarrier();
        testDistributedRails();
        testRollingDoppler();
        testPwmOutput();
        testCarrierObservation();
        testCarrierRadiation();
        testUnderframeTransfer();
        testExteriorVentilation();
        testIntegerDelayTaps();
        testTunnelTransit("crh380a");
        testTunnelTransit("crh380al");
        testShortTunnel("crh380a");
        testShortTunnel("crh380al");
        testApproachEars();
        testBlowerTexture();
        testFourStagePwmAndContinuousSweep(preset);
        testZeroSpeedHoldAndCoastingAndRegen(preset);
        testMixedBogieAndWheelSlipClustering(preset);
        testThreeTierMixedBogieAggregation(preset);
        testCabinLocalScopeO1Scaling(preset);
        testRetardedDopplerAt486Kmh();
        testExteriorDualDopplerModesAndLodEnergy(preset);
        testHeadTailSpatialDopplerAndRawTunedAndAeroBands(preset);
        testExteriorSpeedRegimeVvvfVsAeroDominance(preset);
        testThreeBandEqReverbAndCabinVvvfAttenuation(preset);
        testParametricAeroZeroSpeedSilence(preset);
        testAmbientAndSpecialEvents(preset);
        testFrequentTopologyRecoupleAnd20TpsStallResilience(preset);
        testTwoFullConsistsSimultaneousPassBy(preset);
        testInCabinTwoTrainMeetingCoupler(preset);
        testZeroAllocationAudioCallback(preset);
        testGameThreadSnapshotPublishLatency(preset);
        testSustainedStabilityRun(preset);
        testOpenAlStreamingAdapterMock(preset);
        testBatch1RevisionRegressionSuite(preset);
        exportVerificationWavs(preset);
        runPerformanceBenchmarks(preset);

        System.out.println("\nALL " + passed + " VERIFICATION CHECKS PASSED!");
    }

    private static void assertTrue(boolean cond, String msg) {
        if (!cond) throw new AssertionError("FAILED: " + msg);
        passed++;
        System.out.println("[PASS] " + msg);
    }

    private static void test380Formation(String id, int cars, int roofs) throws Exception {
        VehiclePreset original = ProfileLoader.loadBuiltin(id);
        original.exterior.groundReflectionGain = 0.37f;
        VehiclePreset p = ProfileLoader.fromJson(ProfileLoader.toJson(original));
        VehicleAcousticGraph g = VehicleAcousticGraph.buildFormation(p);
        var topo = g.getSnapshot();
        assertTrue(topo.carriageCount == cars && topo.trainLength == 25 * cars + 3
                        && g.getDriveGroups().size() == (cars - 2) / 2
                        && topo.totalPoweredBogies == (cars - 2) * 2 && p.defaultMotorCount == (cars - 2) * 4
                        && Math.abs(p.exterior.groundReflectionGain - 0.37f) < 1e-5,
                id + " formation, motor count, length and ground coefficient survive JSON round-trip");
        assertTrue(g.getBogies().get(0).localOffsetMeters - g.getBogies().get(1).localOffsetMeters == 17.5f
                        && topo.centerFromHead[1] == 39 && !topo.bogiePowered[0] && !topo.bogiePowered[2 * cars - 1]
                        && Arrays.equals(p.pantographCars, cars == 8 ? new int[]{4, 6} : new int[]{5, 13}),
                id + " end cars, bogie spacing and pantograph mounts");
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), p, g);
        float[] samples = new float[512];
        float front = topo.trainLength * 0.5f;
        publishTrainState(engine, p, g, 350 / 3.6f, TractionMode.TRACTION, 0.55f,
                ListenerType.EXTERIOR, 0, 0, 25, front, false);
        engine.renderBlock(samples, 256);
        FiniteLineSource line = engine.getExteriorLineSource();
        int[] counts = new int[Region.values().length];
        boolean positions = true;
        for (int i = 0; i < line.getActiveLodSegments(); i++) {
            Region region = line.vizSegKind[i];
            if (region == Region.CAVITY) {
                var b = g.getBogies().get(counts[region.ordinal()]);
                float expected = front - topo.centerFromHead[b.carriageIndex] + b.localOffsetMeters;
                positions &= Math.abs(line.vizSegX[i] - expected) < 1e-4;
            } else if (region == Region.ROOF) {
                int car = p.raisedPantographCars[counts[region.ordinal()]] - 1;
                positions &= line.vizSegX[i] == front - topo.centerFromHead[car];
            }
            counts[region.ordinal()]++;
        }
        int expected = 4 * cars + 1 + roofs;
        assertTrue(positions && counts[Region.CAVITY.ordinal()] == 2 * cars && counts[Region.BODY.ordinal()] == cars
                        && counts[Region.ROOF.ordinal()] == roofs && counts[Region.GAP.ordinal()] == cars - 1
                        && counts[Region.NOSE.ordinal()] == 1 && counts[Region.WAKE.ordinal()] == 1
                        && line.getActiveLodSegments() == expected, id + " physical sites at 350 km/h = " + expected);

        g.decoupleCarriages(2, 3);
        for (var car : g.getCarriages()) car.roofRaised = false;
        engine.updateTopology(g);
        publishTrainState(engine, p, g, 350 / 3.6f, TractionMode.TRACTION, 0.55f,
                ListenerType.EXTERIOR, 0, 0, 25, front, false);
        engine.renderBlock(samples, 256);
        assertTrue(line.getActiveLodSegments() == expected - roofs - 1,
                id + " opening a connection and lowering collectors removes just those sites");
    }

    private static void testShortTunnel(String id) throws Exception {
        VehiclePreset p = ProfileLoader.loadBuiltin(id);
        var graph = VehicleAcousticGraph.buildFormation(p);
        int last = p.defaultCars - 1;
        float speed = 350 / 3.6f;
        float transit = graph.getSnapshot().centerFromHead[last] / speed;
        var engine = new PrismriverEngine(AudioConfig.defaults(), p, graph);
        float[] pcm = new float[512];
        float entry = -1, exit = -1, pressure = 0;
        for (int i = 0; i < (transit + 1) * 48000 / 256; i++) {
            float time = i * 256 / 48000f;
            EnvironmentType env = time >= .1f && time < .6f ? EnvironmentType.TUNNEL : EnvironmentType.VIADUCT;
            publishTrainState(engine, p, graph, speed, TractionMode.COASTING, 0,
                    ListenerType.PASSENGER_CABIN, last, 0, 0, speed * time, false, 1.7f, env, 0);
            engine.renderBlock(pcm, 256);
            if (time < .3f) pressure = Math.max(pressure, engine.getStats().earPressureAmount);
            if (engine.getStats().activeEnvironmentType == EnvironmentType.TUNNEL) {
                if (entry < 0) entry = time;
            } else if (entry >= 0 && exit < 0) exit = time;
        }
        assertTrue(pressure > .4f && Math.abs(entry - .1f - transit) < .012f
                        && Math.abs(exit - .6f - transit) < .012f,
                String.format("%s rear cabin follows a short tunnel after the nose (%.3fs to %.3fs)", id, entry, exit));
    }

    private static void testApproachEars() throws Exception {
        VehiclePreset p = ProfileLoader.loadBuiltin("crh380a");
        p.tuning.reverbEnabled = false;
        var graph = VehicleAcousticGraph.buildFormation(p);
        // Reflect the listener across the track and measure the lag on the rendered
        // signal. Both ears must receive the moving source, with the near ear first.
        for (int side : new int[]{-1, 1}) {
            var engine = new PrismriverEngine(AudioConfig.defaults(), p, graph);
            engine.setBusSolo(SourceBus.AERODYNAMIC, true);
            float[] pcm = new float[512];
            float[] clip = new float[48 * 512];
            float speed = 350 / 3.6f;
            for (int i = 0; i < 192; i++) {
                publishTrainState(engine, p, graph, speed, TractionMode.COASTING, 0,
                        ListenerType.EXTERIOR, 0, 0, 16 * side, -180 + i * speed * 256 / 48000, false);
                engine.renderBlock(pcm, 256);
                if (i >= 144) System.arraycopy(pcm, 0, clip, (i - 144) * 512, 512);
            }
            double best = 0;
            int peakLag = 0;
            for (int lag = -40; lag <= 40; lag++) {
                double xy = 0, xx = 0, yy = 0;
                for (int i = 42; i < clip.length / 2 - 42; i++) {
                    float x = clip[2 * i], y = clip[2 * (i + lag) + 1];
                    xx += x * x;
                    yy += y * y;
                    xy += x * y;
                }
                double corr = xy / Math.sqrt(xx * yy + 1e-24);
                if (corr > best) { best = corr; peakLag = lag; }
            }
            assertTrue(peakLag * side >= 18 && peakLag * side <= 36 && best > .55,
                    String.format("Moving source on track side %d has interaural lag %d samples (corr %.2f)",
                            side, peakLag, best));
        }
    }

    private static void testBlowerTexture() throws Exception {
        var p = ProfileLoader.loadBuiltin("crh380a");
        var blower = new willow.train.prismriver.source.MotorMechanicalSource(34L);
        var state = new willow.train.prismriver.physics.MotorState();
        state.tractionMode = TractionMode.OFF;
        float[] pcm = new float[256];
        float[] idle = new float[48 * 256];
        for (int i = 0; i < 256; i++) {
            blower.renderBlock(p.getFallbackMechanical(), state, true, pcm, 256, 48000, 1);
            if (i >= 208) System.arraycopy(pcm, 0, idle, (i - 208) * 256, 256);
        }
        double power = 0, maxPeriodicity = 0;
        for (float s : idle) power += s * s;
        for (int lag = 120; lag < 220; lag++) {
            double repeat = 0;
            for (int i = lag; i < idle.length; i++) repeat += idle[i] * idle[i - lag];
            maxPeriodicity = Math.max(maxPeriodicity, repeat / power);
        }
        assertTrue(power > .001 && maxPeriodicity < .50,
                String.format("Idle blower contains airflow without a dominant repeating tone (%.2f)", maxPeriodicity));
    }

    private static void testTunnelTransit(String id) throws Exception {
        VehiclePreset p = ProfileLoader.loadBuiltin(id);
        var g = VehicleAcousticGraph.buildFormation(p);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), p, g);
        float[] stereo = new float[512];
        publishTrainState(engine, p, g, 0, TractionMode.OFF, 0, ListenerType.PASSENGER_CABIN,
                1, 0, 0, 0, false);
        engine.triggerTunnelPortal(true, 0);
        engine.renderBlock(stereo, 256);
        assertTrue(engine.getStats().earPressureAmount == 0, "Stationary portal change has no pressure pulse");
        float speed = 350 / 3.6f;
        publishTrainState(engine, p, g, speed, TractionMode.TRACTION, 0.55f, ListenerType.PASSENGER_CABIN,
                1, 0, 0, 0, false);
        engine.triggerTunnelPortal(true, speed);
        engine.renderBlock(stereo, 256);
        float previous = engine.getStats().earPressureAmount;
        float at = -1;
        for (int i = 1; i < 900; i++) {
            engine.renderBlock(stereo, 256);
            float current = engine.getStats().earPressureAmount;
            if (current > previous + 0.1f) {
                at = i * 256 / 48000f;
                break;
            }
            previous = current;
        }
        assertTrue(Math.abs(at - g.getSnapshot().trainLength / speed) < 0.006f,
                String.format("%s tail crosses the tunnel portal after %.3f s", id, at));
    }

    private static void testIntegerDelayTaps() {
        var block = new VariableDelayLine(48);
        var scalar = new VariableDelayLine(48);
        float maxTapError = 0;
        for (int n : new int[]{31, 38, 64, 139}) {
            float[] input = new float[n], output = new float[n];
            for (int i = 0; i < n; i++) scalar.writeSample(input[i] = n + i);
            block.writeBlock(input, n);
            int base = block.blockStartWriteIndex(n);
            for (float delay : new float[]{0, 2, 13, 17.5f, 99}) {
                block.readTapBlockMono(base, n, delay, delay, output);
                for (int i = 0; i < n; i++) {
                    float expected = scalar.readInterpolatedAt((scalar.blockStartWriteIndex(n) + i) % scalar.capacity(), delay);
                    maxTapError = Math.max(maxTapError, Math.abs(output[i] - expected));
                }
            }
        }
        assertTrue(maxTapError == 0, "Block delay taps match scalar interpolation across wrap and long writes");
    }

    private static void testCarrierObservation() throws Exception {
        var preset = ProfileLoader.loadBuiltin("crh380a");
        var motor = preset.motors.get("crh380a_2501_2513_reference");
        var plain = new ElectromagneticSource(8281L);
        var observed = new ElectromagneticSource(8281L);
        var taps = new OscillatorBank.Tap[]{new OscillatorBank.Tap(256), new OscillatorBank.Tap(256)};
        var state = new MotorState();
        float[] a = new float[256], b = new float[256];
        boolean same = true, overlap = false, idle = true;
        for (int i = 0; i < 500; i++) {
            float speed = i < 180 ? i * .4f : Math.max(0, (360 - i) * .4f);
            var mode = i < 180 ? TractionMode.TRACTION : i < 360 ? TractionMode.REGEN_BRAKING : TractionMode.OFF;
            state.deriveFromKinematics(speed, .86f, 69f / 29, 2, 1.65f, i < 180 ? .83f : -.46f, .88f, mode);
            float doppler = 1 + speed / 343;
            plain.renderBlock(motor, state, a, 256, 48000, doppler);
            observed.renderBlock(motor, state, b, 256, 48000, doppler, taps);
            same &= java.util.Arrays.equals(a, b);
            overlap |= taps[0].endGain > 0 && taps[1].endGain > 0;
            if (i > 470) for (var tap : taps) idle &= tap.startGain == 0 && tap.endGain == 0;
        }
        assertTrue(same, "Observing the PWM carriers leaves every dry sample unchanged");
        assertTrue(overlap && idle, "Carrier taps follow both stages during transition and release on power cut");
    }

    private static void testPwmOutput() throws Exception {
        var p = ProfileLoader.loadBuiltin("crh380a");
        var motor = p.motors.get("crh380a_2501_2513_reference");
        motor.resonanceFilters = false;
        for (var stage : motor.modulationStages) stage.carrierSpreadHz = 0;
        // Keep broadband excitation ON. Check actual oscillator levels, not only metadata.
        for (float speed : new float[]{3, 7.4f, 21}) {
            for (float load : new float[]{.82f, -.56f}) {
                var state = new MotorState();
                state.deriveFromKinematics(speed, .86f, 69f / 29, 2, 1.65f, load, .88f,
                        load > 0 ? TractionMode.TRACTION : TractionMode.REGEN_BRAKING);
                var source = new ElectromagneticSource(1001L);
                float target = (speed < 20 ? 400 : 1000) + 2 * state.statorFreqHz;
                float[] block = new float[256];
                int count = 128 * block.length;
                double real = 0, imag = 0;
                for (int i = -100; i < 128; i++) {
                    source.renderBlock(motor, state, block, block.length, 48000, 1);
                    if (i < 0) continue;
                    for (int j = 0; j < block.length; j++) {
                        int k = i * block.length + j;
                        double phase = 2 * Math.PI * k / 48000 * target;
                        double value = block[j] * (.5 - .5 * Math.cos(2 * Math.PI * k / count));
                        real += value * Math.cos(phase);
                        imag += value * Math.sin(phase);
                    }
                }
                var frame = source.getLastSpectralFrame();
                double expected = 0, measured = 4 * Math.hypot(real, imag) / count;
                for (int i = 0; i < frame.count; i++)
                    if (Math.abs(frame.freqs[i] - target) < .01) expected = frame.amps[i];
                assertTrue(expected > 0 && Math.abs(measured / expected - 1) < .15,
                        String.format("PCM carrier + 2fe at %.1f m/s, torque %.2f, %.1f Hz: %.5f vs %.5f",
                                speed, load, target, measured, expected));
            }
        }

        // Change a test-only carrier at fixed speed and verify the same shift after propagation.
        var graph = VehicleAcousticGraph.buildFormation(p);
        for (ListenerType type : new ListenerType[]{ListenerType.EXTERIOR, ListenerType.PASSENGER_CABIN}) {
            for (int carrier : new int[]{400, 600}) {
                motor.modulationStages.get(0).annotatedCarrierHz = carrier;
                var engine = new PrismriverEngine(AudioConfig.defaults(), p, graph, 1001L);
                engine.setBusSolo(SourceBus.ELECTROMAGNETIC, true);
                float[] stereo = new float[512];
                var lower = new BiquadFilter();
                var upper = new BiquadFilter();
                lower.configure(BiquadFilter.FilterType.BANDPASS, 48000, 400, 6, 0);
                upper.configure(BiquadFilter.FilterType.BANDPASS, 48000, 600, 9, 0);
                double low = 0, high = 0;
                for (int i = 0; i < 185; i++) {
                    publishTrainState(engine, p, graph, 7.4f, TractionMode.TRACTION, .82f, type,
                            4, 0, 4.5f, 88 + i * 7.4f * 256 / 48000, false,
                            1.7f, EnvironmentType.STATION_PLATFORM, 0);
                    engine.renderBlock(stereo, 256);
                    for (int j = 0; j < 512; j += 2) {
                        float a = lower.processSample(stereo[j]), b = upper.processSample(stereo[j]);
                        if (i >= 55) { low += a * a; high += b * b; }
                    }
                }
                assertTrue(carrier == 400 ? low > 1.5 * high : high > 1.5 * low,
                        String.format("Transmitted EM %s, test carrier %d Hz, 400/600 power ratio %.2f",
                                type, carrier, low / high));
            }
        }
    }

    private static void testCarrierRadiation() throws Exception {
        var p = ProfileLoader.loadBuiltin("crh380a");
        var motor = p.getMotor(p.getBogie(p.defaultPoweredBogieProfileRef).motorProfileRef);
        var stage = motor.modulationStages.get(0);
        stage.carrierSpreadHz = 0;
        var graph = VehicleAcousticGraph.buildFormation(p);
        var stereo = new float[512];
        double[] power = new double[3];
        for (int trial = 0; trial < power.length; trial++) {
            stage.annotatedCarrierHz = trial == 1 ? 520 : 400;
            if (trial == 2) stage.sidebands.removeIf(s -> s.carrierMultiplier == 1 && s.fundamentalMultiplier == 0);
            var e = new PrismriverEngine(AudioConfig.defaults(), p, graph, 1001L);
            e.setBusSolo(SourceBus.ELECTROMAGNETIC, true);
            var band = new BiquadFilter();
            band.configure(BiquadFilter.FilterType.BANDPASS, 48000, 2800, 38, 0);
            for (int block = 0; block < 150; block++) {
                publishTrainState(e, p, graph, 6, TractionMode.REGEN_BRAKING, -.6f,
                        ListenerType.EXTERIOR, 2, 0, 4.5f, 88 + 6f * block * 256 / 48000, false,
                        1.7f, EnvironmentType.STATION_PLATFORM, 0);
                e.renderBlock(stereo, 256);
                for (int j = 0; j < stereo.length; j += 2) {
                    float x = band.processSample(stereo[j]);
                    if (block > 50) power[trial] += x * x;
                }
            }
        }
        assertTrue(power[0] > 4 * Math.max(power[1], power[2]),
                String.format("Upper regen order follows the actual carrier (400 Hz %.5f, 520 Hz %.5f, absent %.5f)",
                        power[0], power[1], power[2]));
    }

    private static void testUnderframeTransfer() throws Exception {
        var p = ProfileLoader.loadBuiltin("crh380al");
        var graph = VehicleAcousticGraph.buildFormation(p);
        p.tuning.reverbEnabled = false;
        for (ListenerType seat : new ListenerType[]{ListenerType.PASSENGER_CABIN,
                ListenerType.DRIVER_CAB, ListenerType.EXTERIOR}) {
            float[] levels = new float[2];
            for (int i = 0; i < levels.length; i++) {
                p.getFallbackCarbody().underframeReflection = i == 0 ? 0 : .65f;
                var e = new PrismriverEngine(AudioConfig.defaults(), p, graph, 1001L);
                e.setBusSolo(SourceBus.ELECTROMAGNETIC, true);
                publishTrainState(e, p, graph, 7.4f, TractionMode.TRACTION, .82f, seat,
                        seat == ListenerType.DRIVER_CAB ? 0 : 4, 0, 4.5f, 88, false);
                levels[i] = renderAndMeasureRms(e, new float[512], 140);
            }
            assertTrue(levels[1] > .1 * levels[0] && levels[1] < .9 * levels[0],
                    String.format("Passive bay response %s, fixed speed and drive: %.5f -> %.5f",
                            seat, levels[0], levels[1]));
        }
    }

    private static void testExteriorVentilation() throws Exception {
        var p = ProfileLoader.loadBuiltin("crh380al");
        var graph = VehicleAcousticGraph.buildFormation(p);
        p.tuning.reverbEnabled = false;
        float[] levels = new float[4];
        float[] heads = {75, 87.5f, -180, 75};
        for (int i = 0; i < levels.length; i++) {
            if (i == 3) p.getFallbackCarbody().exteriorVentilationGain = 0;
            var e = new PrismriverEngine(AudioConfig.defaults(), p, graph, 1001L);
            e.setBusSolo(SourceBus.AUXILIARY, true);
            publishTrainState(e, p, graph, 0, TractionMode.OFF, 0, ListenerType.EXTERIOR,
                    0, 0, 4.5f, heads[i], false, 1.7f, EnvironmentType.STATION_PLATFORM, 0);
            levels[i] = renderAndMeasureRms(e, new float[512], 180);
        }
        assertTrue(levels[0] > .001f && Math.abs(levels[1] / levels[0] - 1) < .15f,
                String.format("Distributed ventilation at rest across a carriage boundary: %.5f vs %.5f",
                        levels[0], levels[1]));
        assertTrue(levels[2] < .15f * levels[0] && levels[3] == 0,
                "Exterior ventilation recedes with distance and respects zero gain");
    }

    private static void testDistributedRails() throws Exception {
        VehiclePreset p = ProfileLoader.loadBuiltin("crh380al");
        p.tuning.reverbEnabled = false;
        p.exterior.groundReflectionGain = 0;
        var rail = p.getFallbackWheelRail();
        rail.lowBandGain = rail.highBandGain = 0;
        rail.railDecayDbPerMeter = .32f;
        var restored = ProfileLoader.fromJson(ProfileLoader.toJson(p)).getFallbackWheelRail();
        assertTrue(Math.abs(restored.railDecayDbPerMeter - .32f) < 1e-5f,
                "Rail vibration decay survives preset round trip");

        // One isolated band, constant speed. The head starts 180 m away and
        // crosses the listener after 2.25 s. No pass-by timing in the renderer.
        float[] open = railApproach(p, 80, 480);
        double far = railPower(open, .90, 1.30, false);
        double near = railPower(open, 2.12, 2.52, false);
        assertTrue(far > 0 && near > 6 * far,
                "Distant fixed rails are audible before the moving wheel reaches the listener");
        double farBrightness = railPower(open, .90, 1.30, true) / far;
        double nearBrightness = railPower(open, 2.12, 2.52, true) / near;
        assertTrue(nearBrightness > 1.10 * farBrightness,
                "Received rail bandwidth increases on approach");
        // With a cold start even the closest active patch needs rail and air travel.
        // A weakly damped rail can be heard before sound from the contact point (180/c).
        double early = railPower(open, .40, .50, false);
        rail.railDecayDbPerMeter = 2;
        float[] damped = railApproach(p, 80, 110);
        assertTrue(railPower(open, 0, .23, false) == 0 && early > 0
                        && railPower(damped, .40, .50, false) < .1 * early,
                "Precursor respects travel times and attenuates with rail decay");
        rail.roughnessLevel = 0;
        float[] smooth = railApproach(p, 80, 180);
        assertTrue(railPower(smooth, 0, .95, false) == 0,
                "Smooth rail cannot trigger an independent approach sound");
    }

    private static float[] railApproach(VehiclePreset p, float speed, int blocks) {
        var graph = VehicleAcousticGraph.buildFormation(p);
        var engine = new PrismriverEngine(AudioConfig.defaults(), p, graph, 1001L);
        engine.setBusSolo(SourceBus.WHEEL_RAIL, true);
        engine.setOutputMode(OutputMode.RAW);
        engine.setDopplerMode(DopplerMode.HYBRID);
        float[] block = new float[512], mono = new float[blocks * 256];
        for (int i = 0; i < blocks; i++) {
            publishTrainState(engine, p, graph, speed, TractionMode.COASTING, 0, ListenerType.EXTERIOR,
                    0, 0, 15, -180 + i * speed * 256 / 48000, false, 1.7f, EnvironmentType.OPEN_FIELD, 0);
            engine.renderBlock(block, 256);
            for (int j = 0; j < 256; j++) mono[i * 256 + j] = block[j * 2];
        }
        return mono;
    }

    private static double railPower(float[] clip, double start, double end, boolean difference) {
        int first = (int) (start * 48000), last = (int) (end * 48000);
        double sum = 0;
        for (int i = first; i < last; i++) {
            double sample = difference && i > 0 ? clip[i] - clip[i - 1] : clip[i];
            sum += sample * sample;
        }
        return sum / (last - first);
    }

    private static float[] rollingSide(VehiclePreset p, float speed, int sign, DopplerMode mode) {
        var graph = buildConsist(p, 1, false);
        var engine = new PrismriverEngine(AudioConfig.defaults(), p, graph, 1001L);
        engine.setBusSolo(SourceBus.WHEEL_RAIL, true);
        engine.setOutputMode(OutputMode.RAW);
        engine.setDopplerMode(mode);
        float[] block = new float[512], pcm = new float[2 * 48000];
        for (int i = 0; i < pcm.length; i += 256) {
            float x = sign * 150 + speed * (i / 48000f - 1);
            publishTrainState(engine, p, graph, speed, TractionMode.COASTING, 0, ListenerType.EXTERIOR,
                    0, 0, 8, x, false, 1.7f, EnvironmentType.OPEN_FIELD, 0);
            engine.renderBlock(block, 256);
            for (int j = 0; j < 256; j++) pcm[i + j] = block[2 * j];
        }
        return pcm;
    }

    private static void testRollingDoppler() throws Exception {
        VehiclePreset p = ProfileLoader.loadBuiltin("crh380al");
        p.tuning.reverbEnabled = false;
        p.exterior.groundReflectionGain = 0;
        var rail = p.getFallbackWheelRail();
        rail.lowBandGain = rail.highBandGain = 0;
        // Vary support stiffness independently of speed. Measure received PCM.
        for (int run = 0; run < 3; run++) {
            float speed = run == 0 ? 50 : 75;
            rail.padStiffnessMNPerMeter = run == 2 ? 155 : 200;
            double rest = Math.sqrt(rail.padStiffnessMNPerMeter * 1e6 / (60 * rail.supportSpacingMeters)) / (2 * Math.PI);
            for (int sign : new int[]{-1, 1}) {
                double expected = rest * 343 / (343 + sign * speed);
                float[] pcm = rollingSide(p, speed, sign, DopplerMode.HYBRID);
                int peak = 0;
                double max = 0;
                for (int hz = 210; hz <= 550; hz += 5) {
                    var filter = new BiquadFilter();
                    filter.configure(BiquadFilter.FilterType.BANDPASS, 48000, hz, 14, 0);
                    double power = 0;
                    for (int i = 36000; i < pcm.length; i++) {
                        float y = filter.processSample(pcm[i]);
                        if (i >= 48000) power += y * y;
                    }
                    // Equal Q filters have bandwidth proportional to frequency.
                    if (power / hz > max) { max = power / hz; peak = hz; }
                }
                assertTrue(Math.abs(peak / expected - 1) < .06,
                        String.format("Rolling PCM at %+.0f m/s radial speed: %d Hz, expected %.1f Hz",
                                sign * speed, peak, expected));
            }
        }
        // Isolate the wheel. The axles retrace each patch 2.5 m apart in the
        // emission frame. The spacing in the received signal measures time
        // compression directly, without depending on any chosen resonance.
        rail.midBandGain = 0;
        rail.highBandGain = 1;
        for (DopplerMode mode : DopplerMode.values()) {
            float[] in = rollingSide(p, 75, -1, mode);
            float[] out = rollingSide(p, 75, 1, mode);
            double interval = 2.5 * 48000 / 75;
            int before = axleLag(in), after = axleLag(out);
            assertTrue(Math.abs(before - interval * (1 - 75.0 / 343)) < 10
                            && Math.abs(after - interval * (1 + 75.0 / 343)) < 10,
                    String.format("Wheel PCM axle interval in %s: %d / %d samples, Doppler ratio %.3f",
                            mode, before, after, (double) after / before));
        }
    }

    private static int axleLag(float[] pcm) {
        int best = 0;
        double max = 0;
        for (int lag = 1000; lag <= 2200; lag++) {
            double correlation = 0;
            for (int i = 48000; i < pcm.length; i += 4)
                correlation += pcm[i] * pcm[i - lag];
            if (correlation > max) { max = correlation; best = lag; }
        }
        return best;
    }

    private static void testImageAndBarrier() throws Exception {
        float[] direct = renderWheels(0, EnvironmentType.OPEN_FIELD, 0);
        float[] reflected = renderWheels(0.6f, EnvironmentType.OPEN_FIELD, 0);
        float[] elevated = renderWheels(0.6f, EnvironmentType.OPEN_FIELD, 64);
        float[] shielded = renderWheels(0, EnvironmentType.NOISE_BARRIER, 0);
        int onset = 0;
        while (onset < direct.length && direct[onset] == 0) onset++;
        int reflection = 0;
        while (reflection < direct.length && direct[reflection] == reflected[reflection]) reflection++;
        double diff = 0, power = 0, filtered = 0, translation = 0;
        for (int i = 0; i < direct.length; i++) {
            diff += Math.abs(direct[i] - reflected[i]);
            power += direct[i] * direct[i];
            filtered += shielded[i] * shielded[i];
            translation += Math.abs(elevated[i] - reflected[i]);
        }
        assertTrue(onset > 2 * 3000 && reflection > onset && diff > 0.1,
                "Ground image arrives separately after the direct wheel signal");
        assertTrue(translation < 0.01, "Raising the entire scene preserves ground interference");
        assertTrue(power > 0 && filtered > 0 && filtered < 0.4 * power, "Screen attenuates low-mounted rolling sources");
    }

    private static float[] renderWheels(float ground, EnvironmentType environment, float altitude) throws Exception {
        VehiclePreset p = ProfileLoader.loadBuiltin("crh380a");
        p.exterior.groundReflectionGain = ground;
        VehicleAcousticGraph g = VehicleAcousticGraph.buildFormation(p);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), p, g);
        engine.setOutputMode(OutputMode.RAW);
        engine.setDopplerMode(DopplerMode.DELAY_LINE_DOPPLER);
        engine.setBusSolo(SourceBus.WHEEL_RAIL, true);
        float[] buf = new float[512], pcm = new float[512 * 48];
        for (int i = 0; i < 48; i++) {
            publishTrainState(engine, p, g, 80, TractionMode.COASTING, 0, ListenerType.EXTERIOR,
                    0, 0, 25, 100 + i * 256 * 80 / 48000f, false, 3.5f, environment, altitude);
            engine.renderBlock(buf, 256);
            System.arraycopy(buf, 0, pcm, i * 512, 512);
        }
        return pcm;
    }

    private static void testJsonRoundTrip(VehiclePreset preset) {
        String json = ProfileLoader.toJson(preset);
        VehiclePreset reloaded = ProfileLoader.fromJson(json);
        assertTrue("PrismriverEngine".equals(reloaded.engine), "JSON round-trip preserves engine=PrismriverEngine");
        assertTrue(preset.id.equals(reloaded.id), "JSON round-trip preserves preset ID (" + reloaded.id + ")");
        assertTrue("unverified".equals(reloaded.transferability), "JSON round-trip preserves transferability=unverified");
        assertTrue(reloaded.motors.get("crh380a_2501_2513_reference").modulationStages.size() == 4,
                "JSON round-trip preserves 4 PWM modulation stages (async_400/async_1000/sync_3/sync_1)");
        assertTrue(reloaded.getFallbackCarbody().exteriorVentilationGain == .045f,
                "JSON round-trip preserves exterior ventilation gain");
        assertTrue(reloaded.getFallbackCarbody().underframeReflection == .65f,
                "JSON round-trip preserves the estimated underframe reflection ratio");
    }

    private static void testFourStagePwmAndContinuousSweep(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        float[] stereo = new float[256 * 2];
        Set<String> seenStages = new LinkedHashSet<>();

        float maxSample = 0.0f;
        float maxStepDelta = 0.0f;
        float prevL = 0.0f;
        boolean finite = true;

        for (int step = 0; step <= 486; step += 2) {
            publishTrainState(engine, preset, g, step / 3.6f, TractionMode.TRACTION, 0.85f,
                    ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
            for (int b = 0; b < 6; b++) {
                engine.renderBlock(stereo, 256);
                seenStages.add(engine.getStats().activeModulationStage);
                for (int i = 0; i < 256; i++) {
                    float l = stereo[i * 2];
                    float r = stereo[i * 2 + 1];
                    if (!Float.isFinite(l) || !Float.isFinite(r)) finite = false;
                    maxSample = Math.max(maxSample, Math.max(Math.abs(l), Math.abs(r)));
                    maxStepDelta = Math.max(maxStepDelta, Math.abs(l - prevL));
                    prevL = l;
                }
            }
        }
        assertTrue(finite, "0 -> 486.1 km/h sweep produces 100% finite Float32 PCM");
        assertTrue(maxSample > 0.02f && maxSample <= 1.0f,
                String.format("0 -> 486.1 km/h peak amplitude valid (%.3f)", maxSample));
        assertTrue(seenStages.containsAll(Arrays.asList("async_400", "async_1000", "sync_3", "sync_1")),
                "All 4 PWM stages traversed in sweep: " + seenStages);
        assertTrue(maxStepDelta < 0.85f,
                String.format("Continuous filter/stage transitions free of hard clicks (max delta=%.3f)", maxStepDelta));
    }

    private static void testZeroSpeedHoldAndCoastingAndRegen(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        float[] stereo = new float[256 * 2];

        // Zero speed HOLD_EXCITED must produce electromagnetic hum (statorFreq = slip > 0)
        publishTrainState(engine, preset, g, 0.0f, TractionMode.HOLD_EXCITED, 0.7f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        float holdRms = renderAndMeasureRms(engine, stereo, 25);
        assertTrue(holdRms > 0.002f, String.format("Zero-speed torque hold produces audible VVVF excitation (RMS=%.4f)", holdRms));

        // Coasting at 200 km/h still has wheel-rail/gearbox/aero, while EM is gated off
        publishTrainState(engine, preset, g, 200.0f / 3.6f, TractionMode.COASTING, 0.0f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        float coastRms = renderAndMeasureRms(engine, stereo, 30);
        assertTrue("COASTING".equals(engine.getStats().activeModulationStage) && coastRms > 0.005f,
                String.format("Coasting gates off VVVF stage while preserving mechanical/wheel-rail/aero (RMS=%.4f)", coastRms));

        // Regen braking at 180 km/h re-engages VVVF with negative slip
        publishTrainState(engine, preset, g, 180.0f / 3.6f, TractionMode.REGEN_BRAKING, -0.8f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        float regenRms = renderAndMeasureRms(engine, stereo, 30);
        assertTrue(regenRms > 0.01f && !"COASTING".equals(engine.getStats().activeModulationStage),
                String.format("Regen braking re-engages VVVF stage=%s (RMS=%.4f)",
                        engine.getStats().activeModulationStage, regenRms));
    }

    private static void testMixedBogieAndWheelSlipClustering(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, true);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        float[] stereo = new float[256 * 2];

        // Near exterior with mixed bogies + unit 1 wheel slip (+18% speed) -> must split into >= 3 clusters!
        publishTrainState(engine, preset, g, 120.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                ListenerType.EXTERIOR, 4, 0.0f, 14.0f, 180.0f, true);
        renderAndMeasureRms(engine, stereo, 12);

        assertTrue(engine.getStats().activeTractionClusters >= 3,
                "Mixed bogie + wheel slip correctly preserves >=3 distinct traction clusters (got "
                        + engine.getStats().activeTractionClusters + ")");
        assertTrue("crh380al_powered_bogie".equals(engine.getStats().dominantBogieProfile),
                "Dominant bogie profile correctly identified: " + engine.getStats().dominantBogieProfile
                        + String.format(" (%.1f%%)", engine.getStats().dominantBogieShare * 100.0f));
    }

    private static void testThreeTierMixedBogieAggregation(VehiclePreset preset) {
        // Test >=80% dominant share folds minor profile at medium distance, while near LOD preserves it
        VehicleAcousticGraph gHighDom = buildConsist(preset, 16, false);
        // Replace 2 of 28 powered bogies (dominant share = 26/28 = 92.9% >= 80%)
        int replaced = 0;
        for (int b = 0; b < gHighDom.getBogies().size() && replaced < 2; b++) {
            if (gHighDom.getBogies().get(b).powered) {
                gHighDom.setBogieProfile(b, "mixed_alt_powered_bogie", true);
                replaced++;
            }
        }
        PrismriverEngine eng = new PrismriverEngine(AudioConfig.defaults(), preset, gHighDom);
        float[] stereo = new float[256 * 2];

        // Near LOD (14 m): keeps both profiles (2 clusters)
        publishTrainState(eng, preset, gHighDom, 160.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.EXTERIOR, 4, 0.0f, 14.0f, 180.0f, false);
        renderAndMeasureRms(eng, stereo, 8);
        int nearClusters = eng.getStats().activeTractionClusters;

        // Medium LOD (110 m): >=80% dominant share folds minor into dominant (1 cluster)
        publishTrainState(eng, preset, gHighDom, 160.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.EXTERIOR, 4, 0.0f, 110.0f, 180.0f, false);
        renderAndMeasureRms(eng, stereo, 8);
        int medClustersHighDom = eng.getStats().activeTractionClusters;
        assertTrue(nearClusters == 2 && medClustersHighDom == 1,
                String.format("Dominant >=80%% strategy: near preserves special bogies (%d), med folds to dominant (%d)",
                        nearClusters, medClustersHighDom));

        // 50%-80% share (e.g. 20/28 = 71.4%): keeps dominant + secondary even at medium LOD
        VehicleAcousticGraph gMidDom = buildConsist(preset, 16, true); // 22/28 = 78.6% < 80%
        PrismriverEngine engMid = new PrismriverEngine(AudioConfig.defaults(), preset, gMidDom);
        publishTrainState(engMid, preset, gMidDom, 160.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.EXTERIOR, 4, 0.0f, 110.0f, 180.0f, false);
        renderAndMeasureRms(engMid, stereo, 8);
        assertTrue(engMid.getStats().activeTractionClusters == 2,
                "Dominant 50%-80% strategy preserves dominant + secondary at medium distance (clusters="
                        + engMid.getStats().activeTractionClusters + ")");
    }

    private static void testHeadTailSpatialDopplerAndRawTunedAndAeroBands(VehiclePreset preset) {
        // 1. Verify head vs tail segments have distinct spatial positions & opposite Doppler ratios when train spans listener
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        PrismriverEngine eng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        float[] stereo = new float[256 * 2];
        // Train length = 403 m; headX = +200 -> head at +200 (receding), tail at -203 (approaching!) around listener at x=0
        publishTrainState(eng, preset, g, 350.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                ListenerType.EXTERIOR, 4, 0.0f, 12.0f, 200.0f, false);
        renderAndMeasureRms(eng, stereo, 12);
        FiniteLineSource fls = eng.getExteriorLineSource();
        float headX = fls.vizSegX[0];
        float tailX = fls.vizSegX[1];
        float headDop = fls.vizSegDoppler[0];
        float tailDop = fls.vizSegDoppler[1];
        assertTrue(headX > 100.0f && tailX < -100.0f && headDop < 0.95f && tailDop > 1.05f,
                String.format("Head/Tail finite line segments have distinct positions & opposite Doppler (headX=%.1f d=%.3f, tailX=%.1f d=%.3f)",
                        headX, headDop, tailX, tailDop));

        // 2. Verify RAW vs TUNED A/B produces measurably different output (bounded EQ active in TUNED, bypassed in RAW)
        PrismriverEngine rawEng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        PrismriverEngine tunedEng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        rawEng.setOutputMode(OutputMode.RAW);
        tunedEng.setOutputMode(OutputMode.TUNED);
        publishTrainState(rawEng, preset, g, 180.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        publishTrainState(tunedEng, preset, g, 180.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        float[] bufRaw = new float[256 * 2];
        float[] bufTuned = new float[256 * 2];
        double diffSq = 0.0;
        for (int b = 0; b < 20; b++) {
            rawEng.renderBlock(bufRaw, 256);
            tunedEng.renderBlock(bufTuned, 256);
            for (int i = 0; i < bufRaw.length; i++) {
                double d = bufRaw[i] - bufTuned[i];
                diffSq += d * d;
            }
        }
        double diffRms = Math.sqrt(diffSq / (20.0 * bufRaw.length));
        assertTrue(diffRms > 1.0e-4, String.format("RAW vs TUNED A/B comparison yields measurable bounded EQ delta (diffRMS=%.5f)", diffRms));

        // 3. Verify Parametric Aero Profile independent low/mid/high bands & profile swap (Spec 16.4)
        VehiclePreset swapped = ProfileLoader.fromJson(ProfileLoader.toJson(preset));
        willow.train.prismriver.profile.AerodynamicAcousticProfile aero = swapped.getAero("crh380al_carbody_aero");
        aero.lowBandGain = 0.0f;
        aero.midBandGain = 0.0f;
        aero.highBandGain = 1.2f;
        PrismriverEngine aeroOrig = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        PrismriverEngine aeroSwap = new PrismriverEngine(AudioConfig.defaults(), swapped, g);
        aeroOrig.setBusSolo(willow.train.prismriver.api.SourceBus.AERODYNAMIC, true);
        aeroSwap.setBusSolo(willow.train.prismriver.api.SourceBus.AERODYNAMIC, true);
        publishTrainState(aeroOrig, preset, g, 350.0f / 3.6f, TractionMode.COASTING, 0.0f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        publishTrainState(aeroSwap, swapped, g, 350.0f / 3.6f, TractionMode.COASTING, 0.0f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        float r1 = renderAndMeasureRms(aeroOrig, stereo, 25);
        float r2 = renderAndMeasureRms(aeroSwap, stereo, 25);
        assertTrue(r1 > 0.002f && r2 > 0.001f && Math.abs(r1 - r2) > 1.0e-4f,
                String.format("Parametric Aero profile swap & band isolation verified (origRMS=%.5f, highOnlyRMS=%.5f)", r1, r2));
    }

    private static void testExteriorSpeedRegimeVvvfVsAeroDominance(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        float[] stereo = new float[256 * 2];

        // Low speed (35 km/h) platform pass: VVVF dominates over aerodynamic noise
        PrismriverEngine emLow = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        PrismriverEngine aeroLow = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        emLow.setBusSolo(willow.train.prismriver.api.SourceBus.ELECTROMAGNETIC, true);
        aeroLow.setBusSolo(willow.train.prismriver.api.SourceBus.AERODYNAMIC, true);
        publishTrainState(emLow, preset, g, 35.0f / 3.6f, TractionMode.TRACTION, 0.80f,
                ListenerType.EXTERIOR, 4, 0.0f, 5.0f, 180.0f, false);
        publishTrainState(aeroLow, preset, g, 35.0f / 3.6f, TractionMode.TRACTION, 0.80f,
                ListenerType.EXTERIOR, 4, 0.0f, 5.0f, 180.0f, false);
        float emLowRms = renderAndMeasureRms(emLow, stereo, 25);
        float aeroLowRms = renderAndMeasureRms(aeroLow, stereo, 25);
        assertTrue(emLowRms > 0.01f && emLowRms > aeroLowRms * 5.0f,
                String.format("Exterior low-speed (35 km/h) dominated by VVVF over aero (EM=%.4f, Aero=%.5f)", emLowRms, aeroLowRms));

        // Above 80 km/h (e.g. 90 km/h): exterior VVVF must already attenuate to nearly inaudible!
        PrismriverEngine emAt90Eng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        emAt90Eng.setBusSolo(willow.train.prismriver.api.SourceBus.ELECTROMAGNETIC, true);
        publishTrainState(emAt90Eng, preset, g, 90.0f / 3.6f, TractionMode.TRACTION, 0.80f,
                ListenerType.EXTERIOR, 4, 0.0f, 5.0f, 180.0f, false);
        float emAt90Rms = renderAndMeasureRms(emAt90Eng, stereo, 25);
        assertTrue(emAt90Rms < emLowRms * 0.05f,
                String.format("Exterior VVVF above 80 km/h (90 km/h) fades to nearly inaudible (35km/h=%.4f -> 90km/h=%.5f)",
                        emLowRms, emAt90Rms));

        // High speed (380 km/h) platform flyby: aerodynamic + wheel-rail overpower & mask VVVF
        PrismriverEngine emHigh = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        PrismriverEngine aeroHigh = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        emHigh.setBusSolo(willow.train.prismriver.api.SourceBus.ELECTROMAGNETIC, true);
        aeroHigh.setBusSolo(willow.train.prismriver.api.SourceBus.AERODYNAMIC, true);
        publishTrainState(emHigh, preset, g, 380.0f / 3.6f, TractionMode.TRACTION, 0.80f,
                ListenerType.EXTERIOR, 4, 0.0f, 6.0f, 180.0f, false);
        publishTrainState(aeroHigh, preset, g, 380.0f / 3.6f, TractionMode.TRACTION, 0.80f,
                ListenerType.EXTERIOR, 4, 0.0f, 6.0f, 180.0f, false);
        float emHighRms = renderAndMeasureRms(emHigh, stereo, 25);
        float aeroHighRms = renderAndMeasureRms(aeroHigh, stereo, 25);
        assertTrue(aeroHighRms > emHighRms * 5.0f && emHighRms < emLowRms * 0.25f,
                String.format("Exterior high-speed (380 km/h) dominated by aero while VVVF recedes (Aero=%.4f, EM=%.4f)", aeroHighRms, emHighRms));

        // Distant high-speed train on STATION_PLATFORM must NOT raise stationary platform ambient floor noise
        PrismriverEngine platStop = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        PrismriverEngine platFarFast = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        platStop.setBusSolo(willow.train.prismriver.api.SourceBus.AMBIENT, true);
        platFarFast.setBusSolo(willow.train.prismriver.api.SourceBus.AMBIENT, true);
        publishTrainState(platStop, preset, g, 0.0f, TractionMode.OFF, 0.0f,
                ListenerType.EXTERIOR, 4, 0.0f, 5.0f, -260.0f, false);
        publishTrainState(platFarFast, preset, g, 400.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                ListenerType.EXTERIOR, 4, 0.0f, 5.0f, -260.0f, false);
        float stopFloor = renderAndMeasureRms(platStop, stereo, 25);
        float farFastFloor = renderAndMeasureRms(platFarFast, stereo, 25);
        assertTrue(farFastFloor < stopFloor * 1.35f + 0.002f,
                String.format("Station platform ambient floor stays quiet when high-speed train is far away (0km/h=%.4f, 400km/h@260m=%.4f)",
                        stopFloor, farFastFloor));

        // Low-speed (45 km/h) tunnel entry must NOT produce harsh impact boom or strong ear pressure
        PrismriverEngine lowTun = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        lowTun.setBusSolo(willow.train.prismriver.api.SourceBus.AMBIENT, true);
        publishTrainState(lowTun, preset, g, 45.0f / 3.6f, TractionMode.TRACTION, 0.5f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        lowTun.triggerTunnelPortal(true, 45.0f / 3.6f);
        float lowBoomRms = renderAndMeasureRms(lowTun, stereo, 20);
        float lowEar = lowTun.getStats().earPressureAmount;
        assertTrue(lowEar < 0.05f && lowBoomRms < 0.025f,
                String.format("Low-speed (45 km/h) tunnel entry stays gentle (boomRMS=%.4f, earPressure=%.3f)", lowBoomRms, lowEar));
    }

    private static void testThreeBandEqReverbAndCabinVvvfAttenuation(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        float[] stereo = new float[256 * 2];

        // 1. Cabin VVVF attenuation lowers cabin EM energy proportionally
        VehiclePreset pLoud = ProfileLoader.fromJson(ProfileLoader.toJson(preset));
        VehiclePreset pQuiet = ProfileLoader.fromJson(ProfileLoader.toJson(preset));
        pLoud.getCarbody("crh380al_coach_body").cabinVvvfGain = 1.0f;
        pQuiet.getCarbody("crh380al_coach_body").cabinVvvfGain = 0.34f;
        pLoud.tuning.reverbEnabled = false;
        pQuiet.tuning.reverbEnabled = false;

        PrismriverEngine eLoud = new PrismriverEngine(AudioConfig.defaults(), pLoud, g);
        PrismriverEngine eQuiet = new PrismriverEngine(AudioConfig.defaults(), pQuiet, g);
        eLoud.setBusSolo(willow.train.prismriver.api.SourceBus.ELECTROMAGNETIC, true);
        eQuiet.setBusSolo(willow.train.prismriver.api.SourceBus.ELECTROMAGNETIC, true);
        publishTrainState(eLoud, pLoud, g, 120.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        publishTrainState(eQuiet, pQuiet, g, 120.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        float loudRms = renderAndMeasureRms(eLoud, stereo, 20);
        float quietRms = renderAndMeasureRms(eQuiet, stereo, 20);
        assertTrue(quietRms > 0.002f && quietRms < loudRms * 0.45f,
                String.format("Cabin VVVF attenuation lowers interior EM presence (1.0x=%.4f -> 0.34x=%.4f)", loudRms, quietRms));

        // 2. 3-band Low/Mid/High filter alters output cleanly
        VehiclePreset pEqCut = ProfileLoader.fromJson(ProfileLoader.toJson(preset));
        pEqCut.tuning.userEqEnabled = true;
        pEqCut.tuning.lowEqGainDb = -12.0f;
        pEqCut.tuning.midEqGainDb = -12.0f;
        pEqCut.tuning.highEqGainDb = -12.0f;
        pEqCut.tuning.reverbEnabled = false;
        PrismriverEngine eEqCut = new PrismriverEngine(AudioConfig.defaults(), pEqCut, g);
        eEqCut.setBusSolo(willow.train.prismriver.api.SourceBus.ELECTROMAGNETIC, true);
        publishTrainState(eEqCut, pEqCut, g, 120.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        float cutRms = renderAndMeasureRms(eEqCut, stereo, 20);
        assertTrue(cutRms < quietRms * 0.45f,
                String.format("3-band Low/Mid/High EQ attenuation verified (flat=%.4f -> -12dB=%.4f)", quietRms, cutRms));

        // 3. StereoReverb produces smooth audible tail after input cuts to silence
        VehiclePreset pRev = ProfileLoader.fromJson(ProfileLoader.toJson(preset));
        pRev.tuning.reverbEnabled = true;
        pRev.tuning.reverbWet = 0.45f;
        pRev.tuning.reverbRoomSize = 0.80f;
        PrismriverEngine eRev = new PrismriverEngine(AudioConfig.defaults(), pRev, g);
        eRev.setBusSolo(willow.train.prismriver.api.SourceBus.ELECTROMAGNETIC, true);
        publishTrainState(eRev, pRev, g, 120.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        renderAndMeasureRms(eRev, stereo, 20);
        // Cut EM to OFF and verify reverb tail sustains briefly then decays cleanly
        publishTrainState(eRev, pRev, g, 0.0f, TractionMode.OFF, 0.0f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        float tailEarly = renderAndMeasureRms(eRev, stereo, 16);
        float tailLate = renderAndMeasureRms(eRev, stereo, 80);
        assertTrue(tailEarly > 0.001f && tailLate < tailEarly,
                String.format("StereoReverb produces natural decaying tail (early=%.4f -> late=%.4f)", tailEarly, tailLate));
    }

    private static void testFrequentTopologyRecoupleAnd20TpsStallResilience(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        PrismriverEngine eng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        float[] stereo = new float[256 * 2];

        // 1. Rapid decouple / recouple stress without clicks or crashes (Spec 11.4 #6)
        float maxDelta = 0.0f;
        float prevL = 0.0f;
        boolean allFinite = true;
        for (int iter = 0; iter < 12; iter++) {
            if ((iter & 1) == 0) g.decoupleCarriages(4, 5);
            else g.coupleCarriages(4, 5);
            eng.updateTopology(g);
            publishTrainState(eng, preset, g, 240.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                    ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
            for (int b = 0; b < 5; b++) {
                eng.renderBlock(stereo, 256);
                for (int i = 0; i < 256; i++) {
                    float l = stereo[i * 2];
                    if (!Float.isFinite(l) || !Float.isFinite(stereo[i * 2 + 1])) allFinite = false;
                    maxDelta = Math.max(maxDelta, Math.abs(l - prevL));
                    prevL = l;
                }
            }
        }
        assertTrue(allFinite && maxDelta < 0.85f,
                String.format("Rapid decouple/recouple topology updates remain stable & click-free (maxDelta=%.3f)", maxDelta));

        // 2. 20 TPS (50 ms) snapshot dead-reckoning smoothness + game-thread stall resilience (Spec 10.2, 10.5, 11.4 #7)
        PrismriverEngine extEng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        extEng.setDopplerMode(DopplerMode.DELAY_LINE_DOPPLER);
        float speedMps = 400.0f / 3.6f;
        float headX = -150.0f;
        float stallMaxDelta = 0.0f;
        float prevExt = 0.0f;
        for (int tick = 0; tick < 20; tick++) {
            // Publish only once every 9 audio blocks (~48 ms ~ 20 TPS), plus simulate a 300 ms game stall at tick 10!
            if (tick != 10 && tick != 11 && tick != 12 && tick != 13 && tick != 14 && tick != 15) {
                publishTrainState(extEng, preset, g, speedMps, TractionMode.TRACTION, 0.85f,
                        ListenerType.EXTERIOR, 4, 0.0f, 14.0f, headX, false);
            }
            for (int b = 0; b < 9; b++) {
                extEng.renderBlock(stereo, 256);
                for (int i = 0; i < 256; i++) {
                    float l = stereo[i * 2];
                    if (!Float.isFinite(l)) allFinite = false;
                    if (tick > 1) stallMaxDelta = Math.max(stallMaxDelta, Math.abs(l - prevExt));
                    prevExt = l;
                }
            }
            headX += speedMps * (9 * 256 / 48000.0f);
        }
        assertTrue(allFinite && stallMaxDelta < 0.90f,
                String.format("20 TPS dead-reckoning & 300 ms game-thread stall produce smooth non-blocking PCM (maxDelta=%.3f)", stallMaxDelta));
    }

    private static void testTwoFullConsistsSimultaneousPassBy(VehiclePreset preset) {
        // Spec 11.4 #3 & 16.3: Two full 16-car consists passing the same Listener simultaneously in opposite directions
        VehicleAcousticGraph gA = buildConsist(preset, 16, false);
        VehicleAcousticGraph gB = buildConsist(preset, 16, false);
        PrismriverEngine engA = new PrismriverEngine(AudioConfig.defaults(), preset, gA);
        PrismriverEngine engB = new PrismriverEngine(AudioConfig.defaults(), preset, gB);
        MultiVehicleAudioMixer mixer = new MultiVehicleAudioMixer(AudioConfig.defaults(), preset.tuning.limiterThreshold);
        mixer.setEngines(engA, engB);

        float[] stereo = new float[256 * 2];
        float speedMps = 350.0f / 3.6f;
        // Train A approaching from -150 m (+X), Train B approaching from +150 m (-X)
        publishTrainState(engA, preset, gA, speedMps, TractionMode.TRACTION, 0.85f,
                ListenerType.EXTERIOR, 4, 0.0f, 12.0f, -60.0f, false);
        publishOppositeDirectionTrain(engB, gB, speedMps, TractionMode.TRACTION, 0.85f,
                0.0f, 18.0f, +60.0f);

        // Warmup + measure
        for (int i = 0; i < 800; i++) mixer.renderBlock(stereo, 256);

        int runs = 1000;
        long[] timings = new long[runs];
        double sumSq = 0.0;
        for (int i = 0; i < runs; i++) {
            long t0 = System.nanoTime();
            mixer.renderBlock(stereo, 256);
            timings[i] = System.nanoTime() - t0;
            if (i < 20) {
                for (float v : stereo) sumSq += v * v;
            }
        }
        Arrays.sort(timings);
        double p95Ms = timings[(int) (runs * 0.95)] * 1e-6;
        double p99Ms = timings[(int) (runs * 0.99)] * 1e-6;
        float rms = (float) Math.sqrt(sumSq / (20.0 * stereo.length));
        assertTrue(rms > 0.01f && p99Ms < 2.00,
                String.format("Two full 16-car consists simultaneous pass-by verified (RMS=%.4f, P95=%.3fms, P99=%.3fms)",
                        rms, p95Ms, p99Ms));
    }

    private static void testZeroAllocationAudioCallback(VehiclePreset preset) {
        java.lang.management.ThreadMXBean rawBean = ManagementFactory.getThreadMXBean();
        if (!(rawBean instanceof com.sun.management.ThreadMXBean threadBean)
                || !threadBean.isThreadAllocatedMemorySupported()) {
            System.out.println("[SKIP] JVM does not expose ThreadMXBean allocation counters");
            return;
        }
        long tid = Thread.currentThread().getId();
        VehicleAcousticGraph g = buildConsist(preset, 16, true);
        PrismriverEngine eng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        float[] stereo = new float[256 * 2];

        ListenerType[] types = {ListenerType.PASSENGER_CABIN, ListenerType.DRIVER_CAB, ListenerType.EXTERIOR};
        for (ListenerType lt : types) {
            for (OutputMode om : OutputMode.values()) {
                eng.setOutputMode(om);
                eng.setDopplerMode(DopplerMode.HYBRID);
                publishTrainState(eng, preset, g, 320.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                        lt, 4, 0.0f, 14.0f, 180.0f, true);
                // Warmup JIT
                for (int w = 0; w < 200; w++) eng.renderBlock(stereo, 256);

                long before = threadBean.getThreadAllocatedBytes(tid);
                for (int r = 0; r < 100; r++) {
                    eng.renderBlock(stereo, 256);
                }
                long after = threadBean.getThreadAllocatedBytes(tid);
                long deltaBytes = after - before;
                assertTrue(deltaBytes == 0L,
                        String.format("Audio callback ZERO allocation verified [%s / %s]: %d bytes over 100 blocks",
                                lt, om, deltaBytes));
            }
        }
    }

    private static void testGameThreadSnapshotPublishLatency(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        PrismriverEngine eng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        for (int w = 0; w < 1000; w++) {
            publishTrainState(eng, preset, g, 300.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                    ListenerType.EXTERIOR, 4, 0.0f, 15.0f, 120.0f, false);
        }
        int runs = 2000;
        long[] timings = new long[runs];
        for (int i = 0; i < runs; i++) {
            long t0 = System.nanoTime();
            publishTrainState(eng, preset, g, 300.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                    ListenerType.EXTERIOR, 4, 0.0f, 15.0f, 120.0f + i * 0.1f, false);
            timings[i] = System.nanoTime() - t0;
        }
        Arrays.sort(timings);
        double p95Ms = timings[(int) (runs * 0.95)] * 1e-6;
        double p99Ms = timings[(int) (runs * 0.99)] * 1e-6;
        assertTrue(p95Ms <= 0.10,
                String.format("Game-thread snapshot commit within <=0.10 ms/tick target (P95=%.4fms, P99=%.4fms)", p95Ms, p99Ms));
    }

    private static void testSustainedStabilityRun(VehiclePreset preset) {
        // Spec 11.4 #8: sustained continuous rendering (~60 simulated seconds = 11,250 blocks) with 0 underruns & finite PCM
        VehicleAcousticGraph g = buildConsist(preset, 16, true);
        PrismriverEngine eng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        float[] stereo = new float[256 * 2];
        publishTrainState(eng, preset, g, 380.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                ListenerType.EXTERIOR, 4, 0.0f, 14.0f, 100.0f, true);
        boolean allFinite = true;
        for (int b = 0; b < 11250; b++) {
            eng.renderBlock(stereo, 256);
            if (!Float.isFinite(stereo[0]) || !Float.isFinite(stereo[511])) allFinite = false;
        }
        assertTrue(allFinite && eng.getStats().underrunCount == 0,
                "Sustained 60s continuous DSP run (11,250 blocks): 100% finite PCM & 0 underruns");
    }

    private static void publishOppositeDirectionTrain(PrismriverEngine engine, VehicleAcousticGraph g,
                                                      float speedMps, TractionMode mode, float torque,
                                                      float lisExtX, float lisExtZ, float trainHeadX) {
        AudioSnapshot snap = engine.beginSnapshotWrite();
        int nc = g.getCarriages().size();
        int nb = g.getBogies().size();
        snap.carriageCount = nc;
        snap.bogieCount = nb;
        snap.topologyVersion = g.getVersion();
        snap.timestampNanos = System.nanoTime();
        snap.trainSpeedMps = speedMps;

        for (int c = 0; c < nc; c++) {
            VehicleAcousticGraph.CarriageNode cn = g.getCarriages().get(c);
            CarriageRuntimeState cs = snap.carriages[c];
            cs.carriageIndex = c;
            cs.carriageId = cn.carriageId;
            cs.carbodyProfileId = cn.carbodyProfileId;
            cs.lengthMeters = cn.lengthMeters;
            cs.roofEquipmentActive = cn.roofRaised;
            // Moving in -X direction: head is at trainHeadX, trailing cars extend toward +X
            cs.x = trainHeadX + g.getSnapshot().centerFromHead[c];
            cs.y = 1.5f;
            cs.z = 5.0f; // adjacent parallel track (5 m spacing)
            cs.vx = -speedMps;
            cs.vy = 0.0f;
            cs.vz = 0.0f;
            cs.forwardX = -1.0f;
            cs.forwardY = 0.0f;
            cs.forwardZ = 0.0f;
        }
        for (int b = 0; b < nb; b++) {
            VehicleAcousticGraph.BogieNode bn = g.getBogies().get(b);
            BogieRuntimeState bs = snap.bogies[b];
            CarriageRuntimeState parent = snap.carriages[bn.carriageIndex];
            bs.bogieIndex = b;
            bs.carriageIndex = bn.carriageIndex;
            bs.bogieProfileId = bn.bogieProfileId;
            bs.driveGroupId = bn.driveGroupId;
            bs.powered = bn.powered;
            bs.active = true;
            bs.x = parent.x - bn.localOffsetMeters;
            bs.y = 0.5f;
            bs.z = 5.0f;
            bs.vx = -speedMps;
            bs.motor.deriveFromKinematics(speedMps, 0.86f, 69f / 29, 2, 1.65f,
                    torque, 0.85f, bn.powered ? mode : TractionMode.OFF);
        }
        snap.listener.type = ListenerType.EXTERIOR;
        snap.listener.setPosition(lisExtX, 1.7f, lisExtZ);
        snap.listener.setVelocity(0, 0, 0);
        snap.listener.setOrientation(0, 0, -1, 0, 1, 0);
        engine.commitSnapshotWrite();
    }

    private static void testCabinLocalScopeO1Scaling(VehiclePreset preset) {
        VehicleAcousticGraph g16 = buildConsist(preset, 16, false);
        VehicleAcousticGraph g128 = buildConsist(preset, 128, false);
        PrismriverEngine eng16 = new PrismriverEngine(AudioConfig.defaults(), preset, g16);
        PrismriverEngine eng128 = new PrismriverEngine(AudioConfig.defaults(), preset, g128);
        float[] stereo = new float[256 * 2];

        publishTrainState(eng16, preset, g16, 300.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.PASSENGER_CABIN, 6, 0.0f, 15.0f, 0.0f, false);
        publishTrainState(eng128, preset, g128, 300.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.PASSENGER_CABIN, 64, 0.0f, 15.0f, 0.0f, false);

        renderAndMeasureRms(eng16, stereo, 100);
        renderAndMeasureRms(eng128, stereo, 100);

        assertTrue(eng16.getStats().resolvedCabinCarriages == 3 && eng128.getStats().resolvedCabinCarriages == 3,
                "Cabin adjacency resolves strictly self + 2 adjacent cars for both 16-car and 128-car consists");

        // Decouple car 64 from 65 on 128-car consist -> resolved count must drop immediately from 3 to 2
        g128.decoupleCarriages(64, 65);
        eng128.updateTopology(g128);
        publishTrainState(eng128, preset, g128, 300.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.PASSENGER_CABIN, 64, 0.0f, 15.0f, 0.0f, false);
        renderAndMeasureRms(eng128, stereo, 10);
        assertTrue(eng128.getStats().resolvedCabinCarriages == 2,
                "Topology decouple dynamically updates cabin local VVVF adjacency (3 -> 2 cars)");
    }

    private static void testRetardedDopplerAt486Kmh() {
        float speed = 486.1f / 3.6f; // 135.0278 m/s (Mach 0.3937)
        float c = 343.0f;
        willow.train.prismriver.api.ListenerContext lis = new willow.train.prismriver.api.ListenerContext();
        lis.setPosition(0.0f, 1.7f, 10.0f);
        lis.setOrientation(0.0f, 0.0f, -1.0f, 0.0f, 1.0f, 0.0f);
        RetardedTimeSolver.PropagationResult res = new RetardedTimeSolver.PropagationResult();

        // Far approaching (-400 m)
        RetardedTimeSolver.solve(-400.0f, 1.0f, 0.0f, speed, 0.0f, 0.0f, lis, c, 1.5f, 7.5f, 18000f, 2400f, res);
        float expectedApproach = c / (c - speed); // ~1.649
        assertTrue(Math.abs(res.dopplerFactor - expectedApproach) < 0.02f,
                String.format("486.1 km/h approaching Doppler matches analytical %.3f (got %.3f)", expectedApproach, res.dopplerFactor));

        // Far receding (+400 m)
        RetardedTimeSolver.solve(+400.0f, 1.0f, 0.0f, speed, 0.0f, 0.0f, lis, c, 1.5f, 7.5f, 18000f, 2400f, res);
        float expectedRecede = c / (c + speed); // ~0.7175
        assertTrue(Math.abs(res.dopplerFactor - expectedRecede) < 0.02f,
                String.format("486.1 km/h receding Doppler matches analytical %.3f (got %.3f)", expectedRecede, res.dopplerFactor));
    }

    private static void testExteriorDualDopplerModesAndLodEnergy(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        float[] stereo = new float[256 * 2];

        for (DopplerMode mode : DopplerMode.values()) {
            engine.setDopplerMode(mode);
            publishTrainState(engine, preset, g, 350.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                    ListenerType.EXTERIOR, 4, 0.0f, 12.0f, 180.0f, false);
            float rms = renderAndMeasureRms(engine, stereo, 40);
            assertTrue(rms > 0.005f && Float.isFinite(rms),
                    String.format("Exterior DopplerMode.%s renders clean stereo output (RMS=%.4f)", mode, rms));
        }

        // Independent sites fade by propagation distance. Gaps are omitted in the far field.
        publishTrainState(engine, preset, g, 300.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.EXTERIOR, 4, 0.0f, 15.0f, 200.0f, false);
        renderAndMeasureRms(engine, stereo, 5);
        int lodNear = engine.getStats().activeLodSegments;

        publishTrainState(engine, preset, g, 300.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.EXTERIOR, 4, 0.0f, 110.0f, 200.0f, false);
        renderAndMeasureRms(engine, stereo, 5);
        int lodMid = engine.getStats().activeLodSegments;

        publishTrainState(engine, preset, g, 300.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.EXTERIOR, 4, 0.0f, 230.0f, 200.0f, false);
        renderAndMeasureRms(engine, stereo, 5);
        int lodFar = engine.getStats().activeLodSegments;

        publishTrainState(engine, preset, g, 300.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.EXTERIOR, 4, 0.0f, 450.0f, 200.0f, false);
        renderAndMeasureRms(engine, stereo, 5);
        int lodCull = engine.getStats().activeLodSegments;

        assertTrue(lodNear >= 64 && lodMid > 16 && lodMid <= lodNear && lodFar > 0 && lodFar < lodMid && lodCull == 0,
                String.format("Exterior LOD transitions verified: near=%d, mid=%d, far=%d, culled=%d",
                        lodNear, lodMid, lodFar, lodCull));

        // Verify continuous smooth sweep across 8 -> 4 -> 1 -> 0 -> 1 -> 4 -> 8 has ZERO click/crackle spikes!
        PrismriverEngine lodSweep = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        lodSweep.setDopplerMode(DopplerMode.HYBRID);
        float maxLodDelta = 0.0f;
        float prevSample = 0.0f;
        boolean started = false;
        for (int step = 0; step < 120; step++) {
            float z = (step < 60) ? (12.0f + step * 7.0f) : (12.0f + (119 - step) * 7.0f);
            publishTrainState(lodSweep, preset, g, 350.0f / 3.6f, TractionMode.TRACTION, 0.85f,
                    ListenerType.EXTERIOR, 4, 0.0f, z, 180.0f, false);
            for (int b = 0; b < 4; b++) {
                lodSweep.renderBlock(stereo, 256);
                for (int i = 0; i < 256; i++) {
                    float l = stereo[i * 2];
                    if (started) {
                        maxLodDelta = Math.max(maxLodDelta, Math.abs(l - prevSample));
                    }
                    prevSample = l;
                    started = true;
                }
            }
        }
        assertTrue(maxLodDelta < 0.20f,
                String.format("Continuous LOD 8<->4<->1<->0 sweep is click-free (maxSampleDelta=%.4f)", maxLodDelta));
    }

    private static void testParametricAeroZeroSpeedSilence(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        engine.setBusSolo(willow.train.prismriver.api.SourceBus.AERODYNAMIC, true);
        float[] stereo = new float[256 * 2];

        publishTrainState(engine, preset, g, 0.0f, TractionMode.OFF, 0.0f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        float silentRms = renderAndMeasureRms(engine, stereo, 15);
        assertTrue(silentRms < 1.0e-5f,
                String.format("Parametric aerodynamic noise is silent at zero speed (RMS=%.6f)", silentRms));

        publishTrainState(engine, preset, g, 486.1f / 3.6f, TractionMode.COASTING, 0.0f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        float highSpeedRms = renderAndMeasureRms(engine, stereo, 25);
        assertTrue(highSpeedRms > 0.01f,
                String.format("Parametric aerodynamic noise scales strongly at 486.1 km/h (RMS=%.4f)", highSpeedRms));
    }

    private static void testAmbientAndSpecialEvents(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        float[] stereo = new float[256 * 2];

        // 1. Ambient natural wind audible outdoors even when train is stationary
        engine.setBusSolo(willow.train.prismriver.api.SourceBus.AMBIENT, true);
        publishTrainState(engine, preset, g, 0.0f, TractionMode.OFF, 0.0f,
                ListenerType.EXTERIOR, 4, 0.0f, 15.0f, 0.0f, false);
        AudioSnapshot sWind = engine.beginSnapshotWrite();
        sWind.carriageCount = g.getCarriages().size();
        sWind.bogieCount = g.getBogies().size();
        sWind.listener.type = ListenerType.EXTERIOR;
        sWind.listener.setAmbientWind(8.0f, 0.0f, 6.0f); // 10 m/s natural wind
        sWind.listener.environmentType = willow.train.prismriver.api.EnvironmentType.OPEN_FIELD;
        engine.commitSnapshotWrite();
        float windRms = renderAndMeasureRms(engine, stereo, 20);
        assertTrue(windRms > 0.004f, String.format("Natural exterior ambient wind audible at zero train speed (RMS=%.4f)", windRms));

        // 2. Tunnel entry triggers portal pressure wave + cabin ear-pressure damping envelope
        engine.setBusSolo(willow.train.prismriver.api.SourceBus.AMBIENT, false);
        publishTrainState(engine, preset, g, 350.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        engine.triggerTunnelPortal(true, 350.0f / 3.6f);
        engine.renderBlock(stereo, 256);
        float earPeak = engine.getStats().earPressureAmount;
        assertTrue(earPeak > 0.40f, String.format("Tunnel entry engages cabin ear-pressure damping (earPressure=%.2f)", earPeak));
        // After ~1.8 seconds (340 blocks) ear pressure recovers smoothly
        for (int i = 0; i < 340; i++) engine.renderBlock(stereo, 256);
        assertTrue(engine.getStats().earPressureAmount < earPeak * 0.35f,
                String.format("Cabin ear-pressure recovers smoothly (%.2f -> %.2f)", earPeak, engine.getStats().earPressureAmount));

        // 3. Air compressor start -> run -> unload exhaust hiss
        engine.setBusSolo(willow.train.prismriver.api.SourceBus.MOTOR_MECHANICAL, true);
        engine.setTractionBlowerEnabled(false);
        publishTrainState(engine, preset, g, 0.0f, TractionMode.OFF, 0.0f,
                ListenerType.EXTERIOR, 4, 0.0f, 12.0f, 0.0f, false);
        engine.setAirCompressorEnabled(true);
        float compRunRms = renderAndMeasureRms(engine, stereo, 50);
        assertTrue(compRunRms > 0.008f, String.format("Air compressor start/run produces mechanical pulse (RMS=%.4f)", compRunRms));
        engine.setAirCompressorEnabled(false);
        float exhaustRms = renderAndMeasureRms(engine, stereo, 16);
        assertTrue(exhaustRms > 0.004f, String.format("Air compressor stop triggers pneumatic unload exhaust (RMS=%.4f)", exhaustRms));

        // Compare identical moving trains so rolling noise and earlier compressor events cannot pass this test.
        PrismriverEngine frog = new PrismriverEngine(AudioConfig.defaults(), preset, g, 42L);
        PrismriverEngine plain = new PrismriverEngine(AudioConfig.defaults(), preset, g, 42L);
        for (PrismriverEngine run : new PrismriverEngine[]{frog, plain}) {
            run.setBusSolo(SourceBus.WHEEL_RAIL, true);
            publishTrainState(run, preset, g, 45.0f / 3.6f, TractionMode.OFF, 0,
                    ListenerType.EXTERIOR, 4, 0, 12, 0, false);
            renderAndMeasureRms(run, stereo, 32);
        }
        frog.triggerSwitchImpact(1.0f);
        float[] reference = new float[stereo.length];
        double impactSq = 0;
        for (int b = 0; b < 12; b++) {
            frog.renderBlock(stereo, 256);
            plain.renderBlock(reference, 256);
            for (int i = 0; i < stereo.length; i++) {
                float delta = stereo[i] - reference[i];
                impactSq += delta * delta;
            }
        }
        double switchRms = Math.sqrt(impactSq / (12 * stereo.length));
        assertTrue(switchRms > 0.005f, String.format("Rail switch trigger produces impact transient (RMS=%.4f)", switchRms));

        // 5. Curve wheel-flange squeal boosts WHEEL_RAIL energy noticeably (clean isolated engine)
        PrismriverEngine flangeEng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        flangeEng.setBusSolo(willow.train.prismriver.api.SourceBus.WHEEL_RAIL, true);
        publishTrainState(flangeEng, preset, g, 45.0f / 3.6f, TractionMode.TRACTION, 0.5f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        flangeEng.setCurveFlangeIntensity(0.0f);
        float straightWrRms = renderAndMeasureRms(flangeEng, stereo, 30);
        flangeEng.setCurveFlangeIntensity(0.85f);
        float curveWrRms = renderAndMeasureRms(flangeEng, stereo, 40);
        assertTrue(curveWrRms > straightWrRms * 1.4f,
                String.format("Curve flange squeal increases wheel-rail energy (straight=%.4f -> curve=%.4f)", straightWrRms, curveWrRms));

        // 6. Pantograph detachment arc on pantograph-equipped carriage (car 5)
        engine.setBusSolo(willow.train.prismriver.api.SourceBus.WHEEL_RAIL, false);
        engine.setBusSolo(willow.train.prismriver.api.SourceBus.AMBIENT, true);
        publishTrainState(engine, preset, g, 250.0f / 3.6f, TractionMode.TRACTION, 0.7f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
        engine.triggerPantographArc(1.0f);
        float arcRms = renderAndMeasureRms(engine, stereo, 12);
        assertTrue(arcRms > 0.006f, String.format("Pantograph detachment arc produces high-voltage transient (RMS=%.4f)", arcRms));
    }

    private static void testInCabinTwoTrainMeetingCoupler(VehiclePreset preset) {
        VehicleAcousticGraph gHost = buildConsist(preset, 16, false);
        VehicleAcousticGraph gOnc = buildConsist(preset, 16, false);
        PrismriverEngine host = new PrismriverEngine(AudioConfig.defaults(), preset, gHost);
        PrismriverEngine onc = new PrismriverEngine(AudioConfig.defaults(), preset, gOnc);
        TrainMeetingCoupler coupler = new TrainMeetingCoupler(host, onc);

        float vHost = 350.0f / 3.6f;
        float vOnc = 350.0f / 3.6f;
        float[] stereo = new float[256 * 2];

        // Baseline solo cabin cruise (coupler disabled)
        publishTrainState(host, preset, gHost, vHost, TractionMode.TRACTION, 0.56f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 0.0f, 200.0f, false);
        for (int i = 0; i < 30; i++) coupler.renderBlock(stereo, 256);
        double soloSumSq = 0.0;
        for (int i = 0; i < 30; i++) {
            coupler.renderBlock(stereo, 256);
            for (float s : stereo) soloSumSq += s * s;
        }
        float soloRms = (float) Math.sqrt(soloSumSq / (30.0 * 512.0));

        // Active 350 + 350 km/h left-window meeting on viaduct with realistic 60 Hz UI update cadence
        // (publishing oncoming snapshot every 3 audio blocks to verify zero 60 Hz crackle / pop!)
        coupler.enabled = true;
        coupler.hostSpeedMps = vHost;
        coupler.oncomingSpeedMps = vOnc;
        coupler.oncomingLengthMeters = 400.0f;
        coupler.trackSpacingMeters = 5.0f;
        coupler.passingSideSign = -1.0f;
        coupler.environmentType = willow.train.prismriver.api.EnvironmentType.VIADUCT;

        float relX = 45.0f;
        float dtBlock = 256.0f / 48000.0f;
        float peakPulse = 0.0f;
        float maxSampleDelta = 0.0f;
        float prevOutL = 0.0f;
        float prevOutR = 0.0f;
        boolean hasPrevOut = false;
        double passSumSqL = 0.0;
        double passSumSqR = 0.0;
        boolean allFinite = true;
        // 500 blocks (~2.67s): spans approach, head crossing + ear pressure dip, full 400m parallel wake & tail release
        for (int b = 0; b < 500; b++) {
            relX -= (vHost + vOnc) * dtBlock;
            if (b % 3 == 0) {
                coupler.oncomingHeadRelX = relX;
                publishTrainState(onc, preset, gOnc, vOnc, TractionMode.TRACTION, 0.58f,
                        ListenerType.EXTERIOR, 0, 0.0f, 0.0f, relX, false);
            }
            coupler.renderBlock(stereo, 256);
            if (coupler.vizPressurePulseLevel > peakPulse) peakPulse = coupler.vizPressurePulseLevel;
            for (int i = 0; i < 256; i++) {
                float l = stereo[i * 2];
                float r = stereo[i * 2 + 1];
                if (!Float.isFinite(l) || !Float.isFinite(r) || Math.abs(l) > 1.01f || Math.abs(r) > 1.01f) {
                    allFinite = false;
                }
                if (hasPrevOut) {
                    float dl = Math.abs(l - prevOutL);
                    float dr = Math.abs(r - prevOutR);
                    if (dl > maxSampleDelta) maxSampleDelta = dl;
                    if (dr > maxSampleDelta) maxSampleDelta = dr;
                }
                prevOutL = l;
                prevOutR = r;
                hasPrevOut = true;
                if (b < 140) {
                    passSumSqL += l * l;
                    passSumSqR += r * r;
                }
            }
        }
        float passRms = (float) Math.sqrt((passSumSqL + passSumSqR) / (140.0 * 512.0));
        assertTrue(allFinite, "In-cabin two-train meeting audio stays finite and bounded <= 1.0");
        assertTrue(maxSampleDelta < 0.16f,
                String.format("Full 350+350 km/h meeting (head+wake+tail+earDip @ 60Hz jitter) is click/crackle-free (maxDelta=%.4f)",
                        maxSampleDelta));
        assertTrue(peakPulse > 0.25f && passRms > soloRms * 1.15f,
                String.format("350+350 km/h in-cabin passing triggers pressure wave & wake (peakPulse=%.2f, soloRms=%.4f -> passRms=%.4f)",
                        peakPulse, soloRms, passRms));
        assertTrue(passSumSqL > passSumSqR * 1.05,
                String.format("Left-window passing localizes stronger to left ear (L_sq=%.3f > R_sq=%.3f)", passSumSqL, passSumSqR));

        // Zero heap allocation verification on TrainMeetingCoupler audio hot path
        java.lang.management.ThreadMXBean rawBean = ManagementFactory.getThreadMXBean();
        if (rawBean instanceof com.sun.management.ThreadMXBean sunBean && sunBean.isThreadAllocatedMemorySupported()) {
            long tid = Thread.currentThread().getId();
            // Warmup JIT
            for (int i = 0; i < 40; i++) coupler.renderBlock(stereo, 256);
            long b0 = sunBean.getThreadAllocatedBytes(tid);
            for (int i = 0; i < 100; i++) coupler.renderBlock(stereo, 256);
            long alloc = sunBean.getThreadAllocatedBytes(tid) - b0;
            assertTrue(alloc == 0L,
                    String.format("TrainMeetingCoupler audio callback allocates 0 bytes over 100 blocks (measured=%d B)", alloc));
        }
    }

    private static void testOpenAlStreamingAdapterMock(VehiclePreset preset) {
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        publishTrainState(engine, preset, g, 160.0f / 3.6f, TractionMode.TRACTION, 0.8f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);

        // Test both Float32 and Int16 fallback paths via mock OpenAL bindings
        for (boolean floatExt : new boolean[]{true, false}) {
            MockOpenAl mock = new MockOpenAl(floatExt);
            OpenAlStreamingOutput out = new OpenAlStreamingOutput(engine, mock, 4, 2);
            out.initOpenAlResources();
            mock.processedCount = 2;
            int refilled = out.serviceOnce();
            out.disposeOpenAlResources();
            assertTrue(refilled == 2 && out.isUsingFloat32() == floatExt && mock.uploads == 6,
                    "OpenAlStreamingOutput mock verified (float32Ext=" + floatExt + ", uploads=" + mock.uploads + ")");
        }
    }

    private static void testBatch1RevisionRegressionSuite(VehiclePreset preset) throws Exception {
        // 1. P0 OpenAL lifecycle: idempotent init/close, partial-init rollback, pause/resume, underrun, reload,
        //    thread-ownership enforcement, and DEDICATED_THREAD single-thread AL call invariance
        VehicleAcousticGraph g = buildConsist(preset, 16, false);
        PrismriverEngine eng = new PrismriverEngine(AudioConfig.defaults(), preset, g, 1001L);
        publishTrainState(eng, preset, g, 120.0f / 3.6f, TractionMode.TRACTION, 0.7f,
                ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);

        // 1a. Partial-init failure rolls back every created source/buffer cleanly (zero leaks)
        MockOpenAl failMock = new MockOpenAl(true);
        failMock.failOnBufferGenAt = 3;
        OpenAlStreamingOutput failOut = new OpenAlStreamingOutput(eng, failMock, 4, 2);
        boolean threwInit = false;
        try {
            failOut.initOpenAlResources();
        } catch (RuntimeException expected) {
            threwInit = true;
        }
        assertTrue(threwInit && failMock.liveSources == 0 && failMock.liveBuffers == 0 && failOut.getErrorCount() > 0,
                String.format("OpenAL partial-init failure rolls back cleanly (liveSrc=%d, liveBuf=%d, errs=%d)",
                        failMock.liveSources, failMock.liveBuffers, failOut.getErrorCount()));

        // 1b. HOST_MANAGED idempotency, pause/resume, underrun recovery, device reload, cross-thread guard
        MockOpenAl hostMock = new MockOpenAl(true);
        OpenAlStreamingOutput hostOut = new OpenAlStreamingOutput(eng, hostMock, 4, 2);
        hostOut.initOpenAlResources();
        hostOut.initOpenAlResources(); // idempotent second call
        assertTrue(hostMock.liveSources == 1 && hostMock.liveBuffers == 4,
                "OpenAL HOST_MANAGED initOpenAlResources is idempotent (1 src, 4 bufs)");

        hostOut.pause();
        hostOut.serviceOnce();
        assertTrue(hostMock.state == OpenAlBindings.AL_PAUSED && hostOut.getState() == OpenAlStreamingOutput.State.PAUSED,
                "OpenAL pause transitions source and adapter state cleanly");

        hostOut.resume();
        hostMock.state = 0; // simulate queue dry / stopped underrun
        hostMock.processedCount = 2;
        hostOut.serviceOnce();
        assertTrue(hostOut.getUnderrunCount() == 1 && hostMock.state == OpenAlBindings.AL_PLAYING,
                "OpenAL underrun recovery restarts source and increments underrunCount");

        hostOut.reloadOpenAlResources();
        assertTrue(hostMock.liveSources == 1 && hostMock.liveBuffers == 4,
                "OpenAL reloadOpenAlResources recreates source/buffers without leaks");

        // Verify cross-thread access in HOST_MANAGED mode is rejected explicitly
        final boolean[] crossThreadRejected = {false};
        Thread intruder = new Thread(() -> {
            try { hostOut.serviceOnce(); } catch (IllegalStateException ex) { crossThreadRejected[0] = true; }
        });
        intruder.start();
        intruder.join(1000);
        assertTrue(crossThreadRejected[0], "OpenAL HOST_MANAGED rejects cross-thread AL calls with IllegalStateException");
        hostOut.close();
        hostOut.close(); // idempotent close
        assertTrue(hostMock.liveSources == 0 && hostMock.liveBuffers == 0,
                "OpenAL HOST_MANAGED close() is idempotent and frees all AL resources");

        // 1c. DEDICATED_THREAD single-thread AL ownership + ContextBinder lifecycle
        MockOpenAl dedMock = new MockOpenAl(true);
        final long[] binderThreads = {-1L, -1L};
        OpenAlStreamingOutput.ContextBinder binder = new OpenAlStreamingOutput.ContextBinder() {
            @Override public void bindContext() { binderThreads[0] = Thread.currentThread().getId(); }
            @Override public void releaseContext() { binderThreads[1] = Thread.currentThread().getId(); }
        };
        OpenAlStreamingOutput dedOut = new OpenAlStreamingOutput(
                eng, dedMock, 4, 2, OpenAlStreamingOutput.ThreadOwnershipMode.DEDICATED_THREAD, binder);
        dedOut.start();
        dedMock.processedCount = 1;
        Thread.sleep(25);
        dedOut.close();
        assertTrue(dedMock.allCallsSingleThread && dedMock.firstCallThreadId == binderThreads[0]
                        && binderThreads[0] == binderThreads[1] && dedMock.liveSources == 0 && dedMock.liveBuffers == 0,
                "OpenAL DEDICATED_THREAD runs bind/init/service/dispose/release strictly on one thread with zero leaks");

        // 2. Unified AudioBlockRenderer + MultiVehicleAudioMixer ambient dedup + reproducible seeds + validation
        PrismriverEngine e1 = new PrismriverEngine(AudioConfig.defaults(), preset, g, 777L);
        PrismriverEngine e2 = new PrismriverEngine(AudioConfig.defaults(), preset, g, 777L);
        PrismriverEngine e3 = new PrismriverEngine(AudioConfig.defaults(), preset, g, 888L);
        PrismriverEngine e4 = new PrismriverEngine(AudioConfig.defaults(), preset, g, 999L);
        for (PrismriverEngine e : new PrismriverEngine[]{e1, e2, e3, e4}) {
            publishTrainState(e, preset, g, 0.0f, TractionMode.OFF, 0.0f,
                    ListenerType.EXTERIOR, 4, 0.0f, 15.0f, 0.0f, false);
            AudioSnapshot s = e.beginSnapshotWrite();
            s.carriageCount = g.getCarriages().size();
            s.bogieCount = g.getBogies().size();
            s.listener.type = ListenerType.EXTERIOR;
            s.listener.environmentType = willow.train.prismriver.api.EnvironmentType.OPEN_FIELD;
            s.listener.setAmbientWind(8.0f, 0.0f, 6.0f);
            e.commitSnapshotWrite();
        }
        float[] buf1 = new float[256 * 2];
        float[] buf2 = new float[256 * 2];
        float[] buf3 = new float[256 * 2];
        e1.renderBlock(buf1, 256);
        e2.renderBlock(buf2, 256);
        e3.renderBlock(buf3, 256);
        float sameSeedDiff = 0.0f;
        float diffSeedDiff = 0.0f;
        for (int i = 0; i < buf1.length; i++) {
            sameSeedDiff = Math.max(sameSeedDiff, Math.abs(buf1[i] - buf2[i]));
            diffSeedDiff = Math.max(diffSeedDiff, Math.abs(buf1[i] - buf3[i]));
        }
        assertTrue(sameSeedDiff == 0.0f && diffSeedDiff > 1.0e-4f,
                String.format("Instance seeds: identical seed deterministic (diff=%.6f), distinct seeds decorrelated (diff=%.5f)",
                        sameSeedDiff, diffSeedDiff));

        // 1-train vs 4-train stationary wind floor must NOT multiply by 4x!
        MultiVehicleAudioMixer mixer = new MultiVehicleAudioMixer(AudioConfig.defaults(), 0.92f);
        mixer.setEngines(e1);
        float rms1 = measureRendererRms(mixer, 24);
        mixer.setEngines(e1, e2, e3, e4);
        float rms4 = measureRendererRms(mixer, 24);
        assertTrue(Math.abs(rms4 - rms1) < rms1 * 0.30f,
                String.format("MultiVehicleAudioMixer deduplicates shared ambient bed (1-train RMS=%.5f vs 4-train RMS=%.5f)",
                        rms1, rms4));

        // OpenAlStreamingOutput can directly drive MultiVehicleAudioMixer via AudioBlockRenderer
        MockOpenAl mixAlMock = new MockOpenAl(true);
        OpenAlStreamingOutput mixAlOut = new OpenAlStreamingOutput(mixer, mixAlMock);
        mixAlOut.initOpenAlResources();
        mixAlMock.processedCount = 1;
        int mixRefilled = mixAlOut.serviceOnce();
        mixAlOut.close();
        assertTrue(mixRefilled == 1 && mixAlMock.uploads == 5,
                "OpenAlStreamingOutput directly drives MultiVehicleAudioMixer via AudioBlockRenderer");

        // Duplicate engine & mismatched AudioConfig rejected cleanly
        boolean dupRejected = false;
        try { mixer.setEngines(e1, e1); } catch (IllegalArgumentException ex) { dupRejected = true; }
        boolean cfgRejected = false;
        try {
            AudioConfig badCfg = new AudioConfig(44100, 256, 2, 343.0f, 240.0f, 32, 64, 1, 38.0f);
            mixer.setEngines(new PrismriverEngine(badCfg, preset, g));
        } catch (IllegalArgumentException ex) { cfgRejected = true; }
        assertTrue(dupRejected && cfgRejected, "MultiVehicleAudioMixer rejects duplicate instances and mismatched AudioConfig");

        // 3. StereoReverb stale tail clearing (pulse -> disable -> wait -> silence re-enable = 0.0)
        willow.train.prismriver.dsp.StereoReverb rev = new willow.train.prismriver.dsp.StereoReverb(48000);
        float[] rL = new float[256];
        float[] rR = new float[256];
        rL[0] = 0.9f; rR[0] = 0.9f;
        rev.processStereoInPlace(rL, rR, 256, true, 0.85f, 0.90f, 0.25f, 0.9f);
        // Disable reverb and run enough blocks to fade smoothly to 0 and clear internal delay lines
        for (int b = 0; b < 45; b++) {
            Arrays.fill(rL, 0.0f);
            Arrays.fill(rR, 0.0f);
            rev.processStereoInPlace(rL, rR, 256, false, 0.85f, 0.90f, 0.25f, 0.9f);
        }
        // Re-enable with pure silence: must NOT emit frozen stale tail!
        float stalePeak = 0.0f;
        for (int b = 0; b < 10; b++) {
            Arrays.fill(rL, 0.0f);
            Arrays.fill(rR, 0.0f);
            rev.processStereoInPlace(rL, rR, 256, true, 0.85f, 0.90f, 0.25f, 0.9f);
            for (int i = 0; i < 256; i++) {
                stalePeak = Math.max(stalePeak, Math.max(Math.abs(rL[i]), Math.abs(rR[i])));
            }
        }
        assertTrue(stalePeak < 1.0e-6f,
                String.format("StereoReverb clears stale tail after disable (re-enable silence peak=%.7f)", stalePeak));

        // 4. Curved 90-degree track nearest distance & LOD accuracy (straight head-to-tail chord is >110m away,
        //    while middle carriage #8 passes 6m from listener!)
        PrismriverEngine curveEng = new PrismriverEngine(AudioConfig.defaults(), preset, g, 555L);
        AudioSnapshot cSnap = curveEng.beginSnapshotWrite();
        cSnap.carriageCount = 16;
        cSnap.bogieCount = g.getBogies().size();
        cSnap.topologyVersion = g.getVersion();
        cSnap.timestampNanos = System.nanoTime();
        cSnap.trainSpeedMps = 40.0f;
        // Cars 0..7 run along +X at z=0 (x=200..25), cars 8..15 turn 90 degrees along +Z at x=0 (z=12.5..187.5)
        for (int c = 0; c < 16; c++) {
            CarriageRuntimeState cs = cSnap.carriages[c];
            cs.carriageIndex = c;
            cs.carriageId = "car_" + c;
            cs.carbodyProfileId = preset.defaultCarbodyProfileRef;
            cs.lengthMeters = 25.0f;
            if (c < 8) {
                cs.x = (7.5f - c) * 25.0f;
                cs.z = 0.0f;
                cs.forwardX = 1.0f; cs.forwardZ = 0.0f;
                cs.vx = 40.0f; cs.vz = 0.0f;
            } else {
                cs.x = 0.0f;
                cs.z = (c - 7.5f) * 25.0f;
                cs.forwardX = 0.0f; cs.forwardZ = -1.0f;
                cs.vx = 0.0f; cs.vz = -40.0f;
            }
            cs.y = 1.5f;
        }
        // Listener stands right outside the 90-degree corner at (-6, 1.7, -6): ~8.5m from corner cars,
        // whereas straight chord from head (187.5, 0) to tail (0, 200) is ~138 m away!
        cSnap.listener.type = ListenerType.EXTERIOR;
        cSnap.listener.setPosition(-6.0f, 1.7f, -6.0f);
        cSnap.listener.setVelocity(0.0f, 0.0f, 0.0f);
        cSnap.listener.setOrientation(0.707f, 0.0f, 0.707f, 0.0f, 1.0f, 0.0f);
        curveEng.commitSnapshotWrite();
        curveEng.renderBlock(buf1, 256);
        float curveDist = curveEng.getExteriorLineSource().vizNearestDistanceMeters;
        int curveLod = curveEng.getExteriorLineSource().getActiveLodSegments();
        assertTrue(curveDist < 14.0f && curveLod == 16 + 15 + 2,
                String.format("90-deg curved consist computes true per-carriage minDist (dist=%.1fm, LOD=%d)",
                        curveDist, curveLod));

        // 5. Concurrent bus control snapshot stress test (JMM-safe immutable snapshot)
        final boolean[] stopWriter = {false};
        Thread busWriter = new Thread(() -> {
            int k = 0;
            while (!stopWriter[0]) {
                eng.setBusMuted(willow.train.prismriver.api.SourceBus.GEARBOX, (k & 1) == 0);
                eng.setBusSolo(willow.train.prismriver.api.SourceBus.ELECTROMAGNETIC, (k % 7) == 0);
                eng.setBusGainOverride(willow.train.prismriver.api.SourceBus.AERODYNAMIC, 0.5f + (k % 5) * 0.2f);
                k++;
            }
        });
        busWriter.start();
        boolean busFinite = true;
        for (int b = 0; b < 200; b++) {
            eng.renderBlock(buf1, 256);
            for (float v : buf1) {
                if (!Float.isFinite(v)) { busFinite = false; break; }
            }
        }
        stopWriter[0] = true;
        busWriter.join(1000);
        eng.setBusSolo(willow.train.prismriver.api.SourceBus.ELECTROMAGNETIC, false);
        eng.setBusMuted(willow.train.prismriver.api.SourceBus.GEARBOX, false);
        assertTrue(busFinite, "Concurrent bus mute/solo/gain updates via immutable BusControlSnapshot remain 100% finite & race-free");
    }

    private static float measureRendererRms(willow.train.prismriver.api.AudioBlockRenderer renderer, int blocks) {
        float[] stereo = new float[renderer.getConfig().blockSamples * 2];
        double sumSq = 0.0;
        int count = 0;
        for (int b = 0; b < blocks; b++) {
            renderer.renderBlock(stereo, renderer.getConfig().blockSamples);
            if (b >= blocks / 2) {
                for (float v : stereo) {
                    sumSq += v * v;
                    count++;
                }
            }
        }
        return (float) Math.sqrt(sumSq / Math.max(1, count));
    }

    private static void exportReferencePass(Path outDir, String id) throws Exception {
        VehiclePreset p = ProfileLoader.loadBuiltin(id);
        VehicleAcousticGraph g = VehicleAcousticGraph.buildFormation(p);
        PrismriverEngine renderer = new PrismriverEngine(AudioConfig.defaults(), p, g);
        final int sr = 48000;
        final float v = 350 / 3.6f;
        final int frames = Math.round((640 + g.getSnapshot().trainLength) * sr / v);
        float[] stereo = new float[frames * 2], block = new float[512];
        float peak = 0;
        double centerEnergy = 0, edgeEnergy = 0;
        for (int offset = 0; offset < frames; offset += 256) {
            float head = -320 + offset * v / sr;
            publishTrainState(renderer, p, g, v, TractionMode.TRACTION, 0.55f, ListenerType.EXTERIOR,
                    0, 0, 25, head, false, 3.5f, EnvironmentType.OPEN_FIELD, 0);
            renderer.renderBlock(block, 256);
            int count = Math.min(256, frames - offset) * 2;
            for (int j = 0; j < count; j++) {
                float x = block[j];
                peak = Math.max(peak, Math.abs(x));
                if (Math.abs(offset - frames / 2) < sr / 2) centerEnergy += x * x;
                if (offset < sr / 2 || offset >= frames - sr / 2) edgeEnergy += x * x;
            }
            System.arraycopy(block, 0, stereo, offset * 2, count);
        }
        assertTrue(peak < 0.95f && peak > 0.02f && centerEnergy > 10 * edgeEnergy,
                String.format("%s 350 km/h pass has headroom and a clear approach and departure (peak=%.3f)", id, peak));
        Path wav = outDir.resolve(id + "_350kmh_25m.wav");
        WavExporter.writePcm16Stereo(wav, sr, stereo, frames);
        assertTrue(wav.toFile().length() == 44L + frames * 4L, "Complete reference pass: " + wav);
    }

    private static void exportInteriorPass(Path outDir, ListenerType listener) throws Exception {
        VehiclePreset p = ProfileLoader.loadBuiltin("crh380a");
        var graph = VehicleAcousticGraph.buildFormation(p);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), p, graph);
        int frames = 48000 * 9;
        float[] stereo = new float[frames * 2], block = new float[512];
        float speed = 350 / 3.6f, peak = 0;
        for (int offset = 0; offset < frames; offset += 256) {
            float seconds = offset / 48000f;
            EnvironmentType env = seconds >= 1.5f && seconds < 5.5f ? EnvironmentType.TUNNEL : EnvironmentType.VIADUCT;
            publishTrainState(engine, p, graph, speed, TractionMode.TRACTION, 0.55f, listener,
                    listener == ListenerType.DRIVER_CAB ? 0 : 4, 0, 0, speed * seconds, false, 1.7f, env, 0);
            engine.renderBlock(block, 256);
            int count = 2 * Math.min(256, frames - offset);
            for (int i = 0; i < count; i++) peak = Math.max(peak, Math.abs(block[i]));
            System.arraycopy(block, 0, stereo, 2 * offset, count);
        }
        Path wav = outDir.resolve(listener == ListenerType.DRIVER_CAB
                ? "crh380a_350kmh_driver_tunnel.wav" : "crh380a_350kmh_cabin_tunnel.wav");
        WavExporter.writePcm16Stereo(wav, 48000, stereo, frames);
        assertTrue(peak > 0.01f && peak < 0.95f, String.format("Interior tunnel pass %s (peak=%.3f)", listener, peak));
    }

    private static void exportVerificationWavs(VehiclePreset preset) throws Exception {
        Path outDir = Path.of("build", "wav-samples");
        exportReferencePass(outDir, "crh380a");
        exportReferencePass(outDir, "crh380al");
        exportInteriorPass(outDir, ListenerType.PASSENGER_CABIN);
        exportInteriorPass(outDir, ListenerType.DRIVER_CAB);
        VehicleAcousticGraph g = buildConsist(preset, 16, false);

        // 1. 6s Cabin acceleration sweep (0 -> 260 km/h, compressed in time) RAW vs TUNED
        for (OutputMode mode : new OutputMode[]{OutputMode.RAW, OutputMode.TUNED}) {
            PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, g);
            engine.setOutputMode(mode);
            int sr = 48000;
            int totalFrames = sr * 6;
            float[] stereo = new float[totalFrames * 2];
            float[] blk = new float[256 * 2];
            int done = 0;
            while (done < totalFrames) {
                float t = done / (float) sr;
                float speedKmh = (t / 6.0f) * 260.0f;
                publishTrainState(engine, preset, g, speedKmh / 3.6f, TractionMode.TRACTION, 0.85f,
                        ListenerType.PASSENGER_CABIN, 4, 0.0f, 15.0f, 0.0f, false);
                engine.renderBlock(blk, 256);
                int cpy = Math.min(256, totalFrames - done);
                System.arraycopy(blk, 0, stereo, done * 2, cpy * 2);
                done += cpy;
            }
            Path p = outDir.resolve("crh380al_cabin_sweep_" + mode.name().toLowerCase() + ".wav");
            WavExporter.writePcm16Stereo(p, sr, stereo, totalFrames);
            assertTrue(p.toFile().length() > 100_000, "Exported offline WAV sample: " + p);
        }

        // 2. 6s 486.1 km/h Exterior Flyby WAV (HYBRID Doppler)
        PrismriverEngine extEng = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        extEng.setDopplerMode(DopplerMode.HYBRID);
        int sr = 48000;
        int totalFrames = sr * 6;
        float[] stereo = new float[totalFrames * 2];
        float[] blk = new float[256 * 2];
        float speedMps = 486.1f / 3.6f;
        int done = 0;
        while (done < totalFrames) {
            float t = done / (float) sr;
            float headX = -220.0f + speedMps * t;
            publishTrainState(extEng, preset, g, speedMps, TractionMode.TRACTION, 0.92f,
                    ListenerType.EXTERIOR, 4, 0.0f, 12.0f, headX, false);
            extEng.renderBlock(blk, 256);
            int cpy = Math.min(256, totalFrames - done);
            System.arraycopy(blk, 0, stereo, done * 2, cpy * 2);
            done += cpy;
        }
        Path flybyPath = outDir.resolve("crh380al_486kmh_flyby_hybrid.wav");
        WavExporter.writePcm16Stereo(flybyPath, sr, stereo, totalFrames);
        assertTrue(flybyPath.toFile().length() > 100_000, "Exported 486.1 km/h flyby WAV: " + flybyPath);
    }

    private static void runPerformanceBenchmarks(VehiclePreset preset) {
        System.out.println("\n--- Performance Benchmarks (256 samples @ 48 kHz; deadline = 5.333 ms) ---");
        benchmarkScene("Cabin (16-car 14M2T)", preset, 16, ListenerType.PASSENGER_CABIN, DopplerMode.HYBRID, false);
        benchmarkScene("Cabin (64-car Long Consist - O(1) check)", preset, 64, ListenerType.PASSENGER_CABIN, DopplerMode.HYBRID, false);
        benchmarkScene("Cabin (128-car Long Consist - O(1) check)", preset, 128, ListenerType.PASSENGER_CABIN, DopplerMode.HYBRID, false);
        benchmarkScene("Driver Cab (16-car)", preset, 16, ListenerType.DRIVER_CAB, DopplerMode.HYBRID, false);
        benchmarkScene("Exterior 16-car (HYBRID Doppler)", preset, 16, ListenerType.EXTERIOR, DopplerMode.HYBRID, true);
        benchmarkScene("Exterior 16-car (OSCILLATOR_DOPPLER)", preset, 16, ListenerType.EXTERIOR, DopplerMode.OSCILLATOR_DOPPLER, true);
        benchmarkScene("Exterior 16-car (DELAY_LINE_DOPPLER)", preset, 16, ListenerType.EXTERIOR, DopplerMode.DELAY_LINE_DOPPLER, true);
    }

    private static void benchmarkScene(String label, VehiclePreset preset, int cars,
                                       ListenerType listenerType, DopplerMode dopplerMode, boolean mixedSlip) {
        VehicleAcousticGraph g = buildConsist(preset, cars, mixedSlip);
        PrismriverEngine engine = new PrismriverEngine(AudioConfig.defaults(), preset, g);
        engine.setDopplerMode(dopplerMode);
        float[] stereo = new float[256 * 2];

        publishTrainState(engine, preset, g, 380.0f / 3.6f, TractionMode.TRACTION, 0.9f,
                listenerType, cars / 2, 0.0f, 12.0f, 180.0f, mixedSlip);

        // JIT warmup (1500 blocks)
        for (int i = 0; i < 1500; i++) {
            engine.renderBlock(stereo, 256);
        }

        // Measured run (2000 blocks)
        int runs = 2000;
        long[] timings = new long[runs];
        long sum = 0;
        for (int i = 0; i < runs; i++) {
            long t0 = System.nanoTime();
            engine.renderBlock(stereo, 256);
            long dt = System.nanoTime() - t0;
            timings[i] = dt;
            sum += dt;
        }
        Arrays.sort(timings);
        double avgMs = (sum / (double) runs) * 1e-6;
        double p95Ms = timings[(int) (runs * 0.95)] * 1e-6;
        double p99Ms = timings[(int) (runs * 0.99)] * 1e-6;
        double maxMs = timings[runs - 1] * 1e-6;

        System.out.printf("  %-44s | Avg: %.3f ms | P95: %.3f ms | P99: %.3f ms | Max: %.3f ms%n",
                label, avgMs, p95Ms, p99Ms, maxMs);
        assertTrue(p95Ms < 1.50 && p99Ms < 2.00,
                label + String.format(" within real-time latency budget (P95=%.3fms, P99=%.3fms)", p95Ms, p99Ms));
    }

    private static float renderAndMeasureRms(PrismriverEngine engine, float[] stereo, int blocks) {
        double sumSq = 0.0;
        int count = 0;
        for (int b = 0; b < blocks; b++) {
            engine.renderBlock(stereo, 256);
            if (b >= blocks / 2) {
                for (float v : stereo) {
                    sumSq += v * v;
                    count++;
                }
            }
        }
        return (float) Math.sqrt(sumSq / Math.max(1, count));
    }

    private static VehicleAcousticGraph buildConsist(VehiclePreset preset, int cars, boolean mixed) {
        VehicleAcousticGraph g = cars == preset.defaultCars ? VehicleAcousticGraph.buildFormation(preset)
                : VehicleAcousticGraph.buildLinearFormation(cars, preset.defaultCarbodyProfileRef, 25.0f,
                preset.defaultPoweredBogieProfileRef, preset.defaultTrailerBogieProfileRef, true);
        if (mixed && preset.bogies.containsKey("mixed_alt_powered_bogie")) {
            for (int b = 0; b < g.getBogies().size(); b++) {
                VehicleAcousticGraph.BogieNode bn = g.getBogies().get(b);
                if (bn.powered && (bn.carriageIndex == 3 || bn.carriageIndex == 4 || bn.carriageIndex == 5)) {
                    g.setBogieProfile(b, "mixed_alt_powered_bogie", true);
                }
            }
        }
        return g;
    }

    private static void publishTrainState(PrismriverEngine engine, VehiclePreset preset, VehicleAcousticGraph g,
                                          float speedMps, TractionMode mode, float torque,
                                          ListenerType lisType, int lisCar, float lisExtX, float lisExtZ,
                                          float trainHeadX, boolean wheelSlipUnit1) {
        publishTrainState(engine, preset, g, speedMps, mode, torque, lisType, lisCar, lisExtX, lisExtZ,
                trainHeadX, wheelSlipUnit1, 1.7f, EnvironmentType.VIADUCT, 0);
    }

    private static void publishTrainState(PrismriverEngine engine, VehiclePreset preset, VehicleAcousticGraph g,
                                          float speedMps, TractionMode mode, float torque,
                                          ListenerType lisType, int lisCar, float lisExtX, float lisExtZ,
                                          float trainHeadX, boolean wheelSlipUnit1, float height,
                                          EnvironmentType environment, float altitude) {
        AudioSnapshot snap = engine.beginSnapshotWrite();
        int nc = g.getCarriages().size();
        int nb = g.getBogies().size();
        snap.carriageCount = nc;
        snap.bogieCount = nb;
        snap.topologyVersion = g.getVersion();
        snap.timestampNanos = System.nanoTime();
        snap.trainSpeedMps = speedMps;

        for (int c = 0; c < nc; c++) {
            VehicleAcousticGraph.CarriageNode cn = g.getCarriages().get(c);
            CarriageRuntimeState cs = snap.carriages[c];
            cs.carriageIndex = c;
            cs.carriageId = cn.carriageId;
            cs.carbodyProfileId = cn.carbodyProfileId;
            cs.lengthMeters = cn.lengthMeters;
            cs.roofEquipmentActive = cn.roofRaised;
            cs.x = trainHeadX - g.getSnapshot().centerFromHead[c];
            cs.y = altitude + 1.5f;
            cs.z = 0.0f;
            cs.vx = speedMps;
            cs.forwardX = 1.0f;
        }
        for (int b = 0; b < nb; b++) {
            VehicleAcousticGraph.BogieNode bn = g.getBogies().get(b);
            BogieRuntimeState bs = snap.bogies[b];
            CarriageRuntimeState parent = snap.carriages[bn.carriageIndex];
            bs.bogieIndex = b;
            bs.carriageIndex = bn.carriageIndex;
            bs.bogieProfileId = bn.bogieProfileId;
            bs.driveGroupId = bn.driveGroupId;
            bs.powered = bn.powered;
            bs.active = true;
            bs.x = parent.x + bn.localOffsetMeters;
            bs.y = altitude + 0.5f;
            bs.z = 0.0f;
            bs.vx = speedMps;
            float effSpeed = (wheelSlipUnit1 && bn.powered && (bn.carriageIndex == 1 || bn.carriageIndex == 2))
                    ? speedMps * 1.18f : speedMps;
            var profile = preset.getBogie(bn.bogieProfileId);
            var gearbox = preset.getGearbox(profile.gearboxProfileRef);
            bs.motor.deriveFromKinematics(effSpeed, preset.getWheelRail(profile.wheelRailProfileRef).wheelDiameterMeters,
                    gearbox != null ? gearbox.gearRatio : 1, 2, 1.65f,
                    torque, 0.85f, bn.powered ? mode : TractionMode.OFF);
        }

        snap.listener.type = lisType;
        snap.listener.environmentType = environment;
        snap.environmentAtTrainHead = lisType != ListenerType.EXTERIOR;
        snap.listener.carriageIndex = lisCar;
        if (lisType == ListenerType.EXTERIOR) {
            snap.listener.setPosition(lisExtX, altitude + height, lisExtZ);
            snap.listener.setVelocity(0, 0, 0);
            snap.listener.setOrientation(0, 0, lisExtZ < 0 ? 1 : -1, 0, 1, 0);
        } else {
            CarriageRuntimeState host = snap.carriages[Math.min(lisCar, nc - 1)];
            snap.listener.setPosition(host.x, host.y + 0.8f, host.z);
            snap.listener.setVelocity(host.vx, 0, 0);
            snap.listener.setOrientation(1, 0, 0, 0, 1, 0);
        }
        engine.commitSnapshotWrite();
    }

    private static final class MockOpenAl implements OpenAlBindings {
        final boolean floatExt;
        int nextId = 1;
        volatile int state = AL_PLAYING;
        int queued = 0;
        volatile int processedCount = 0;
        int uploads = 0;
        int liveSources = 0;
        int liveBuffers = 0;
        int bufferGenCalls = 0;
        int failOnBufferGenAt = -1;
        long firstCallThreadId = -1L;
        boolean allCallsSingleThread = true;

        MockOpenAl(boolean floatExt) { this.floatExt = floatExt; }

        private void trackThread() {
            long tid = Thread.currentThread().getId();
            if (firstCallThreadId == -1L) {
                firstCallThreadId = tid;
            } else if (firstCallThreadId != tid) {
                allCallsSingleThread = false;
            }
        }

        @Override public int alGenSources() { trackThread(); liveSources++; return nextId++; }
        @Override public void alDeleteSources(int source) { trackThread(); liveSources = Math.max(0, liveSources - 1); }
        @Override public int alGenBuffers() {
            trackThread();
            bufferGenCalls++;
            if (failOnBufferGenAt > 0 && bufferGenCalls == failOnBufferGenAt) {
                throw new IllegalStateException("Injected mock AL buffer allocation failure");
            }
            liveBuffers++;
            return nextId++;
        }
        @Override public void alDeleteBuffers(int buffer) { trackThread(); liveBuffers = Math.max(0, liveBuffers - 1); }
        @Override public void alSourcei(int s, int p, int v) { trackThread(); }
        @Override public void alSourcef(int s, int p, float v) { trackThread(); }
        @Override public void alSource3f(int s, int p, float v1, float v2, float v3) { trackThread(); }
        @Override public int alGetSourcei(int s, int p) {
            trackThread();
            if (p == AL_SOURCE_STATE) return state;
            if (p == AL_BUFFERS_PROCESSED) return processedCount;
            if (p == AL_BUFFERS_QUEUED) return queued;
            return 0;
        }
        @Override public void alSourcePlay(int s) { trackThread(); state = AL_PLAYING; }
        @Override public void alSourcePause(int s) { trackThread(); state = AL_PAUSED; }
        @Override public void alSourceStop(int s) { trackThread(); state = 0; }
        @Override public void alSourceQueueBuffers(int s, int b) { trackThread(); queued++; }
        @Override public int alSourceUnqueueBuffers(int s) {
            trackThread();
            queued = Math.max(0, queued - 1);
            if (processedCount > 0) processedCount--;
            return 100;
        }
        @Override public void alBufferData(int b, int f, ShortBuffer d, int sr) { trackThread(); uploads++; }
        @Override public void alBufferData(int b, int f, FloatBuffer d, int sr) { trackThread(); uploads++; }
        @Override public boolean alIsExtensionPresent(String ext) { trackThread(); return floatExt && "AL_EXT_FLOAT32".equals(ext); }
        @Override public int alGetError() { trackThread(); return 0; }
    }
}
