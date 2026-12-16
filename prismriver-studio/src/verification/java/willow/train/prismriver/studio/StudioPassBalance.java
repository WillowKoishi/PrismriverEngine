package willow.train.prismriver.studio;

import willow.train.prismriver.api.AudioConfig;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.profile.ProfileLoader;
import willow.train.prismriver.runtime.PrismriverEngine;
import java.io.IOException;

/** Matched full renders, with exactly one group removed. Measure changes in short windows
 * so a brief roof whistle cannot hide in a quiet average over the entire pass. */
public final class StudioPassBalance {
    private static final int SR = 48000;
    private static final float SPEED = 350 / 3.6f;
    private static final float PLATFORM_SPEED = 270 / 3.6f;
    private static final float START_METERS = 140;
    private static final int WINDOW = SR / 20;
    private enum Mix { FULL, NO_GAPS, NO_ROOF, NO_ACCENT }

    private static float startMeters(float speed) {
        // Include the distant approach in the 15 m platform render.
        return speed == PLATFORM_SPEED ? 480 : START_METERS;
    }

    private static float[] pass(String model, float distance, Mix mix, float speed) throws IOException {
        var original = ProfileLoader.loadBuiltin(model);
        var p = ProfileLoader.fromJson(ProfileLoader.toJson(original));
        if (p.getFallbackWheelRail().padStiffnessMNPerMeter != original.getFallbackWheelRail().padStiffnessMNPerMeter
                || p.getFallbackWheelRail().supportSpacingMeters != original.getFallbackWheelRail().supportSpacingMeters
                || p.exterior.exteriorGapGain != original.exterior.exteriorGapGain
                || p.exterior.exteriorPantographGain != original.exterior.exteriorPantographGain
                || p.exterior.exteriorEndPassModulationDepth != original.exterior.exteriorEndPassModulationDepth
                || p.getAero("crh380al_pantograph_aero").roofScatterGain != original.getAero("crh380al_pantograph_aero").roofScatterGain
                || p.getAero("crh380al_pantograph_aero").vortexGain != original.getAero("crh380al_pantograph_aero").vortexGain)
            throw new AssertionError("Pass-by tuning lost in preset round trip");
        var graph = VehicleAcousticGraph.buildFormation(p);
        if (mix == Mix.NO_GAPS) p.exterior.exteriorGapGain = 0;
        if (mix == Mix.NO_ACCENT) p.exterior.exteriorCarPassModulationDepth = 0;
        var engine = new PrismriverEngine(AudioConfig.defaults(), p, graph, 1001L);
        var s = new StudioSimulator(engine, graph);
        if (speed == PLATFORM_SPEED) s.setScenario(StudioSimulator.Scenario.PLATFORM_PASS_270);
        else s.setScenario(distance < 10 ? StudioSimulator.Scenario.PLATFORM_HIGH_FLYBY : StudioSimulator.Scenario.FLYBY_350);
        if (Math.abs(s.speedKmh / 3.6f - speed) > .01f) throw new AssertionError("Unexpected pass speed");
        s.listenerExtZ = distance;
        s.trainHeadX = -startMeters(speed);
        if (mix == Mix.NO_ROOF) p.exterior.exteriorPantographGain = 0;
        int frames = (int) ((graph.getSnapshot().trainLength + startMeters(speed) + (speed == PLATFORM_SPEED ? 200 : 40)) * SR / speed);
        float[] out = new float[2 * frames], block = new float[512];
        for (int i = 0; i < frames; i += 256) {
            s.stepAndPublish(i == 0 ? 0 : 256f / SR);
            engine.renderBlock(block, 256);
            System.arraycopy(block, 0, out, 2 * i, Math.min(512, out.length - 2 * i));
        }
        return out;
    }

    private static void compare(String model, float distance) throws IOException {
        float[] full = pass(model, distance, Mix.FULL, SPEED);
        for (Mix mix : new Mix[]{Mix.NO_GAPS, Mix.NO_ROOF, Mix.NO_ACCENT}) {
            float[] rest = pass(model, distance, mix, SPEED);
            if (mix == Mix.NO_ROOF && model.equals("crh380al")) verifyRoofTiming(full, rest, SPEED, distance);
            double peakRise = 0, peakFraction = 0, sumDiff = 0, sumRest = 0;
            for (int start = (int) ((START_METERS + 15) * SR / SPEED); start < full.length / 2 - 65 * SR / SPEED; start += WINDOW / 4) {
                double all = 0, base = 0, diff = 0;
                for (int i = start * 2; i < (start + WINDOW) * 2; i++) {
                    double d = full[i] - rest[i];
                    diff += d * d;
                    all += full[i] * full[i];
                    base += rest[i] * rest[i];
                }
                sumDiff += diff;
                sumRest += base;
                peakRise = Math.max(peakRise, 10 * Math.log10(all / base));
                peakFraction = Math.max(peakFraction, diff / base);
            }
            // Listening guardrails for this preset, not calibrated measurements of a real train.
            if (!(sumDiff > 0 && peakFraction < .30 && peakRise < 1.3))
                throw new AssertionError(model + " " + mix + " missing or too prominent: " + peakRise + " dB");
            System.out.printf("%s %.1fm %s: relative RMS %.2f dB, worst 50ms %.2f dB, rise %.2f dB%n",
                    model, distance, mix, 10 * Math.log10(sumDiff / sumRest), 10 * Math.log10(peakFraction), peakRise);
        }
    }

    // Measure the full stereo mix, including masking. Distances refer to the
    // head at playback time. There is no reference audio in this check.
    private static double bandEnergy(float[] pcm, int fromMeters, int toMeters, int hz) {
        int first = Math.round((startMeters(PLATFORM_SPEED) - fromMeters) * SR / PLATFORM_SPEED);
        int last = Math.round((startMeters(PLATFORM_SPEED) - toMeters) * SR / PLATFORM_SPEED);
        double energy = 0;
        for (int ch = 0; ch < 2; ch++) {
            var a = new BiquadFilter();
            var b = new BiquadFilter();
            a.configure(BiquadFilter.FilterType.BANDPASS, SR, hz, 6, 0);
            b.configure(BiquadFilter.FilterType.BANDPASS, SR, hz, 6, 0);
            for (int i = first - WINDOW; i < last; i++) {
                double sample = b.processSample(a.processSample(pcm[2 * i + ch]));
                if (i >= first) energy += sample * sample;
            }
        }
        return energy;
    }

    private static void verifyApproach(float[] pcm) {
        // A moving load should cross bands. A fixed whistle briefly gated
        // on the approach would fail the far-end and departure checks.
        double approaching = bandRatio(pcm, 170, 110);
        double passing = bandRatio(pcm, -100, -300);
        double leaving = bandRatio(pcm, -500, -580);
        System.out.printf("CRH380AL rolling balance, 450 vs 315 Hz (dB): %.2f -> %.2f -> %.2f%n",
                approaching, passing, leaving);
        if (!(approaching > passing + 3 && passing > leaving + 3))
            throw new AssertionError("Moving load no longer descends through the full pass");
    }

    private static double bandRatio(float[] pcm, int from, int to) {
        return 10 * Math.log10(bandEnergy(pcm, from, to, 450) / bandEnergy(pcm, from, to, 315));
    }

    // Locate the difference signal in the two halves of the consist. Using
    // the energy centroid avoids selecting an individual turbulence spike.
    private static void verifyRoofTiming(float[] full, float[] rest, float speed, float distance) {
        double[] power = new double[2], moment = new double[2], near = new double[2];
        double[] ref = new double[2], mix = new double[2];
        for (int channel = 0; channel < 2; channel++) {
            var on = new BiquadFilter();
            var off = new BiquadFilter();
            on.configure(BiquadFilter.FilterType.BANDPASS, SR, 5500, 3.5f, 0);
            off.configure(BiquadFilter.FilterType.BANDPASS, SR, 5500, 3.5f, 0);
            for (int i = channel; i < full.length; i += 2) {
                double x = speed * ((i / 2) / (double) SR - distance / 343) - startMeters(speed);
                double a = on.processSample(full[i]), b = off.processSample(rest[i]);
                int half = x < 201.5 ? 0 : 1;
                // 26.5 m end car, 25 m middle cars. Roof sites on cars 5 and 13.
                double offset = x - (26.5 + (3.5 + 8 * half) * 25);
                double energy = (a - b) * (a - b);
                power[half] += energy;
                moment[half] += x * energy;
                if (Math.abs(offset) < distance) {
                    near[half] += energy;
                    ref[half] += b * b;
                    mix[half] += a * a;
                }
            }
        }
        double separation = moment[1] / power[1] - moment[0] / power[0];
        for (int i = 0; i < 2; i++) {
            if (!(near[i] > .50 * power[i] && mix[i] > 1.20 * ref[i] && Math.abs(separation - 200) < 8))
                throw new AssertionError("Roof radiation too weak or misplaced at " + speed + " m/s, car "
                        + (5 + i * 8) + ", near fraction " + near[i] / power[i] + ", spectral ratio "
                        + mix[i] / ref[i] + ", spacing " + separation);
        }
        System.out.printf("CRH380AL roof events at %.0f km/h: %.3f s apart, %.1f m, band rise %.2f / %.2f dB%n",
                3.6 * speed, separation / speed, separation,
                10 * Math.log10(mix[0] / ref[0]), 10 * Math.log10(mix[1] / ref[1]));
    }

    private static void verifyCarrierComparison(String name) throws IOException {
        var stock = ProfileLoader.loadBuiltin(name);
        var trial = PrismriverStudioApp.carrierComparison(name);
        var copy = ProfileLoader.fromJson(ProfileLoader.toJson(trial));
        String ref = stock.getBogie(stock.defaultPoweredBogieProfileRef).motorProfileRef;
        var original = stock.getMotor(ref).modulationStages;
        var stages = copy.getMotor(ref).modulationStages;
        if (trial.id.equals(stock.id) || stock.defaultCars != copy.defaultCars
                || original.get(0).carrierRamp != null || original.get(0).carrierAt(20.5f) != 400
                || original.get(1).carrierAt(42) != 1000 || stages.get(0).carrierAt(5) != 400
                || stages.get(0).carrierAt(20.5f) != 600 || stages.get(0).carrierAt(32) != 800
                || stages.get(1).carrierAt(42) != 800)
            throw new AssertionError(name + " comparison and stock programs must remain distinct");
        var em = new willow.train.prismriver.source.ElectromagneticSource(10);
        var motor = copy.getMotor(ref);
        stages.get(0).carrierSpreadHz = 0;
        var state = new willow.train.prismriver.physics.MotorState();
        state.tractionMode = willow.train.prismriver.api.TractionMode.TRACTION;
        state.torqueNormalized = .7f;
        for (float hz : new float[]{10, 20.5f, 30, 20.5f, 10}) {
            state.statorFreqHz = hz;
            var frame = em.evaluateSpectrum(motor, state, .02f);
            float target = hz <= 11 ? 400 : hz >= 30 ? 800 : 600;
            boolean found = false;
            for (int i = 0; i < frame.count; i++)
                if (Math.abs(frame.freqs[i] - (target + 2 * hz)) < .001f) found = true;
            if (!found) throw new AssertionError(name + " missing carrier sideband at " + hz);
        }
    }

    static void verify() throws IOException {
        verifyCarrierComparison("crh380a");
        verifyCarrierComparison("crh380al");
        float[] platform = pass("crh380al", 15, Mix.FULL, PLATFORM_SPEED);
        verifyApproach(platform);
        verifyRoofTiming(platform,
                pass("crh380al", 15, Mix.NO_ROOF, PLATFORM_SPEED), PLATFORM_SPEED, 15);
        compare("crh380a", 6.5f);
        compare("crh380al", 25);
    }
}
