package willow.train.prismriver.studio;

import willow.train.prismriver.api.AudioConfig;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.profile.ProfileLoader;
import willow.train.prismriver.runtime.PrismriverEngine;
import java.io.IOException;

/** Matched full renders, with exactly one group removed. Measure changes in short windows
 * so a brief roof whistle cannot hide in a quiet average over the entire pass. */
public final class StudioPassBalance {
    private static final int SR = 48000;
    private static final float SPEED = 350 / 3.6f;
    private static final int WINDOW = SR / 20;
    private enum Mix { FULL, NO_GAPS, NO_ROOF, NO_ACCENT }

    private static float[] pass(String model, float distance, Mix mix) throws IOException {
        var original = ProfileLoader.loadBuiltin(model);
        var p = ProfileLoader.fromJson(ProfileLoader.toJson(original));
        if (p.exterior.exteriorGapGain != original.exterior.exteriorGapGain
                || p.exterior.exteriorPantographGain != original.exterior.exteriorPantographGain
                || p.exterior.exteriorEndPassModulationDepth != original.exterior.exteriorEndPassModulationDepth
                || p.getAero("crh380al_pantograph_aero").vortexGain != original.getAero("crh380al_pantograph_aero").vortexGain)
            throw new AssertionError("Pass-by tuning lost in preset round trip");
        var graph = VehicleAcousticGraph.buildFormation(p);
        if (mix == Mix.NO_GAPS) p.exterior.exteriorGapGain = 0;
        if (mix == Mix.NO_ACCENT) p.exterior.exteriorCarPassModulationDepth = 0;
        var engine = new PrismriverEngine(AudioConfig.defaults(), p, graph, 1001L);
        var s = new StudioSimulator(engine, graph);
        s.setScenario(distance < 10 ? StudioSimulator.Scenario.PLATFORM_HIGH_FLYBY : StudioSimulator.Scenario.FLYBY_350);
        s.listenerExtZ = distance;
        s.trainHeadX = -140;
        if (mix == Mix.NO_ROOF) p.exterior.exteriorPantographGain = 0;
        int frames = (int) ((graph.getSnapshot().trainLength + 180) * SR / SPEED);
        float[] out = new float[2 * frames], block = new float[512];
        for (int i = 0; i < frames; i += 256) {
            s.stepAndPublish(i == 0 ? 0 : 256f / SR);
            engine.renderBlock(block, 256);
            System.arraycopy(block, 0, out, 2 * i, Math.min(512, out.length - 2 * i));
        }
        return out;
    }

    private static void compare(String model, float distance) throws IOException {
        float[] full = pass(model, distance, Mix.FULL);
        for (Mix mix : new Mix[]{Mix.NO_GAPS, Mix.NO_ROOF, Mix.NO_ACCENT}) {
            float[] rest = pass(model, distance, mix);
            double peakRise = 0, peakFraction = 0, sumDiff = 0, sumRest = 0;
            for (int start = (int) (155 * SR / SPEED); start < full.length / 2 - 65 * SR / SPEED; start += WINDOW / 4) {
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

    static void verify() throws IOException {
        compare("crh380a", 6.5f);
        compare("crh380al", 25);
    }
}
