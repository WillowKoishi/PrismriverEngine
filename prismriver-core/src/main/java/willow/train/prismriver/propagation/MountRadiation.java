package willow.train.prismriver.propagation;

import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.OscillatorBank;
import willow.train.prismriver.physics.MotorState;
import willow.train.prismriver.profile.CarbodyAcousticProfile;
import willow.train.prismriver.profile.MotorAcousticProfile;
import willow.train.prismriver.source.ElectromagneticSource;

/**
 * Estimated force at the traction equipment mounts, upstream of the bay,
 * floor and exterior paths. Two taps keep the outgoing and incoming PWM
 * stages separate. They share the actual oscillator phase, envelope and
 * Doppler of the source. No clock, pitch control or stored audio here.
 */
final class MountRadiation {
    private final OscillatorBank.Tap[] carriers;
    private float reverseLoad;

    MountRadiation(int maxFrames) {
        carriers = new OscillatorBank.Tap[]{new OscillatorBank.Tap(maxFrames), new OscillatorBank.Tap(maxFrames)};
    }

    void render(ElectromagneticSource em, MotorAcousticProfile motor, MotorState state, float[] pcm,
                int n, float rate, float pitch, CarbodyAcousticProfile body) {
        float mix = body == null ? 0 : Math.min(1, body.underframeReflection);
        em.renderBlock(motor, state, pcm, n, rate, pitch, mix > 0 ? carriers : null);
        if (!(mix > 0) || state == null || motor == null) {
            reverseLoad = 0;
            return;
        }
        // Torque reversal changes the loading of the mounts. Smooth each
        // bogie separately, including the transition back to coasting.
        float reverse = FastMath.clamp(-state.torqueNormalized / .56f, 0, 1);
        reverseLoad += (reverse - reverseLoad) * (1 - (float) Math.exp(-n / (.06f * rate)));
        if (reverseLoad < 1e-6f) reverseLoad = 0;
        for (var tap : carriers) {
            if (tap.startGain == 0 && tap.endGain == 0) continue;
            radiate(tap, pcm, n, rate, mix, pitch);
        }
    }

    // Bounded asymmetric response to the carrier. Express the polynomial in
    // terms of the normalized input so the gain can saturate independently.
    // Removing the mean prevents a step as traction engages. These weights
    // are estimates, not an identification of individual panel modes.
    private void radiate(OscillatorBank.Tap tap, float[] pcm, int n, float rate, float mix, float pitch) {
        float a = tap.startGain, step = (tap.endGain - a) / n;
        float hz = Math.max(tap.startHz, tap.endHz);
        float w2 = .68f * bandLimit(2 * hz, rate);
        // The housing response is in the emitter frame. Anti-aliasing
        // applies to the actual rendered frequency, including Doppler.
        float local = .5f * (tap.startHz + tap.endHz) / Math.max(.01f, pitch);
        float w4 = .32f * bandLimit(4 * hz, rate);
        float w5 = .12f * rollOff(5 * local) * bandLimit(5 * hz, rate);
        float w6 = (.53f + 1.96f * reverseLoad) * rollOff(6 * local) * bandLimit(6 * hz, rate);
        float w7 = (.14f + 1.30f * reverseLoad) * rollOff(7 * local) * bandLimit(7 * hz, rate);
        float w8 = (.45f + 1.42f * reverseLoad) * rollOff(8 * local) * bandLimit(8 * hz, rate);
        for (int i = 0; i < n; i++, a += step) {
            float x = tap.unit[i];
            float h2 = 1 - 2 * x * x;
            float h4 = 2 * h2 * h2 - 1;
            float h6 = 2 * h2 * h4 - h2;
            float h8 = 2 * h4 * h4 - 1;
            float h5 = x * (1 + 2 * (h2 + h4));
            float h7 = h5 + 2 * x * h6;
            float pressure = mix * 21 * a / (1 + 44 * a);
            pcm[i] += pressure * (w2 * h2 - w4 * h4 + w5 * h5 + w6 * h6 - w7 * h7 - w8 * h8);
        }
    }

    // Smooth radiation loss only. A persistent narrow line at the station
    // is not evidence for a fixed resonance of the moving train.
    private static float rollOff(float hz) {
        float r = hz / 3400;
        float r2 = r * r;
        return 1 / (1 + r2 * r2 * r2);
    }

    private static float bandLimit(float hz, float rate) {
        return FastMath.clamp((.46f * rate - hz) / (.08f * rate), 0, 1);
    }
}
