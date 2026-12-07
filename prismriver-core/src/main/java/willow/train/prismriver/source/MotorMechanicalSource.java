package willow.train.prismriver.source;

import willow.train.prismriver.api.TractionMode;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.dsp.OscillatorBank;
import willow.train.prismriver.physics.MotorState;
import willow.train.prismriver.profile.MechanicalAcousticProfile;

/**
 * Enriched mechanical acoustics synthesizer (Section 4.2 + v0.2.1):
 * - Rotor unbalance (1x / 2x shaft freq)
 * - Rolling-element bearing order tones + mechanical whir
 * - Secondary air-spring / bogie suspension low-frequency structural rumble
 * - Traction motor cooling blower (airflow + blade-pass hum)
 */
public final class MotorMechanicalSource {

    private final OscillatorBank oscBank;
    private final NoiseGenerator noise;
    private final BiquadFilter whirFilter = new BiquadFilter();
    private final BiquadFilter suspensionLp = new BiquadFilter();
    private final BiquadFilter blowerBp = new BiquadFilter();
    private float blowerPhase = 0.0f;
    private float smoothedBlower = 0.0f;

    public MotorMechanicalSource(long seed) {
        this.oscBank = new OscillatorBank(6, seed);
        this.noise = new NoiseGenerator(seed ^ 0x19F4A23BL);
    }

    public void renderBlock(MechanicalAcousticProfile profile, MotorState state,
                            float[] outBuffer, int frames, float sampleRate, float dopplerFactor) {
        renderBlock(profile, state, true, outBuffer, frames, sampleRate, dopplerFactor);
    }

    public void renderBlock(MechanicalAcousticProfile profile, MotorState state, boolean blowerEnabled,
                            float[] outBuffer, int frames, float sampleRate, float dopplerFactor) {
        for (int i = 0; i < frames; i++) outBuffer[i] = 0.0f;
        if (profile == null || state == null) return;

        float shaftHz = state.mechanicalRpm / 60.0f;
        boolean moving = state.mechanicalRpm >= 3.0f || state.speedMps >= 0.2f;

        if (moving) {
            float speedScale = FastMath.clamp(shaftHz / 80.0f, 0.0f, 1.4f);
            float baseGain = profile.masterGain * speedScale;

            oscBank.clearTargets();
            oscBank.setTarget(0, shaftHz * dopplerFactor, profile.rotorUnbalanceGain * baseGain, sampleRate);
            oscBank.setTarget(1, shaftHz * 2.0f * dopplerFactor, profile.rotorUnbalanceGain * 0.45f * baseGain, sampleRate);
            oscBank.setTarget(2, shaftHz * profile.bearingOrder1 * dopplerFactor, profile.bearingTonalGain * baseGain, sampleRate);
            oscBank.setTarget(3, shaftHz * profile.bearingOrder2 * dopplerFactor, profile.bearingTonalGain * 0.65f * baseGain, sampleRate);
            oscBank.renderAdd(outBuffer, frames, sampleRate);

            float ng = profile.mechanicalNoiseGain * baseGain;
            float suspGain = profile.suspensionRumbleGain * profile.masterGain * FastMath.clamp(state.speedMps / 45.0f, 0.0f, 1.35f);
            if (ng > 1.0e-5f || suspGain > 1.0e-5f) {
                float bpFreq = FastMath.clamp((260.0f + shaftHz * 14.0f) * dopplerFactor, 180.0f, 4500.0f);
                whirFilter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, bpFreq, 1.4f, 0.0f);
                suspensionLp.configure(BiquadFilter.FilterType.LOWPASS, sampleRate,
                        FastMath.clamp(profile.suspensionCutoffHz, 28.0f, 140.0f), 0.9f, 0.0f);
                for (int i = 0; i < frames; i++) {
                    float whir = whirFilter.processSample(noise.nextPink()) * ng;
                    float rumble = suspensionLp.processSample(noise.nextBrown() * 2.0f) * suspGain;
                    outBuffer[i] += whir + rumble;
                }
                whirFilter.flushState();
                suspensionLp.flushState();
            }
        }

        // Traction cooling blower (runs quietly at idle when enabled, ramps up with traction/braking load)
        float loadBoost = (state.tractionMode == TractionMode.TRACTION || state.tractionMode == TractionMode.REGEN_BRAKING)
                ? (0.65f + 0.35f * Math.abs(state.torqueNormalized))
                : 0.45f;
        float targetBlower = blowerEnabled ? (profile.coolingBlowerGain * loadBoost) : 0.0f;
        float alpha = 1.0f - (float) Math.exp(-(frames / sampleRate) / 0.18f);
        smoothedBlower += (targetBlower - smoothedBlower) * alpha;

        if (smoothedBlower > 1.0e-4f) {
            float bFreq = FastMath.clamp(profile.coolingBlowerFreqHz * dopplerFactor, 120.0f, 1400.0f);
            blowerBp.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, bFreq * 1.45f, 1.2f, 0.0f);
            float invSr = 1.0f / sampleRate;
            for (int i = 0; i < frames; i++) {
                blowerPhase += bFreq * invSr;
                if (blowerPhase >= 1.0f) blowerPhase -= 1.0f;
                float air = blowerBp.processSample(noise.nextPink()) * 0.78f;
                float tone = FastMath.sinTurnsUnit(blowerPhase) * 0.22f;
                outBuffer[i] += (air + tone) * smoothedBlower;
            }
            blowerBp.flushState();
        }
    }
}
