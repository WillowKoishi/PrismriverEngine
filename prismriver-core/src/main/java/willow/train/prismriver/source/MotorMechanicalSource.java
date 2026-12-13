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
    private final BiquadFilter duct = new BiquadFilter();
    private final float fanTrim;
    private float blowerPhase, bladeSpeed = .88f, flow;
    private float smoothedBlower = 0.0f;

    public MotorMechanicalSource(long seed) {
        this.oscBank = new OscillatorBank(6, seed);
        this.noise = new NoiseGenerator(seed ^ 0x19F4A23BL);
        // Separate fans never start with the same blade position or precisely the same rpm.
        blowerPhase = .5f * (1 + noise.nextWhite());
        fanTrim = 1 + .019f * noise.nextWhite();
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
        float targetSpeed = blowerEnabled ? .78f + .22f * loadBoost : .55f;
        float blockTime = frames / sampleRate;
        float inertia = targetSpeed > bladeSpeed ? .48f : 1.05f;
        float nextSpeed = bladeSpeed + (targetSpeed - bladeSpeed) * (1 - (float) Math.exp(-blockTime / inertia));
        float nextGain = smoothedBlower + (targetBlower - smoothedBlower) *
                (1 - (float) Math.exp(-blockTime / (blowerEnabled ? .17f : .34f)));

        if (Math.max(nextGain, smoothedBlower) > 1.0e-5f) {
            float nominal = FastMath.clamp(profile.coolingBlowerFreqHz * dopplerFactor, 120, 1400) * fanTrim;
            float bFreq = nominal * nextSpeed;
            blowerBp.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, bFreq * 1.85f, .84f, 0);
            duct.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, bFreq * .68f, .91f, 0);
            float flowRate = 1 - (float) Math.exp(-FastMath.TWO_PI * 9 / sampleRate);
            float pitchStep = (nextSpeed - bladeSpeed) / frames;
            float gainStep = (nextGain - smoothedBlower) / frames;
            for (int i = 0; i < frames; i++) {
                float air = noise.nextWhite();
                flow += flowRate * (air - flow);
                blowerPhase += nominal * (bladeSpeed + pitchStep * i) * (1 + .08f * flow) / sampleRate;
                if (blowerPhase >= 1) blowerPhase -= 1;
                float blade = FastMath.sinTurnsUnit(blowerPhase);
                float rush = .81f * blowerBp.processSample(air) + .84f * duct.processSample(noise.nextPink());
                float hum = blade * .041f + FastMath.sinTurns(2 * blowerPhase) * .009f;
                outBuffer[i] += (rush * (1 + .11f * blade) + hum) * (smoothedBlower + gainStep * i);
            }
            blowerBp.flushState();
            duct.flushState();
        }
        smoothedBlower = nextGain;
        bladeSpeed = nextSpeed;
    }
}
