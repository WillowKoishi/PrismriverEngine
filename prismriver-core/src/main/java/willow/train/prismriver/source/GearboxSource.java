package willow.train.prismriver.source;

import willow.train.prismriver.api.TractionMode;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.OscillatorBank;
import willow.train.prismriver.physics.MotorState;
import willow.train.prismriver.profile.GearboxAcousticProfile;

/**
 * Parametric helical/spur traction gearbox sound synthesizer (Section 4.2).
 * Derives mesh frequency directly from pinion tooth count and shaft rotational speed,
 * modulated by transmitted torque load (unloads naturally during coasting).
 */
public final class GearboxSource {

    private final OscillatorBank oscBank;
    private final BiquadFilter housingResonance = new BiquadFilter();
    private float smoothedLoad = 0.0f;

    public GearboxSource(long seed) {
        this.oscBank = new OscillatorBank(5, seed);
    }

    public void renderBlock(GearboxAcousticProfile profile, MotorState state,
                            float[] outBuffer, int frames, float sampleRate, float dopplerFactor) {
        for (int i = 0; i < frames; i++) outBuffer[i] = 0.0f;
        if (profile == null || state == null || state.mechanicalRpm < 4.0f) return;

        float shaftHz = state.mechanicalRpm / 60.0f;
        float meshHz = shaftHz * profile.pinionTeeth;

        float rawLoad = (state.tractionMode == TractionMode.COASTING || state.tractionMode == TractionMode.OFF)
                ? 0.0f
                : Math.abs(state.torqueNormalized);
        float targetLoad = FastMath.lerp(profile.loadGainMin, profile.loadGainMax, FastMath.clamp(rawLoad, 0.0f, 1.0f));
        float alpha = 1.0f - (float) Math.exp(-(frames / sampleRate) / 0.045f);
        smoothedLoad += (targetLoad - smoothedLoad) * alpha;

        float speedRamp = FastMath.clamp(state.speedMps / 12.0f, 0.0f, 1.0f);
        float gain = profile.masterGain * smoothedLoad * speedRamp / (1 + meshHz * meshHz / 3_600_000);
        // Two shallow shaft-order sidebands broaden the mesh tone under load.

        oscBank.clearTargets();
        oscBank.setTarget(0, meshHz * dopplerFactor, profile.harmonic1Gain * gain, sampleRate);
        oscBank.setTarget(1, meshHz * 2.0f * dopplerFactor, profile.harmonic2Gain * gain, sampleRate);
        oscBank.setTarget(2, meshHz * 3.0f * dopplerFactor, profile.harmonic3Gain * gain, sampleRate);
        float skirt = gain * profile.harmonic1Gain * rawLoad * 0.12f;
        oscBank.setTarget(3, (meshHz - shaftHz) * dopplerFactor, skirt, sampleRate);
        oscBank.setTarget(4, (meshHz + shaftHz) * dopplerFactor, skirt, sampleRate);
        oscBank.renderAdd(outBuffer, frames, sampleRate);

        housingResonance.configure(BiquadFilter.FilterType.PEAKING, sampleRate,
                profile.housingResonanceHz * dopplerFactor, profile.housingResonanceQ, profile.housingResonanceDb);
        housingResonance.processBlockInPlace(outBuffer, frames);
    }
}
