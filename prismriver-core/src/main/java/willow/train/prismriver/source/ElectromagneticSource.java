package willow.train.prismriver.source;

import willow.train.prismriver.api.ModulationMode;
import willow.train.prismriver.api.TractionMode;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.dsp.OscillatorBank;
import willow.train.prismriver.physics.MotorState;
import willow.train.prismriver.profile.ModulationStageProfile;
import willow.train.prismriver.profile.MotorAcousticProfile;
import willow.train.prismriver.profile.ResonancePeakProfile;

import java.util.List;

/**
 * Parametric traction motor & VVVF electromagnetic sound synthesizer (Section 4.1).
 * Implements:
 * - State-driven 4-stage (or N-stage) PWM modulation state machine with hysteresis & crossfade
 * - Motor-state fundamental + electromagnetic harmonics + async/sync PWM sideband table
 * - Load-dependent amplitude (torque/flux) including zero-speed hold & regen braking
 * - 2-3 continuous-state structural Biquad resonance peaks
 */
public final class ElectromagneticSource {

    private static final int MAX_RESONANCES = 4;

    private final OscillatorBank oscBank;
    private final NoiseGenerator noise;
    private final BiquadFilter[] resonanceFilters = new BiquadFilter[MAX_RESONANCES];
    private final BiquadFilter noiseBandpass = new BiquadFilter();
    private final SpectralFrame spectralFrame = new SpectralFrame();

    // Modulation stage state machine with smooth crossfade
    private MotorAcousticProfile lastProfile = null;
    private int currentStageIdx = -1;
    private int prevStageIdx = -1;
    private float stageBlend = 1.0f; // 0 -> prevStage, 1 -> currentStage
    private float excitationEnv = 0.0f;
    // Observation only. Each crossfade bank can contain a pure carrier.
    private final int[] carrierSlots = {-1, -1};
    private float carrierDrift, driftTarget, windingMotion;
    private final BiquadFilter windingBand = new BiquadFilter();
    private float smoothedLoad, lastExcitedHz;
    private final NoiseGenerator driftNoise;

    public ElectromagneticSource(long seed) {
        this.oscBank = new OscillatorBank(3 * SpectralFrame.MAX_PARTIALS, seed);
        driftNoise = new NoiseGenerator(seed ^ 0x2B558AB1L);
        this.noise = new NoiseGenerator(seed ^ 0x5A3C91E7L);
        for (int i = 0; i < MAX_RESONANCES; i++) {
            resonanceFilters[i] = new BiquadFilter();
        }
    }

    public SpectralFrame getLastSpectralFrame() {
        return spectralFrame;
    }

    public String getActiveStageId() {
        return spectralFrame.activeStageId;
    }

    /**
     * Evaluates modulation stage hysteresis and populates {@link SpectralFrame} for this block.
     * Zero heap allocation.
     */
    public SpectralFrame evaluateSpectrum(MotorAcousticProfile profile, MotorState state,
                                          float blockDurationSeconds) {
        spectralFrame.clear();
        carrierSlots[0] = carrierSlots[1] = -1;
        if (profile == null || state == null) {
            spectralFrame.activeStageId = "OFF";
            spectralFrame.activeStageIndex = -1;
            return spectralFrame;
        }
        if (profile != lastProfile) {
            lastProfile = profile;
            currentStageIdx = -1;
            prevStageIdx = -1;
            stageBlend = 1.0f;
        }

        boolean excited = state.tractionMode == TractionMode.TRACTION
                || state.tractionMode == TractionMode.REGEN_BRAKING
                || state.tractionMode == TractionMode.HOLD_EXCITED;

        float targetExc = excited ? 1.0f : 0.0f;
        // The flux floor can keep a carrier ringing until the inverter turns off.
        // Follow the fading braking current before that cut, leaving standstill hold independent.
        if (state.tractionMode == TractionMode.REGEN_BRAKING) {
            float current = FastMath.clamp(Math.abs(state.torqueNormalized) / .32f, 0, 1);
            targetExc *= current * (2 - current);
        }
        // Smooth excitation envelope (~35 ms attack/release) to avoid clicks on traction/coasting transitions
        float envCoeff = 1.0f - (float) Math.exp(-blockDurationSeconds / (excited ? .035f : .050f));
        excitationEnv += (targetExc - excitationEnv) * envCoeff;
        if (!excited && excitationEnv < 1.0e-3f) {
            excitationEnv = 0.0f;
            spectralFrame.activeStageId = state.tractionMode.name();
            spectralFrame.activeStageIndex = -1;
            return spectralFrame;
        }

        float fFund = profile.fundamentalFromMotorState
                ? Math.max(0.5f, state.statorFreqHz)
                : Math.max(0.5f, (state.mechanicalRpm / 60.0f) * profile.polePairs);
        // On current cut, ring down at the last excited pitch instead of sweeping to zero.
        if (excited) lastExcitedHz = fFund;
        else if (lastExcitedHz > 0) fFund = lastExcitedHz;
        spectralFrame.fundamentalHz = fFund;

        // Compute load-dependent acoustic excitation
        float loadFactor = 1.0f;
        if (profile.loadDependentAmplitude) {
            float loadMetric = Math.abs(state.torqueNormalized) * 0.8f + state.fluxNormalized * 0.2f;
            smoothedLoad += (loadMetric - smoothedLoad) * (1 - (float) Math.exp(-blockDurationSeconds / .045f));
            loadMetric = smoothedLoad;
            loadMetric = FastMath.clamp(loadMetric, 0.0f, 1.0f);
            float shaped = (float) Math.pow(loadMetric, profile.loadExponent);
            loadFactor = FastMath.lerp(profile.loadAmplitudeMin, profile.loadAmplitudeMax, shaped);
        }
        // Subtle regen braking timbral weight (negative slip slightly shifts stress distribution)
        float modeWeight = (state.tractionMode == TractionMode.REGEN_BRAKING) ? 0.94f : 1.0f;
        float globalGain = profile.masterGain * loadFactor * modeWeight * excitationEnv;
        // Reduce continuous carrier fatigue at cruise, with a smooth handoff to rolling noise.
        float speedRatio = Math.abs(state.speedMps) / 39f;
        globalGain /= 1 + 0.38f * speedRatio * speedRatio;

        // Update modulation stage state machine with hysteresis
        List<ModulationStageProfile> stages = profile.modulationStages;
        int stageCount = stages.size();
        if (stageCount > 0) {
            if (currentStageIdx >= stageCount) currentStageIdx = -1;
            if (prevStageIdx >= stageCount) prevStageIdx = -1;
            int nextStage = resolveStageWithHysteresis(stages, currentStageIdx, fFund);
            if (currentStageIdx < 0) {
                currentStageIdx = nextStage;
                prevStageIdx = nextStage;
                stageBlend = 1.0f;
            } else if (nextStage != currentStageIdx) {
                prevStageIdx = currentStageIdx;
                currentStageIdx = nextStage;
                stageBlend = 0.0f;
            }
            if (stageBlend < 1.0f) {
                float transSec = Math.max(0.008f, stages.get(currentStageIdx).transitionMs * 0.001f);
                stageBlend = Math.min(1.0f, stageBlend + blockDurationSeconds / transSec);
            }
            spectralFrame.activeStageId = excited ? stages.get(currentStageIdx).id : state.tractionMode.name();
            spectralFrame.activeStageIndex = excited ? currentStageIdx : -1;
        } else {
            spectralFrame.activeStageId = excited ? "DIRECT" : state.tractionMode.name();
            spectralFrame.activeStageIndex = -1;
        }

        // 1. Base electromagnetic harmonics
        if (profile.harmonicOscillators) {
            List<MotorAcousticProfile.HarmonicEntry> harms = profile.baseHarmonics;
            for (int i = 0; i < harms.size(); i++) {
                MotorAcousticProfile.HarmonicEntry h = harms.get(i);
                float freq = fFund * h.order;
                float orderGain = state.tractionMode == TractionMode.REGEN_BRAKING && h.order <= 2 ? 1.26f : 1;
                spectralFrame.addPartial(i, freq, h.amplitude * globalGain * orderGain);
            }
        }

        // 2. PWM modulation sideband components (with smooth crossfade during stage transitions)
        // Independent, non-periodic carrier wandering on each motor.
        float driftRate = 1 - (float) Math.exp(-blockDurationSeconds / .085f);
        driftTarget += (driftNoise.nextWhite() - driftTarget) * driftRate;
        carrierDrift += (driftTarget - carrierDrift) * driftRate;

        if (!stages.isEmpty() && currentStageIdx >= 0) {
            if (stageBlend < 0.999f && prevStageIdx >= 0 && prevStageIdx != currentStageIdx) {
                float wPrev = (float) Math.cos(stageBlend * FastMath.PI * 0.5f);
                float wCurr = (float) Math.sin(stageBlend * FastMath.PI * 0.5f);
                appendStagePartials(stages.get(prevStageIdx), prevStageIdx, fFund, globalGain * wPrev);
                appendStagePartials(stages.get(currentStageIdx), currentStageIdx, fFund, globalGain * wCurr);
            } else {
                appendStagePartials(stages.get(currentStageIdx), currentStageIdx, fFund, globalGain);
            }
        }

        // 3. Broadband electromagnetic / slot-ripple noise floor
        spectralFrame.broadbandGain = profile.broadbandNoiseGain * globalGain;
        return spectralFrame;
    }

    private void appendStagePartials(ModulationStageProfile stage, int stageIndex, float fFund, float gain) {
        if (gain < 1.0e-5f) return;
        // During launch several carrier sidebands fall inside one narrow auditory band.
        // Ease that cluster in as the sidebands separate, keeping their pitch trajectories.
        float separation = FastMath.clamp(fFund / 32, 0, 1);
        float stageG = gain * stage.stageGain * (.68f + .32f * separation * (2 - separation));
        float carrier = stage.carrierAt(fFund);
        if (stage.mode == ModulationMode.ASYNCHRONOUS && stage.carrierSpreadHz > 0.0f) {
            carrier += stage.carrierSpreadHz * carrierDrift * 2.8f;
        }
        List<ModulationStageProfile.SidebandEntry> sbs = stage.sidebands;
        for (int i = 0; i < sbs.size(); i++) {
            ModulationStageProfile.SidebandEntry sb = sbs.get(i);
            float freq;
            if (stage.mode == ModulationMode.ASYNCHRONOUS) {
                freq = Math.abs(sb.carrierMultiplier * carrier + sb.fundamentalMultiplier * fFund);
            } else {
                // Synchronous pulse ratio mode: harmonics locked to fundamental orders
                float effectiveOrder = sb.carrierMultiplier * stage.annotatedPulseRatio + sb.fundamentalMultiplier;
                freq = Math.abs(effectiveOrder * fFund);
            }
            // Interleaved banks retain the phase of the incoming stage after the old one fades.
            int slot = SpectralFrame.MAX_PARTIALS * (1 + (stageIndex & 1)) + i;
            float brightness = 1 / (1 + freq * freq / 5_760_000f);
            spectralFrame.addPartial(slot, freq, sb.amplitude * stageG * brightness);
            if (stage.mode == ModulationMode.ASYNCHRONOUS &&
                    sb.carrierMultiplier == 1 && sb.fundamentalMultiplier == 0) {
                carrierSlots[stageIndex & 1] = slot;
            }
        }
    }

    private static int resolveStageWithHysteresis(List<ModulationStageProfile> stages, int current, float fFund) {
        int n = stages.size();
        if (current < 0 || current >= n) {
            int chosen = 0;
            for (int i = 0; i < n; i++) {
                if (fFund >= stages.get(i).enterFreqHz) {
                    chosen = i;
                }
            }
            return chosen;
        }
        // Step up if exceeding next stage's enter threshold
        while (current + 1 < n && fFund >= stages.get(current + 1).enterFreqHz) {
            current++;
        }
        // Step down if dropping below current stage's exit threshold
        while (current > 0 && fFund < stages.get(current).exitFreqHz) {
            current--;
        }
        return current;
    }

    /**
     * Synthesizes one mono block into outBuffer[0..frames-1] (overwrites outBuffer).
     */
    public void renderBlock(MotorAcousticProfile profile, MotorState state,
                            float[] outBuffer, int frames, float sampleRate,
                            float dopplerFactor) {
        renderBlock(profile, state, outBuffer, frames, sampleRate, dopplerFactor, null);
    }

    /** Optionally observe the existing carrier waveforms for the acoustic transfer. */
    public void renderBlock(MotorAcousticProfile profile, MotorState state,
                            float[] outBuffer, int frames, float sampleRate, float dopplerFactor,
                            OscillatorBank.Tap[] carrierTaps) {
        for (int i = 0; i < frames; i++) outBuffer[i] = 0.0f;

        float blockDur = frames / sampleRate;
        evaluateSpectrum(profile, state, blockDur);

        oscBank.clearTargets();
        for (int i = 0; i < spectralFrame.count; i++) {
            oscBank.setTarget(spectralFrame.slots[i], spectralFrame.freqs[i] * dopplerFactor, spectralFrame.amps[i], sampleRate);
        }
        if (carrierTaps != null) {
            for (int i = 0; i < carrierTaps.length; i++) {
                carrierTaps[i].slot = i < carrierSlots.length ? carrierSlots[i] : -1;
            }
        }
        oscBank.renderAdd(outBuffer, frames, sampleRate, carrierTaps);

        // Add spectrally shaped electromagnetic broadband noise
        if (spectralFrame.broadbandGain > 1.0e-5f) {
            float centerHz = FastMath.clamp(800.0f + spectralFrame.fundamentalHz * 8.0f * dopplerFactor, 400.0f, 5500.0f);
            noiseBandpass.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, centerHz, 1.1f, 0.0f);
            float ng = spectralFrame.broadbandGain;
            // Shallow, non-periodic amplitude fluctuations around the existing electrical
            // orders. The same forcing excites the lower, wider stator band.
            float stator = FastMath.clamp((355 + 3 * spectralFrame.fundamentalHz) * dopplerFactor, 250, 2500);
            windingBand.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, stator, .95f, 0);
            float follow = 1 - (float) Math.exp(-FastMath.TWO_PI * 54 / sampleRate);
            float depth = Math.min(1, ng * 180);
            for (int i = 0; i < frames; i++) {
                float excitation = noise.nextWhite();
                windingMotion += follow * (excitation - windingMotion);
                float ripple = FastMath.clamp(3.2f * windingMotion, -.26f, .26f);
                float texture = 1.65f * noiseBandpass.processSample(excitation)
                        + 2.4f * windingBand.processSample(noise.nextPink() + excitation);
                outBuffer[i] = outBuffer[i] * (1 + depth * ripple) + texture * ng;
            }
            windingBand.flushState();
            noiseBandpass.flushState();
        }

        // Apply structural resonance Biquad filter cascade (2-3 peaks)
        if (profile != null && profile.resonanceFilters) {
            List<ResonancePeakProfile> peaks = profile.resonancePeaks;
            int count = Math.min(MAX_RESONANCES, peaks.size());
            for (int r = 0; r < count; r++) {
                ResonancePeakProfile rp = peaks.get(r);
                resonanceFilters[r].configure(BiquadFilter.FilterType.PEAKING, sampleRate,
                        rp.centerFreqHz * dopplerFactor, rp.q, rp.gainDb);
                resonanceFilters[r].processBlockInPlace(outBuffer, frames);
            }
        }
    }
}
