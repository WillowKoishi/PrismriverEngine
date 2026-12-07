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
    private float ditherPhase = 0.0f;

    public ElectromagneticSource(long seed) {
        this.oscBank = new OscillatorBank(SpectralFrame.MAX_PARTIALS, seed);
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
        // Smooth excitation envelope (~35 ms attack/release) to avoid clicks on traction/coasting transitions
        float envCoeff = 1.0f - (float) Math.exp(-blockDurationSeconds / 0.035f);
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
        spectralFrame.fundamentalHz = fFund;

        // Compute load-dependent acoustic excitation
        float loadFactor = 1.0f;
        if (profile.loadDependentAmplitude) {
            float loadMetric = Math.max(Math.abs(state.torqueNormalized), state.fluxNormalized * 0.65f);
            loadMetric = FastMath.clamp(loadMetric, 0.0f, 1.0f);
            float shaped = (float) Math.pow(loadMetric, profile.loadExponent);
            loadFactor = FastMath.lerp(profile.loadAmplitudeMin, profile.loadAmplitudeMax, shaped);
        }
        // Subtle regen braking timbral weight (negative slip slightly shifts stress distribution)
        float modeWeight = (state.tractionMode == TractionMode.REGEN_BRAKING) ? 0.94f : 1.0f;
        float globalGain = profile.masterGain * loadFactor * modeWeight * excitationEnv;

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
                spectralFrame.addPartial(freq, h.amplitude * globalGain);
            }
        }

        // 2. PWM modulation sideband components (with smooth crossfade during stage transitions)
        ditherPhase += blockDurationSeconds * 11.3f;
        if (ditherPhase >= 1.0f) ditherPhase -= (int) ditherPhase;

        if (!stages.isEmpty() && currentStageIdx >= 0) {
            if (stageBlend < 0.999f && prevStageIdx >= 0 && prevStageIdx != currentStageIdx) {
                float wPrev = (float) Math.cos(stageBlend * FastMath.PI * 0.5f);
                float wCurr = (float) Math.sin(stageBlend * FastMath.PI * 0.5f);
                appendStagePartials(stages.get(prevStageIdx), fFund, globalGain * wPrev);
                appendStagePartials(stages.get(currentStageIdx), fFund, globalGain * wCurr);
            } else {
                appendStagePartials(stages.get(currentStageIdx), fFund, globalGain);
            }
        }

        // 3. Broadband electromagnetic / slot-ripple noise floor
        spectralFrame.broadbandGain = profile.broadbandNoiseGain * globalGain;
        return spectralFrame;
    }

    private void appendStagePartials(ModulationStageProfile stage, float fFund, float gain) {
        if (gain < 1.0e-5f) return;
        float stageG = gain * stage.stageGain;
        float carrier = stage.annotatedCarrierHz;
        if (stage.mode == ModulationMode.ASYNCHRONOUS && stage.carrierSpreadHz > 0.0f) {
            carrier += stage.carrierSpreadHz * FastMath.sinTurns(ditherPhase);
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
            spectralFrame.addPartial(freq, sb.amplitude * stageG);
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
        for (int i = 0; i < frames; i++) outBuffer[i] = 0.0f;

        float blockDur = frames / sampleRate;
        evaluateSpectrum(profile, state, blockDur);

        oscBank.clearTargets();
        for (int i = 0; i < spectralFrame.count; i++) {
            oscBank.setTarget(i, spectralFrame.freqs[i] * dopplerFactor, spectralFrame.amps[i], sampleRate);
        }
        oscBank.renderAdd(outBuffer, frames, sampleRate);

        // Add spectrally shaped electromagnetic broadband noise
        if (spectralFrame.broadbandGain > 1.0e-5f) {
            float centerHz = FastMath.clamp(800.0f + spectralFrame.fundamentalHz * 8.0f * dopplerFactor, 400.0f, 5500.0f);
            noiseBandpass.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, centerHz, 1.1f, 0.0f);
            float ng = spectralFrame.broadbandGain;
            for (int i = 0; i < frames; i++) {
                outBuffer[i] += noiseBandpass.processSample(noise.nextWhite()) * ng;
            }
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
