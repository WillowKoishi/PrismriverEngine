package willow.train.prismriver.source;

import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.physics.BrakeActuatorRuntimeState;
import willow.train.prismriver.profile.BrakeAcousticProfile;

/** One carriage-level pneumatic equipment voice, driven by actual flow or a bounded pressure proxy. */
public final class BrakeActuatorSource {
    private final NoiseGenerator noise;
    private final BiquadFilter filter = new BiquadFilter();
    private final BiquadFilter airBody = new BiquadFilter();
    private final float alpha;
    private final int pressureHoldSamples;
    private float envelope, target, previousPressure, pressureTarget;
    private int pressureRemaining;
    private long pressureTime = Long.MIN_VALUE;
    private boolean pressureKnown;
    public BrakeActuatorSource(int sampleRate, long seed) {
        pressureHoldSamples = Math.max(1, sampleRate / 20);
        noise = new NoiseGenerator(seed); alpha = 1 - (float) Math.exp(-1.0 / (sampleRate * .025));
        airBody.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 580, .75f, 0);
        filter.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 2950, .88f, 0);
    }
    public void reset(long seed) { noise.reset(seed); filter.resetState(); airBody.resetState(); envelope = target = 0; pressureKnown = false; pressureTime = Long.MIN_VALUE; pressureRemaining = 0; pressureTarget = 0; }
    public void prepare(BrakeActuatorRuntimeState state, BrakeAcousticProfile p, long timestamp) {
        target = 0;
        if (state == null || !state.valid || p == null || p.actuator != BrakeAcousticProfile.Actuator.PNEUMATIC) return;
        float acousticGain = Float.isFinite(p.actuatorGain) ? Math.max(0, Math.min(1, p.actuatorGain)) : 0;
        boolean flow = (state.validMask & (BrakeActuatorRuntimeState.INTAKE_FLOW | BrakeActuatorRuntimeState.EXHAUST_FLOW)) != 0;
        if (flow) {
            pressureRemaining = 0; pressureTarget = 0;
            float in = (state.validMask & BrakeActuatorRuntimeState.INTAKE_FLOW) != 0 && Float.isFinite(state.intakeFlowNormalized) ? Math.max(0, Math.min(1, state.intakeFlowNormalized)) : 0;
            float out = (state.validMask & BrakeActuatorRuntimeState.EXHAUST_FLOW) != 0 && Float.isFinite(state.exhaustFlowNormalized) ? Math.max(0, Math.min(1, state.exhaustFlowNormalized)) : 0;
            target = (out + in * .45f) * acousticGain;
        } else if ((state.validMask & BrakeActuatorRuntimeState.CYLINDER_PRESSURE) != 0 && Float.isFinite(state.cylinderGaugePa)) {
            if (timestamp != pressureTime) {
                pressureTarget = 0;
                if (pressureKnown && timestamp > pressureTime && timestamp - pressureTime < 500_000_000L) {
                    float rate = (state.cylinderGaugePa - previousPressure) / ((timestamp - pressureTime) * 1.0e-9f);
                    pressureTarget = Math.min(1, Math.abs(rate) / 200_000.0f) * (rate < 0 ? 1 : .45f) * acousticGain;
                }
                previousPressure = state.cylinderGaugePa; pressureTime = timestamp; pressureKnown = true;
                pressureRemaining = pressureHoldSamples;
            }
            target = pressureRemaining > 0 ? pressureTarget : 0;
        }
    }
    public float process() {
        if (pressureRemaining > 0 && --pressureRemaining == 0) { target = 0; pressureTarget = 0; }
        envelope += (target - envelope) * alpha * (target > envelope ? 1.6f : .42f);
        if (envelope < 1.0e-7f && target == 0) { envelope = 0; return 0; }
        float air = noise.nextWhite();
        float hiss = filter.processSample(air) * (.36f + 2.4f * Math.min(.15f, envelope));
        return (airBody.processSample(noise.nextPink() + air) * .84f + hiss) * envelope;
    }
    public boolean active() { return envelope > 1.0e-6f || target > 0; }
}
