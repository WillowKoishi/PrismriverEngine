package willow.train.prismriver.physics;

import willow.train.prismriver.api.TractionMode;

/**
 * Reusable motor & inverter runtime physics state supplied by CRH vehicle physics.
 * Decouples mechanical shaft rotation from stator electrical frequency (slip support).
 */
public final class MotorState {
    public float mechanicalRpm;
    public float statorFreqHz;
    public float slipHz;
    public float torqueNormalized;     // [-1, 1] negative = regen braking
    public float fluxNormalized;       // [0, 1] magnetic flux level
    public float modulationIndex;      // [0, 1] inverter voltage modulation index
    public float speedMps;             // linear rail speed
    public TractionMode tractionMode = TractionMode.OFF;

    public void copyFrom(MotorState src) {
        this.mechanicalRpm = src.mechanicalRpm;
        this.statorFreqHz = src.statorFreqHz;
        this.slipHz = src.slipHz;
        this.torqueNormalized = src.torqueNormalized;
        this.fluxNormalized = src.fluxNormalized;
        this.modulationIndex = src.modulationIndex;
        this.speedMps = src.speedMps;
        this.tractionMode = src.tractionMode;
    }

    /**
     * Convenience helper deriving consistent induction-motor electrical frequency from rail speed,
     * wheel diameter, gear ratio, pole pairs, torque, and nominal slip.
     */
    public void deriveFromKinematics(float railSpeedMps, float wheelDiameterMeters, float gearRatio,
                                     int polePairs, float nominalSlipHz,
                                     float torqueNorm, float fluxNorm, TractionMode mode) {
        this.speedMps = Math.max(0.0f, railSpeedMps);
        this.tractionMode = mode;
        this.torqueNormalized = Math.max(-1.0f, Math.min(1.0f, torqueNorm));
        this.fluxNormalized = Math.max(0.0f, Math.min(1.0f, fluxNorm));

        float wheelRevPerSec = this.speedMps / (float) (Math.PI * Math.max(0.1f, wheelDiameterMeters));
        float motorRevPerSec = wheelRevPerSec * gearRatio;
        this.mechanicalRpm = motorRevPerSec * 60.0f;

        if (mode == TractionMode.OFF || mode == TractionMode.COASTING) {
            this.slipHz = 0.0f;
            this.statorFreqHz = polePairs * motorRevPerSec;
            this.modulationIndex = 0.0f;
        } else if (mode == TractionMode.HOLD_EXCITED) {
            this.slipHz = nominalSlipHz * Math.max(0.25f, Math.abs(this.torqueNormalized));
            this.statorFreqHz = Math.max(0.8f, polePairs * motorRevPerSec + this.slipHz);
            this.modulationIndex = Math.min(1.0f, 0.15f + 0.25f * this.fluxNormalized);
        } else if (mode == TractionMode.REGEN_BRAKING) {
            this.slipHz = -nominalSlipHz * Math.abs(this.torqueNormalized);
            this.statorFreqHz = Math.max(0.5f, polePairs * motorRevPerSec + this.slipHz);
            this.modulationIndex = Math.min(1.0f, this.statorFreqHz / 120.0f);
        } else {
            this.slipHz = nominalSlipHz * Math.max(0.15f, Math.abs(this.torqueNormalized));
            this.statorFreqHz = Math.max(0.5f, polePairs * motorRevPerSec + this.slipHz);
            this.modulationIndex = Math.min(1.0f, this.statorFreqHz / 120.0f);
        }
    }
}
