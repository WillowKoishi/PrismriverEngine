package willow.train.prismriver.physics;

/** Actual bogie friction-brake inputs, never inferred from traction mode or deceleration. */
public final class BrakeRuntimeState {
    public static final int FORCE = 1, TORQUE = 2, NORMALIZED = 4, WHEEL_ANGULAR_SPEED = 8,
            TEMPERATURE = 16, ASSUME_PURE_ROLLING = 32;
    public boolean valid;
    public int validMask;
    public float frictionBrakeForceN, frictionBrakeTorqueNm, frictionNormalized;
    public float wheelAngularSpeedRadS, brakeTemperatureC;
    public boolean wheelSlideProtectionActive, parkingBrakeApplied;

    public void reset() {
        valid = false; validMask = 0; frictionBrakeForceN = frictionBrakeTorqueNm = frictionNormalized = 0;
        wheelAngularSpeedRadS = brakeTemperatureC = 0;
        wheelSlideProtectionActive = parkingBrakeApplied = false;
    }

    public void copyFrom(BrakeRuntimeState other) {
        valid = other.valid; validMask = other.validMask;
        frictionBrakeForceN = other.frictionBrakeForceN; frictionBrakeTorqueNm = other.frictionBrakeTorqueNm;
        frictionNormalized = other.frictionNormalized; wheelAngularSpeedRadS = other.wheelAngularSpeedRadS;
        brakeTemperatureC = other.brakeTemperatureC;
        wheelSlideProtectionActive = other.wheelSlideProtectionActive; parkingBrakeApplied = other.parkingBrakeApplied;
    }
}
