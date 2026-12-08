package willow.train.prismriver.physics;

/** Per-carriage equipment state; separate from bogies to avoid repeating a single valve. */
public final class BrakeActuatorRuntimeState {
    public static final int INTAKE_FLOW = 1, EXHAUST_FLOW = 2, CYLINDER_PRESSURE = 4;
    public boolean valid;
    public int validMask;
    public String brakeProfileId;
    public float intakeFlowNormalized, exhaustFlowNormalized, cylinderGaugePa;

    public void reset() {
        valid = false; validMask = 0; brakeProfileId = null;
        intakeFlowNormalized = exhaustFlowNormalized = cylinderGaugePa = 0;
    }
    public void copyFrom(BrakeActuatorRuntimeState s) {
        valid = s.valid; validMask = s.validMask; brakeProfileId = s.brakeProfileId;
        intakeFlowNormalized = s.intakeFlowNormalized; exhaustFlowNormalized = s.exhaustFlowNormalized;
        cylinderGaugePa = s.cylinderGaugePa;
    }
}
