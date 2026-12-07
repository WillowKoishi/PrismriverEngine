package willow.train.prismriver.physics;

/**
 * Per-bogie runtime spatial & mechanical state stored inside pre-allocated AudioSnapshot slots.
 */
public final class BogieRuntimeState {
    public int bogieIndex;
    public int carriageIndex;
    public String bogieProfileId;
    public String driveGroupId;
    public boolean powered;
    public boolean active;
    public float x, y, z;
    public float vx, vy, vz;
    public final MotorState motor = new MotorState();

    public void copyFrom(BogieRuntimeState src) {
        this.bogieIndex = src.bogieIndex;
        this.carriageIndex = src.carriageIndex;
        this.bogieProfileId = src.bogieProfileId;
        this.driveGroupId = src.driveGroupId;
        this.powered = src.powered;
        this.active = src.active;
        this.x = src.x; this.y = src.y; this.z = src.z;
        this.vx = src.vx; this.vy = src.vy; this.vz = src.vz;
        this.motor.copyFrom(src.motor);
    }
}
