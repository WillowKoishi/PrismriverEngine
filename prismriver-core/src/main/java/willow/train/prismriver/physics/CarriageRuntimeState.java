package willow.train.prismriver.physics;

/**
 * Per-carriage runtime spatial state stored inside pre-allocated AudioSnapshot slots.
 */
public final class CarriageRuntimeState {
    public final BrakeActuatorRuntimeState brakeActuator = new BrakeActuatorRuntimeState();
    public int carriageIndex;
    public String carriageId;
    public String carbodyProfileId;
    public float lengthMeters = 25.0f;
    public boolean roofEquipmentActive;
    public float x, y, z;
    public float vx, vy, vz;
    public float forwardX = 1.0f, forwardY = 0.0f, forwardZ = 0.0f;

    public void copyFrom(CarriageRuntimeState src) {
        this.brakeActuator.copyFrom(src.brakeActuator);
        this.carriageIndex = src.carriageIndex;
        this.carriageId = src.carriageId;
        this.carbodyProfileId = src.carbodyProfileId;
        this.lengthMeters = src.lengthMeters;
        this.roofEquipmentActive = src.roofEquipmentActive;
        this.x = src.x; this.y = src.y; this.z = src.z;
        this.vx = src.vx; this.vy = src.vy; this.vz = src.vz;
        this.forwardX = src.forwardX; this.forwardY = src.forwardY; this.forwardZ = src.forwardZ;
    }
}
