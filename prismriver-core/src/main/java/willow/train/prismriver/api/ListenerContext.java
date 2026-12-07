package willow.train.prismriver.api;

/**
 * Reusable listener spatial and acoustic context struct (zero-allocation copyable).
 */
public final class ListenerContext {
    public float x, y, z;
    public float vx, vy, vz;
    public float forwardX = 1.0f, forwardY = 0.0f, forwardZ = 0.0f;
    public float upX = 0.0f, upY = 1.0f, upZ = 0.0f;
    public float ambientWindX, ambientWindY, ambientWindZ;
    public EnvironmentType environmentType = EnvironmentType.VIADUCT;
    public ListenerType type = ListenerType.PASSENGER_CABIN;
    public int carriageIndex = 0;
    public String carriageId = "car_0";

    public void copyFrom(ListenerContext src) {
        this.x = src.x;
        this.y = src.y;
        this.z = src.z;
        this.vx = src.vx;
        this.vy = src.vy;
        this.vz = src.vz;
        this.forwardX = src.forwardX;
        this.forwardY = src.forwardY;
        this.forwardZ = src.forwardZ;
        this.upX = src.upX;
        this.upY = src.upY;
        this.upZ = src.upZ;
        this.ambientWindX = src.ambientWindX;
        this.ambientWindY = src.ambientWindY;
        this.ambientWindZ = src.ambientWindZ;
        this.environmentType = src.environmentType;
        this.type = src.type;
        this.carriageIndex = src.carriageIndex;
        this.carriageId = src.carriageId;
    }

    public void setPosition(float x, float y, float z) {
        this.x = x;
        this.y = y;
        this.z = z;
    }

    public void setVelocity(float vx, float vy, float vz) {
        this.vx = vx;
        this.vy = vy;
        this.vz = vz;
    }

    public void setAmbientWind(float wx, float wy, float wz) {
        this.ambientWindX = wx;
        this.ambientWindY = wy;
        this.ambientWindZ = wz;
    }

    public float ambientWindSpeedMps() {
        return (float) Math.sqrt(ambientWindX * ambientWindX + ambientWindY * ambientWindY + ambientWindZ * ambientWindZ);
    }

    public void setOrientation(float fx, float fy, float fz, float ux, float uy, float uz) {
        float flen = (float) Math.sqrt(fx * fx + fy * fy + fz * fz);
        if (flen > 1e-6f) {
            this.forwardX = fx / flen;
            this.forwardY = fy / flen;
            this.forwardZ = fz / flen;
        }
        float ulen = (float) Math.sqrt(ux * ux + uy * uy + uz * uz);
        if (ulen > 1e-6f) {
            this.upX = ux / ulen;
            this.upY = uy / ulen;
            this.upZ = uz / ulen;
        }
    }
}
