package willow.train.prismriver.propagation;

import willow.train.prismriver.api.ListenerContext;
import willow.train.prismriver.dsp.FastMath;

/**
 * Solves acoustic propagation delay (retarded emission time), effective distance,
 * radial velocity, Doppler frequency ratio, and equal-power stereo panning (Section 8).
 */
public final class RetardedTimeSolver {

    public static final class PropagationResult {
        public float retardedX, retardedY, retardedZ;
        public float distanceMeters;
        public float effectiveDistanceMeters;
        public float delaySeconds;
        public float radialVelocityMps; // positive when moving AWAY from listener
        public float dopplerFactor;     // >1 approaching, <1 receding
        public float distanceGain;
        public float lateral; // signed projection on the listener’s right axis
        public float panGainL;
        public float panGainR;
        public float airAbsorptionCutoffHz;
    }

    private RetardedTimeSolver() {}

    /**
     * Solves t_receive = t_emit + |p_src(t_emit) - p_lis| / c under constant-velocity block approximation.
     * Zero heap allocation; writes directly into {@code out}.
     */
    public static void solve(float srcX, float srcY, float srcZ,
                             float srcVx, float srcVy, float srcVz,
                             ListenerContext lis,
                             float speedOfSound,
                             float minEffectiveRadius,
                             float referenceDistance,
                             float airNearHz,
                             float airFarHz,
                             PropagationResult out) {
        float rx = srcX - lis.x;
        float ry = srcY - lis.y;
        float rz = srcZ - lis.z;

        // Solve |r - v_src * tau|^2 = (c * tau)^2 for tau >= 0
        // => (c^2 - |v_src|^2) * tau^2 + 2*(r . v_src)*tau - |r|^2 = 0
        float rSq = rx * rx + ry * ry + rz * rz;
        float vSq = srcVx * srcVx + srcVy * srcVy + srcVz * srcVz;
        float rDotV = rx * srcVx + ry * srcVy + rz * srcVz;
        float cSq = speedOfSound * speedOfSound;

        float tau;
        float a = cSq - vSq;
        if (a > 1.0f) {
            float disc = rDotV * rDotV + a * rSq;
            tau = (-rDotV + (float) Math.sqrt(Math.max(0.0f, disc))) / a;
        } else {
            tau = (float) Math.sqrt(rSq) / speedOfSound;
        }
        tau = Math.max(0.0f, tau);

        // Retarded source position at emission time t_emit = t_receive - tau
        float emX = srcX - srcVx * tau;
        float emY = srcY - srcVy * tau;
        float emZ = srcZ - srcVz * tau;

        float dx = emX - lis.x;
        float dy = emY - lis.y;
        float dz = emZ - lis.z;
        float dist = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
        float effDist = (float) Math.sqrt(dist * dist + minEffectiveRadius * minEffectiveRadius);

        // Unit vector from listener toward retarded source position
        float invDist = dist > 1.0e-4f ? (1.0f / dist) : 0.0f;
        float ux = dx * invDist;
        float uy = dy * invDist;
        float uz = dz * invDist;

        // Relative velocity along line of sight (positive = separating)
        float relVx = srcVx - lis.vx;
        float relVy = srcVy - lis.vy;
        float relVz = srcVz - lis.vz;
        float vRadial = relVx * ux + relVy * uy + relVz * uz;

        // Exact moving-source / moving-listener Doppler formula
        float vSrcRad = srcVx * ux + srcVy * uy + srcVz * uz;
        float vLisRad = lis.vx * ux + lis.vy * uy + lis.vz * uz;
        float denom = Math.max(speedOfSound * 0.15f, speedOfSound + vSrcRad);
        float numer = Math.max(speedOfSound * 0.15f, speedOfSound + vLisRad);
        float doppler = FastMath.clamp(numer / denom, 0.35f, 2.5f);

        // Listener right vector = forward x up
        float rightX = lis.forwardY * lis.upZ - lis.forwardZ * lis.upY;
        float rightY = lis.forwardZ * lis.upX - lis.forwardX * lis.upZ;
        float rightZ = lis.forwardX * lis.upY - lis.forwardY * lis.upX;
        float rightLen = (float) Math.sqrt(rightX * rightX + rightY * rightY + rightZ * rightZ);
        if (rightLen > 1.0e-5f) {
            rightX /= rightLen; rightY /= rightLen; rightZ /= rightLen;
        } else {
            rightX = 0.0f; rightY = 0.0f; rightZ = 1.0f;
        }

        // Stereo panning in [-1, 1] -> equal-power cosine/sine law
        float pan = FastMath.clamp(ux * rightX + uy * rightY + uz * rightZ, -1.0f, 1.0f);
        float angle = (pan + 1.0f) * 0.25f * FastMath.PI; // [0, pi/2]

        // Distance attenuation normalized to reference distance
        float distGain = referenceDistance / Math.max(referenceDistance * 0.25f, effDist);
        distGain = FastMath.clamp(distGain, 0.0f, 2.2f);

        // Distance-dependent air absorption low-pass cutoff
        float airT = FastMath.clamp(dist / 260.0f, 0.0f, 1.0f);
        float airCutoff = FastMath.lerp(airNearHz, airFarHz, airT);

        out.retardedX = emX;
        out.retardedY = emY;
        out.retardedZ = emZ;
        out.distanceMeters = dist;
        out.effectiveDistanceMeters = effDist;
        out.delaySeconds = tau;
        out.radialVelocityMps = vRadial;
        out.dopplerFactor = doppler;
        out.distanceGain = distGain;
        out.lateral = pan;
        out.panGainL = (float) Math.cos(angle);
        out.panGainR = (float) Math.sin(angle);
        out.airAbsorptionCutoffHz = airCutoff;
    }
}
