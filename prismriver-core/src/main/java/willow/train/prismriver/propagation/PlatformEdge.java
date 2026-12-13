package willow.train.prismriver.propagation;

import willow.train.prismriver.dsp.FastMath;

/** Estimated line-of-sight attenuation at a raised platform, relative to the rail. */
public final class PlatformEdge {
    private PlatformEdge() {}

    public static float transmission(float across, float sourceHeight, float earHeight) {
        if (across <= 1.8f) return 1;
        float height = sourceHeight + (earHeight - sourceHeight) * (1.8f / across);
        // Finite aperture softens the shadow boundary. In shadow some
        // pressure still reaches the listener by diffraction.
        float u = FastMath.clamp(.5f + (height - 1.25f) / .75f, 0, 1);
        return .18f + .82f * u * u * (3 - 2 * u);
    }
}
