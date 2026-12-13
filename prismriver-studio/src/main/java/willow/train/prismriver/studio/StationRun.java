package willow.train.prismriver.studio;

import willow.train.prismriver.graph.VehicleAcousticGraph.TopologySnapshot;

/**
 * Level-track estimates for the Studio demos only. All forces are in N and all
 * speeds in m/s unless labelled otherwise. See docs/CRH380A.md for sources.
 * This class never sets an electrical frequency, a sound level or a PWM stage.
 */
final class StationRun {
    static final float RELEASE_END = 1.2f;
    static final float ENTRY_MPS = 20;
    static final int STOP_SECONDS = 40;
    static final float STOP_DISTANCE = .5f * ENTRY_MPS * STOP_SECONDS;
    private static final float BRAKE_RAMP = 1.2f;
    private static final float BRAKE_ACCEL = ENTRY_MPS / (STOP_SECONDS - BRAKE_RAMP);

    // Approximate 380AL traction envelope scaled per driven axle for the 380A.
    // 90% command is a scenario choice, not an inferred notch from the videos.
    private static final float AXLE_FORCE = 9280;
    private static final float COMMAND = .90f;
    private final float massKg, maxEffort, bogies;
    float acceleration, torque, residualPerBogie, frictionPerTrailerBogie;
    float arrivalMps, arrivalDistance;

    StationRun(TopologySnapshot train) {
        massKg = train.carriageCount * (train.carriageCount == 16 ? 890000f / 16 : 442000f / 8);
        bogies = Math.max(1, train.bogieCount);
        maxEffort = 2 * train.totalPoweredBogies * AXLE_FORCE;
    }

    private float resistance(float kmh) {
        return massKg * .001f * (5.2f + .038f * kmh + .00112f * kmh * kmh);
    }

    private static float available(float kmh) {
        if (kmh <= 50) return 1;
        if (kmh < 167) return 1 - .6693f * (kmh - 50) / 520;
        return (20475f * 3.6f / 520) / kmh;
    }

    void depart(float kmh, double elapsed) {
        float t = Math.min(1, Math.max(0, (float) (elapsed - RELEASE_END) / 1.8f));
        float ramp = t * t * (3 - 2 * t);
        float drag = resistance(kmh);
        float preload = Math.min(.14f * maxEffort, drag);
        float effort = preload + (COMMAND * maxEffort * available(kmh) - preload) * ramp;
        torque = maxEffort > 0 ? effort / maxEffort : 0;
        acceleration = Math.max(0, (effort - drag) / (1.06f * massKg));
    }

    // Use the same force law for the offline render duration and the live run.
    int departureSeconds(float distance, float soundSpeed, float range) {
        double x = 0;
        float v = 0;
        if (COMMAND * maxEffort <= resistance(0)) return 8;
        int step = 0;
        while (x < distance) {
            depart(v * 3.6f, (step + .5) / 50);
            float next = Math.min(50, v + acceleration / 50);
            x += (v + next) / 100;
            v = next;
            step++;
        }
        return (int) Math.ceil(step / 50.0 + range / soundSpeed + 1);
    }

    // Symmetric brake application and release. Integrate the acceleration
    // analytically so the stop position is independent of frame rate.
    void approach(double elapsed) {
        double t = Math.max(0, Math.min(STOP_SECONDS, elapsed));
        double u = Math.min(t, STOP_SECONDS - t);
        double dv, lostDistance;
        if (u < BRAKE_RAMP) {
            dv = BRAKE_ACCEL * u * u / (2 * BRAKE_RAMP);
            lostDistance = dv * u / 3;
        } else {
            dv = BRAKE_ACCEL * (u - BRAKE_RAMP / 2);
            lostDistance = BRAKE_ACCEL * (.5 * u * (u - BRAKE_RAMP) + BRAKE_RAMP * BRAKE_RAMP / 6);
        }
        boolean first = t <= STOP_SECONDS / 2;
        arrivalMps = (float) (first ? ENTRY_MPS - dv : dv);
        arrivalDistance = (float) (first ? ENTRY_MPS * u - lostDistance : STOP_DISTANCE - lostDistance);
        brake(arrivalMps * 3.6f, BRAKE_ACCEL * (float) Math.min(1, u / BRAKE_RAMP));
    }

    void brake(float kmh, float deceleration) {
        acceleration = -deceleration;
        float demand = kmh > 0 ? Math.max(0, 1.06f * massKg * deceleration - resistance(kmh)) : 0;
        float share = Math.min(1, Math.max(0, (kmh - 4) / 28));
        share = .88f * share * share * (3 - 2 * share);
        // Equal demand per bogie. Only powered bogies can supply electric braking.
        frictionPerTrailerBogie = demand / bogies;
        float electric = maxEffort > 0 ? Math.min(2 * AXLE_FORCE * available(kmh), frictionPerTrailerBogie * share) : 0;
        residualPerBogie = frictionPerTrailerBogie - electric;
        torque = -electric / (2 * AXLE_FORCE);
    }
}
