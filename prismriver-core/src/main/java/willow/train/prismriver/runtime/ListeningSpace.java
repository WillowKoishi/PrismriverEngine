package willow.train.prismriver.runtime;

import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerType;

/**
 * Short, asymmetric reflections of the actual movement signal. Continuous taps
 * preserve the approach in memory while the listener crosses a tunnel portal.
 */
final class ListeningSpace {
    private final float[] history;
    private final int earlyLeft, earlyRight, lateLeft, lateRight, mask;
    private final float smooth, damping;
    private int cursor;
    private float room, dark, side, wallL, wallR, level = 1;

    ListeningSpace(int rate) {
        earlyLeft = Math.round(rate * .0087f);
        earlyRight = Math.round(rate * .0126f);
        lateLeft = Math.round(rate * .0313f);
        lateRight = Math.round(rate * .0461f);
        int size = 1;
        while (size <= lateRight) size <<= 1;
        history = new float[size];
        mask = size - 1;
        smooth = 1 - (float) Math.exp(-1.0 / (.110 * rate));
        damping = 1 - (float) Math.exp(-2 * Math.PI * 2250 / rate);
    }

    void reset() {
        java.util.Arrays.fill(history, 0);
        room = dark = side = wallL = wallR = 0;
        level = 1;
    }

    void process(float[] left, float[] right, int n, ListenerType listener, EnvironmentType env,
                 boolean tuned, boolean reverb) {
        boolean enabled = tuned && reverb;
        boolean exterior = listener == ListenerType.EXTERIOR;
        float roomTarget = switch (env) {
            case TUNNEL -> exterior ? .35f : .26f;
            case STATION_PLATFORM -> exterior ? .24f : .10f;
            case NOISE_BARRIER -> .14f;
            default -> exterior ? .045f : .095f;
        };
        if (!enabled) roomTarget = 0;
        // Preserve the source dynamics. A single slow trim per listening position avoids
        // the background rising between passing cars or a compressor pumping at each axle.
        float trim = switch (listener) {
            case EXTERIOR -> 1.24f;
            case DRIVER_CAB -> 1.54f;
            case PASSENGER_CABIN -> 1.88f;
        };
        if (!exterior && env == EnvironmentType.TUNNEL) trim *= 1.32f;
        if (!tuned) trim = 1;
        float darkTarget = env == EnvironmentType.TUNNEL && enabled ? .40f : 0;
        for (int i = 0; i < n; i++) {
            level += (trim - level) * smooth;
            room += (roomTarget - room) * smooth;
            dark += (darkTarget - dark) * smooth;
            float l = left[i], r = right[i];
            float direct = .5f * (l + r);
            float first = history[(cursor - earlyLeft) & mask];
            float second = history[(cursor - earlyRight) & mask];
            float lastL = history[(cursor - lateLeft) & mask];
            float lastR = history[(cursor - lateRight) & mask];
            wallL += damping * (first + .53f * lastR - wallL);
            wallR += damping * (second + .45f * lastL - wallR);
            history[cursor] = direct + dark * (wallL + wallR) * .40f;
            cursor = (cursor + 1) & mask;
            // Behind glazing, keep a compact centre and allow the side reflections to differ.
            side += damping * (direct - side);
            float shading = dark * (side - direct);
            left[i] = level * (l + shading + room * wallL);
            right[i] = level * (r + shading + room * wallR);
        }
    }
}
