package willow.train.prismriver.propagation;

import willow.train.prismriver.api.ListenerContext;
import willow.train.prismriver.dsp.EarPath;

/**
 * Forward propagation for transient exterior brake signals. Schedule each
 * emission into a common stereo timeline. The delay varies with source and
 * listener motion, so no separate Doppler pitch multiplier is needed.
 * Audio thread only. One timeline per vehicle, independent of bogie count.
 */
public final class BrakePropagation {
    private final float[] left, right;
    private final float[] earL = new float[1], earR = new float[1];
    private final int mask, rate;
    private final float soundSpeed;
    private int read, pending;
    private float delay, step;

    public BrakePropagation(int rate, float speed, float range, int block) {
        if (!(speed > 0) || !Float.isFinite(range) || range <= 0 || rate <= 0 || block <= 0)
            throw new IllegalArgumentException("Invalid brake propagation configuration");
        this.rate = rate;
        soundSpeed = speed;
        int size = 64;
        // Allow for the listener moving away during the flight.
        double capacity = Math.ceil(2.0 * range / speed * rate) + block + 2;
        if (capacity > (1 << 30)) throw new IllegalArgumentException("Propagation delay too large");
        while (size < capacity) size <<= 1;
        left = new float[size];
        right = new float[size];
        mask = size - 1;
    }

    public void reset() {
        for (int i = 0; i < pending; i++) {
            int slot = (read + i) & mask;
            left[slot] = right[slot] = 0;
        }
        read = pending = 0;
    }

    public boolean pending() { return pending > 0; }

    // For a sound emitted now, solve |source - listener - vListener * t| = c*t.
    private float travel(float x, float y, float z, ListenerContext l) {
        float d2 = x*x + y*y + z*z;
        float dot = x*l.vx + y*l.vy + z*l.vz;
        float a = soundSpeed * soundSpeed - (l.vx*l.vx + l.vy*l.vy + l.vz*l.vz);
        if (a <= 1) return rate * (float) Math.sqrt(d2) / soundSpeed;
        return rate * ((float) Math.sqrt(dot*dot + a*d2) - dot) / a;
    }

    /** Project both endpoints of this block at the current snapshot age. */
    public void begin(float x, float y, float z, float vx, float vy, float vz,
                      ListenerContext l, float age, int frames) {
        float dx = vx - l.vx, dy = vy - l.vy, dz = vz - l.vz;
        float rx = x - l.x + age * dx, ry = y - l.y + age * dy, rz = z - l.z + age * dz;
        float dt = frames / (float) rate;
        delay = travel(rx, ry, rz, l);
        float end = travel(rx + dt * dx, ry + dt * dy, rz + dt * dz, l);
        step = (end - delay) / frames;
    }

    public void add(EarPath ears, float value, float pan, float gain, int i) {
        float offset = delay + i * (1 + step);
        if (!(offset >= 0 && offset < mask)) return;
        int whole = (int) offset;
        float fraction = offset - whole;
        earL[0] = earR[0] = 0;
        ears.add(value, pan, gain, earL, earR, 0);
        int first = (read + whole) & mask, second = (first + 1) & mask;
        left[first] += (1 - fraction) * earL[0];
        right[first] += (1 - fraction) * earR[0];
        left[second] += fraction * earL[0];
        right[second] += fraction * earR[0];
        pending = Math.max(pending, whole + 2);
    }

    /** Bus mute and solo apply when the sound arrives, including queued tails. */
    public float receive(float[] l, float[] r, int frames, float gain) {
        float peak = 0;
        for (int i = 0; i < Math.min(frames, pending); i++) {
            int slot = (read + i) & mask;
            float a = gain * left[slot], b = gain * right[slot];
            l[i] += a;
            r[i] += b;
            peak = Math.max(peak, Math.max(Math.abs(a), Math.abs(b)));
            left[slot] = right[slot] = 0;
        }
        read = (read + frames) & mask;
        pending = Math.max(0, pending - frames);
        return peak;
    }
}
