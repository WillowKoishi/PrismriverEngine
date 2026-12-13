package willow.train.prismriver.source;

import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.dsp.EarPath;
import willow.train.prismriver.graph.LocalSourceResolver;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.BogieRuntimeState;
import willow.train.prismriver.physics.BrakeRuntimeState;
import willow.train.prismriver.physics.CarriageRuntimeState;
import willow.train.prismriver.profile.BogieAcousticProfile;
import willow.train.prismriver.profile.BrakeAcousticProfile;
import willow.train.prismriver.profile.VehiclePreset;

/** Preallocated local brake voices, including unpowered trailer bogies. */
public final class BrakeSourceRouter {
    private static final int VOICES = 12;
    private final Voice[] voices = new Voice[VOICES];
    private final BrakeActuatorSource[] valves;
    private final EarPath[] valveEars;
    private final String[] valveCarriageIds;
    private final int[] selected = new int[VOICES];
    private final float[] distances = new float[VOICES];
    private final LocalSourceResolver resolver;
    private final int sampleRate;
    private final long seed;
    private long epoch = Long.MIN_VALUE, topology = Long.MIN_VALUE;
    private boolean hasActive;
    private static final class Voice {
        final BrakeFrictionSource friction;
        final BrakeSquealSource squeal;
        long id, epoch, revision;
        boolean assigned, selected, stable;
        BrakeAcousticProfile profile;
        final EarPath ears;
        float load, speed, pan, gain, prevPan, prevGain, floor;
        Voice(int sr, long seed, float soundSpeed) {
            friction = new BrakeFrictionSource(sr, seed);
            squeal = new BrakeSquealSource(sr, seed ^ 0x67111L);
            ears = new EarPath(sr, soundSpeed);
        }
        void assign(long key, boolean stableId, long epoch, long revision, long seed) {
            id = key; stable = stableId; this.epoch = epoch; this.revision = revision;
            assigned = true; prevGain = prevPan = floor = 0; ears.reset();
            friction.reset(seed ^ key); squeal.reset(seed ^ key ^ 0x67111L);
        }
    }
    public BrakeSourceRouter(int sampleRate, int maxCarriages, long seed) {
        this(sampleRate, maxCarriages, seed, 343);
    }
    public BrakeSourceRouter(int sampleRate, int maxCarriages, long seed, float soundSpeed) {
        this.sampleRate = sampleRate; this.seed = seed; resolver = new LocalSourceResolver(maxCarriages);
        valves = new BrakeActuatorSource[maxCarriages]; valveCarriageIds = new String[maxCarriages];
        valveEars = new EarPath[maxCarriages];
        for (int i = 0; i < VOICES; i++) voices[i] = new Voice(sampleRate, seed + i, soundSpeed);
        for (int i = 0; i < valves.length; i++) {
            valves[i] = new BrakeActuatorSource(sampleRate, seed ^ (i * 983L));
            valveEars[i] = new EarPath(sampleRate, soundSpeed);
        }
    }
    private boolean local(int car) {
        for (int i = 0; i < resolver.resolvedCount; i++) if (resolver.resolvedCarriageIndices[i] == car) return true;
        return false;
    }
    private static float finitePositive(float v) { return Float.isFinite(v) ? Math.max(0, v) : 0; }
    private static float distanceSq(float x, float y, float z, AudioSnapshot s) {
        float dx = x - s.listener.x, dy = y - s.listener.y, dz = z - s.listener.z;
        return dx * dx + dy * dy + dz * dz;
    }
    private static float pan(float x, float z, AudioSnapshot s) {
        float dx = x - s.listener.x, dz = z - s.listener.z;
        float d = (float) Math.sqrt(dx * dx + dz * dz);
        return d < .001f ? 0 : Math.max(-1, Math.min(1, (dx * -s.listener.forwardZ + dz * s.listener.forwardX) / d));
    }
    private static float attenuation(float distanceSq, boolean exterior) {
        return (exterior ? 1.0f : .55f) / (float) Math.sqrt(1 + distanceSq / 100);
    }
    public void render(VehiclePreset preset, AudioSnapshot snap, VehicleAcousticGraph.TopologySnapshot topo,
                       float busGain, float[] outL, float[] outR, float[] peaks, int bus, int frames) {
        if (!hasActive) {
            boolean hasInput = false;
            for (int i = 0; i < snap.bogieCount && i < snap.bogies.length; i++)
                if (snap.bogies[i].brake.valid) { hasInput = true; break; }
            if (!hasInput) for (int i = 0; i < snap.carriageCount && i < snap.carriages.length; i++)
                if (snap.carriages[i].brakeActuator.valid) { hasInput = true; break; }
            if (!hasInput) return;
        }
        boolean exterior = snap.listener.type == ListenerType.EXTERIOR;
        if (!exterior) resolver.resolve(topo, snap, snap.listener.carriageIndex, 1, 38);
        if (epoch != snap.sessionEpoch || topology != snap.topologyVersion) {
            epoch = snap.sessionEpoch; topology = snap.topologyVersion;
            // Valve state is scoped to a carriage and topology, not merely an array position.
            for (int i = 0; i < valveCarriageIds.length; i++) { valves[i].reset(seed ^ (i * 983L) ^ epoch ^ topology); valveCarriageIds[i] = null; }
        }
        for (Voice v : voices) v.selected = false;
        int count = 0;
        for (int b = 0; b < snap.bogieCount && b < snap.bogies.length; b++) {
            BogieRuntimeState bs = snap.bogies[b];
            if (!bs.active || !bs.brake.valid || (!exterior && !local(bs.carriageIndex))) continue;
            BogieAcousticProfile bp = preset.getBogie(bs.bogieProfileId);
            BrakeAcousticProfile profile = bp == null ? null : preset.getBrake(bp.brakeProfileRef);
            if (profile == null || profile.type == BrakeAcousticProfile.Type.NONE) continue;
            float dist = distanceSq(bs.x, bs.y, bs.z, snap);
            if (!Float.isFinite(dist) || (exterior && dist > 240 * 240)) continue;
            int at = count;
            while (at > 0 && distances[at - 1] > dist) at--;
            if (at >= VOICES) continue;
            int end = Math.min(count, VOICES - 1);
            for (int j = end; j > at; j--) { selected[j] = selected[j - 1]; distances[j] = distances[j - 1]; }
            selected[at] = b; distances[at] = dist;
            if (count < VOICES) count++;
        }
        for (int k = 0; k < count; k++) {
            BogieRuntimeState bs = snap.bogies[selected[k]];
            boolean stable = bs.stableId != 0;
            long key = stable ? bs.stableId : bs.bogieIndex;
            Voice v = null;
            for (Voice candidate : voices) if (candidate.assigned && candidate.id == key && candidate.stable == stable
                    && candidate.epoch == epoch && (stable || candidate.revision == topology)) { v = candidate; break; }
            if (v == null) for (Voice candidate : voices) if (!candidate.assigned) { v = candidate; v.assign(key, stable, epoch, topology, seed); break; }
            if (v == null) continue;
            v.selected = true;
            BogieAcousticProfile bp = preset.getBogie(bs.bogieProfileId);
            BrakeAcousticProfile profile = preset.getBrake(bp.brakeProfileRef);
            BrakeRuntimeState state = bs.brake;
            boolean omegaKnown = (state.validMask & BrakeRuntimeState.WHEEL_ANGULAR_SPEED) != 0 && Float.isFinite(state.wheelAngularSpeedRadS);
            boolean rolling = (state.validMask & BrakeRuntimeState.ASSUME_PURE_ROLLING) != 0 && !state.wheelSlideProtectionActive;
            float radius = Float.isFinite(profile.wheelRadiusM) ? Math.max(.05f, Math.min(3, profile.wheelRadiusM)) : .43f;
            float omega = omegaKnown ? Math.abs(state.wheelAngularSpeedRadS) : rolling && Float.isFinite(snap.trainSpeedMps) ? Math.abs(snap.trainSpeedMps) / radius : 0;
            omega = Math.min(100000, omega);
            float speed = omega * radius;
            float normalizedPower = 0;
            float ref = Float.isFinite(profile.referencePowerW) ? Math.max(1, profile.referencePowerW) : 500_000;
            if ((state.validMask & BrakeRuntimeState.TORQUE) != 0 && omegaKnown)
                normalizedPower = finitePositive(state.frictionBrakeTorqueNm) * omega / ref;
            else if ((state.validMask & BrakeRuntimeState.FORCE) != 0 && (omegaKnown || rolling))
                normalizedPower = finitePositive(state.frictionBrakeForceN) * speed / ref;
            else if ((state.validMask & BrakeRuntimeState.NORMALIZED) != 0 && (omegaKnown || rolling))
                normalizedPower = Math.min(1, finitePositive(state.frictionNormalized)) * Math.min(1, speed / 10);
            if (!Float.isFinite(normalizedPower)) normalizedPower = 0;
            v.profile = profile;
            v.speed = speed;
            // Disc instability depends on sliding AND force. Recover force from
            // the supplied friction power using the known wheel speed only.
            // Reference force estimated as rated power at 15 m/s.
            float contact = profile.type == BrakeAcousticProfile.Type.DISC && speed > .08f
                    ? normalizedPower * (15 / speed) : normalizedPower;
            v.load = (float) Math.sqrt(Math.min(1, contact));
            v.friction.prepare(profile, normalizedPower, speed, sampleRate);
            float pan = pan(bs.x, bs.z, snap), gain = attenuation(distances[k], exterior);
            v.pan = pan;
            v.gain = gain * (.687f + .12f * Math.abs(pan));
            if (v.prevGain == 0) v.prevPan = pan;
        }
        for (Voice v : voices) if (v.assigned && !v.selected) {
            v.load = v.speed = 0; v.friction.prepare(null, 0, 0, sampleRate);
        }
        float peak = peaks[bus];
        for (Voice v : voices) {
            if (!v.assigned) continue;
            float dp = (v.pan - v.prevPan) / frames, dg = (v.gain - v.prevGain) / frames;
            float wall = 1 - (float) Math.exp(-2 * Math.PI * 1050 / sampleRate);
            for (int i = 0; i < frames; i++) {
                float value = v.friction.process() + v.squeal.process(v.profile, v.load, v.speed);
                v.floor += (value - v.floor) * wall;
                if (!exterior) value = v.floor * .92f + value * .08f;
                peak = Math.max(peak, v.ears.add(value, v.prevPan + dp * i,
                        (v.prevGain + dg * i) * busGain, outL, outR, i));
            }
            v.prevPan = v.pan;
            v.prevGain = v.gain;
            if (!v.selected && !v.friction.active() && !v.squeal.active()) v.assigned = false;
        }
        for (int c = 0; c < snap.carriageCount && c < valves.length; c++) {
            CarriageRuntimeState car = snap.carriages[c];
            if (valveCarriageIds[c] == null || !valveCarriageIds[c].equals(car.carriageId)) {
                valves[c].reset(seed ^ (car.carriageId == null ? c : car.carriageId.hashCode()) ^ epoch);
                valveEars[c].reset();
                valveCarriageIds[c] = car.carriageId;
            }
            boolean audible = exterior || local(c);
            float dist = distanceSq(car.x, car.y, car.z, snap);
            if (!Float.isFinite(dist)) dist = Float.MAX_VALUE;
            BrakeAcousticProfile p = preset.getBrake(car.brakeActuator.brakeProfileId);
            valves[c].prepare(car.brakeActuator, p, snap.timestampNanos);
            if (!valves[c].active()) continue;
            float pan = pan(car.x, car.z, snap), gain = audible ? attenuation(dist, exterior) * busGain : 0;
            gain *= .687f + .12f * Math.abs(pan);
            for (int i = 0; i < frames; i++) {
                peak = Math.max(peak, valveEars[c].add(valves[c].process(), pan, gain, outL, outR, i));
            }
            if (!valves[c].active()) valveEars[c].reset();
        }
        hasActive = false;
        for (Voice v : voices) if (v.assigned) { hasActive = true; break; }
        if (!hasActive) for (int i = 0; i < snap.carriageCount && i < valves.length; i++)
            if (valves[i].active()) { hasActive = true; break; }
        peaks[bus] = peak;
    }
}
