package willow.train.prismriver.source;

import willow.train.prismriver.api.AudioConfig;
import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.propagation.BrakePropagation;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.propagation.PlatformEdge;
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
    private final BrakePropagation propagation;
    private final Voice[] voices;
    private boolean wasExterior;
    private final BrakeActuatorSource[] valves;
    private final EarPath[] valveEars;
    private final String[] valveCarriageIds;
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
        float x, y, z, vx, vy, vz;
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
        this(sampleRate, maxCarriages, 2 * maxCarriages, seed, soundSpeed, 400, 256);
    }
    public BrakeSourceRouter(AudioConfig config, long seed) {
        this(config.sampleRate, config.maxCarriages, config.maxBogies, seed, config.speedOfSoundMps,
                Math.max(240, config.maxDelayDistanceMeters), config.blockSamples);
    }
    private BrakeSourceRouter(int sampleRate, int maxCarriages, int maxBogies,
                              long seed, float soundSpeed, float range, int block) {
        this.sampleRate = sampleRate; this.seed = seed; resolver = new LocalSourceResolver(maxCarriages);
        propagation = new BrakePropagation(sampleRate, soundSpeed, range, block);
        voices = new Voice[maxBogies];
        valves = new BrakeActuatorSource[maxCarriages]; valveCarriageIds = new String[maxCarriages];
        valveEars = new EarPath[maxCarriages];
        for (int i = 0; i < voices.length; i++) voices[i] = new Voice(sampleRate, seed + i, soundSpeed);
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
        render(preset, snap, topo, busGain, outL, outR, peaks, bus, frames, 0);
    }
    public void render(VehiclePreset preset, AudioSnapshot snap, VehicleAcousticGraph.TopologySnapshot topo,
                       float busGain, float[] outL, float[] outR, float[] peaks, int bus, int frames, float age) {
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
        if (exterior != wasExterior || epoch != snap.sessionEpoch || topology != snap.topologyVersion) {
            propagation.reset();
            for (Voice v : voices) v.assigned = false;
            wasExterior = exterior;
            epoch = snap.sessionEpoch; topology = snap.topologyVersion;
            // Valve state is scoped to a carriage and topology, not merely an array position.
            for (int i = 0; i < valveCarriageIds.length; i++) { valves[i].reset(seed ^ (i * 983L) ^ epoch ^ topology); valveCarriageIds[i] = null; }
        }
        for (Voice v : voices) v.selected = false;
        for (int b = 0; b < snap.bogieCount && b < snap.bogies.length; b++) {
            BogieRuntimeState bs = snap.bogies[b];
            if (!bs.active || !bs.brake.valid || (!exterior && !local(bs.carriageIndex))) continue;
            BogieAcousticProfile bp = preset.getBogie(bs.bogieProfileId);
            BrakeAcousticProfile profile = bp == null ? null : preset.getBrake(bp.brakeProfileRef);
            if (profile == null || profile.type == BrakeAcousticProfile.Type.NONE) continue;
            float dist = distanceSq(bs.x, bs.y, bs.z, snap);
            if (!Float.isFinite(dist) || (exterior && dist > 240 * 240)) continue;
            boolean stable = bs.stableId != 0;
            long key = stable ? bs.stableId : bs.bogieIndex;
            Voice v = null;
            for (Voice candidate : voices) if (candidate.assigned && candidate.id == key && candidate.stable == stable
                    && candidate.epoch == epoch && (stable || candidate.revision == topology)) { v = candidate; break; }
            if (v == null) for (Voice candidate : voices) if (!candidate.assigned) { v = candidate; v.assign(key, stable, epoch, topology, seed); break; }
            if (v == null) continue;
            v.selected = true;
            v.x = bs.x; v.y = bs.y; v.z = bs.z;
            v.vx = bs.vx; v.vy = bs.vy; v.vz = bs.vz;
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
            // Bound the divisor continuously through the final fraction of a km/h.
            float contact = profile.type == BrakeAcousticProfile.Type.DISC
                    ? normalizedPower * (15 / Math.max(speed, .08f)) : normalizedPower;
            v.load = (float) Math.sqrt(Math.min(1, contact));
            v.friction.prepare(profile, normalizedPower, speed, sampleRate);
            float pan = pan(bs.x, bs.z, snap), gain = attenuation(dist, exterior);
            if (exterior && snap.listener.environmentType == EnvironmentType.STATION_PLATFORM
                    && bs.carriageIndex >= 0 && bs.carriageIndex < snap.carriageCount) {
                var car = snap.carriages[bs.carriageIndex];
                float across = Math.abs((snap.listener.x - bs.x) * car.forwardZ
                        - (snap.listener.z - bs.z) * car.forwardX);
                float rail = car.y - 1.5f;
                float direct = PlatformEdge.transmission(across, bs.y - rail, snap.listener.y - rail);
                // The brake mix also carries the scattered field around the bogie.
                // Only the direct component crosses the platform edge.
                gain *= .36f + .64f * direct;
            }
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
            if (exterior) propagation.begin(v.x, v.y, v.z, v.vx, v.vy, v.vz, snap.listener, age, frames);
            float dp = (v.pan - v.prevPan) / frames, dg = (v.gain - v.prevGain) / frames;
            float wall = 1 - (float) Math.exp(-2 * Math.PI * 1050 / sampleRate);
            for (int i = 0; i < frames; i++) {
                float value = v.friction.process() + v.squeal.process(v.profile, v.load, v.speed);
                v.floor += (value - v.floor) * wall;
                float pan = v.prevPan + dp * i, gain = v.prevGain + dg * i;
                if (exterior) propagation.add(v.ears, value, pan, gain, i);
                else peak = Math.max(peak, v.ears.add(v.floor * .92f + value * .08f,
                        pan, gain * busGain, outL, outR, i));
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
            float pan = pan(car.x, car.z, snap), gain = audible ? attenuation(dist, exterior) : 0;
            gain *= .687f + .12f * Math.abs(pan);
            if (exterior) propagation.begin(car.x, car.y, car.z, car.vx, car.vy, car.vz, snap.listener, age, frames);
            for (int i = 0; i < frames; i++) {
                float value = valves[c].process();
                if (exterior) propagation.add(valveEars[c], value, pan, gain, i);
                else peak = Math.max(peak, valveEars[c].add(value, pan, gain * busGain, outL, outR, i));
            }
            if (!valves[c].active()) valveEars[c].reset();
        }
        if (exterior) peak = Math.max(peak, propagation.receive(outL, outR, frames, busGain));
        hasActive = propagation.pending();
        for (Voice v : voices) if (v.assigned) { hasActive = true; break; }
        if (!hasActive) for (int i = 0; i < snap.carriageCount && i < valves.length; i++)
            if (valves[i].active()) { hasActive = true; break; }
        peaks[bus] = peak;
    }
}
