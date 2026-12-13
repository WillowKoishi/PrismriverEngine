package willow.train.prismriver.propagation;

import willow.train.prismriver.aggregation.TractionClusterAggregator;
import willow.train.prismriver.api.*;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.EarPath;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.VariableDelayLine;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.*;
import willow.train.prismriver.profile.*;
import willow.train.prismriver.propagation.RetardedTimeSolver.PropagationResult;
import willow.train.prismriver.source.AerodynamicSource.Region;

/**
 * Distributed, moving sources. Each physical site owns a stable pair of propagation
 * paths, even as other sites leave the audible range. No array allocation in render.
 */
public final class FiniteLineSource {
    private static final class Path {
        final BiquadFilter filter = new BiquadFilter();
        long lastBlock = -1;
        float level, lateral, delay, previousTarget;
        final EarPath ears;

        Path(int rate, float soundSpeed) {
            ears = new EarPath(rate, soundSpeed);
        }

        void spatialize(float[] signal, float[] l, float[] r, int frames, float target,
                        float pan, boolean fresh) {
            if (fresh) {
                ears.reset();
                level = 0;
                lateral = pan;
            }
            float step = (pan - lateral) / frames, gainStep = (target - level) / frames;
            for (int i = 0; i < frames; i++) {
                ears.add(signal[i], lateral + i * step, level + i * gainStep, l, r, i);
            }
            level = target;
            lateral = pan;
        }
    }

    private final TractionClusterAggregator clusterAggregator = new TractionClusterAggregator();
    private final ExteriorSignals signals;
    private final int[] routes;
    private final Path[] direct, image, canopy;
    private final float[] mono, drive;
    private final PropagationResult ray = new PropagationResult(), echo = new PropagationResult();
    private final ListenerContext listener = new ListenerContext();
    public volatile float vizNearestDistanceMeters = Float.POSITIVE_INFINITY;
    public volatile float vizExteriorEmPeak, vizExteriorMechGearPeak, vizExteriorWheelRailPeak, vizExteriorAeroPeak;
    public volatile float vizExteriorEmSpeedWeight;
    private long epoch;
    private final int carBase;
    private final TrackRadiation track;
    private final float delayLimit;
    public final float[] vizSegX, vizSegZ, vizSegDoppler, vizSegWeight;
    /** Render a rigid consist at the current display time even between audio callbacks. */
    public final float[] vizOffsetFromNoseX;
    private float noseWorldX;
    public final Region[] vizSegKind;
    private volatile int currentLodSegments;
    private int visible;
    private String lastActiveStageId = "OFF";
    private float proximity;
    private float speedBlend;
    private boolean near;
    private long block;
    private int historySamples;

    // Block context, audio thread only.
    private ExteriorLineSourceConfig cfg;
    private VehiclePreset profile;
    private AudioSnapshot state;
    private VehicleAcousticGraph.TopologySnapshot topology;
    private DopplerMode mode;
    private float speed, rate, age;
    private int n;
    private float[] left, right;

    public FiniteLineSource(int sampleRate, int maxBlockSamples, float maxDelayDistanceMeters, float speedOfSound) {
        this(sampleRate, maxBlockSamples, maxDelayDistanceMeters, speedOfSound,
                AudioConfig.defaults().maxCarriages, AudioConfig.defaults().maxBogies);
    }

    public FiniteLineSource(int sampleRate, int maxBlockSamples, float maxDelayDistanceMeters,
                            float speedOfSound, int maxCars, int maxBogies) {
        this(sampleRate, maxBlockSamples, maxDelayDistanceMeters, speedOfSound, maxCars, maxBogies, 0L);
    }

    public FiniteLineSource(int sampleRate, int maxBlockSamples, float distance, float speedOfSound, long seed) {
        this(sampleRate, maxBlockSamples, distance, speedOfSound, AudioConfig.defaults().maxCarriages,
                AudioConfig.defaults().maxBogies, seed);
    }

    public FiniteLineSource(int sampleRate, int maxBlockSamples, float maxDelayDistanceMeters,
                            float speedOfSound, int maxCars, int maxBogies, long seed) {
        int capacity = (int) Math.ceil(maxDelayDistanceMeters * sampleRate / speedOfSound) + 2 * maxBlockSamples;
        signals = new ExteriorSignals(sampleRate, maxBlockSamples, capacity, maxBogies, seed);
        delayLimit = signals.nose.history.maxDelaySamples() - maxBlockSamples;
        track = new TrackRadiation(sampleRate, maxBlockSamples, speedOfSound, (int) delayLimit, seed);
        routes = new int[maxBogies];
        canopy = new Path[maxBogies];
        for (int i = 0; i < maxBogies; i++) canopy[i] = new Path(sampleRate, speedOfSound);
        carBase = 2 + maxBogies;
        int sites = carBase + 3 * maxCars;
        direct = new Path[sites];
        image = new Path[sites];
        for (int i = 0; i < sites; i++) {
            direct[i] = new Path(sampleRate, speedOfSound);
            image[i] = new Path(sampleRate, speedOfSound);
        }
        mono = new float[maxBlockSamples];
        drive = new float[maxBlockSamples];
        vizSegX = new float[sites];
        vizOffsetFromNoseX = new float[sites];
        vizSegZ = new float[sites];
        vizSegDoppler = new float[sites];
        vizSegWeight = new float[sites];
        vizSegKind = new Region[sites];
    }

    public float getProximity() { return proximity; }
    public int getActiveLodSegments() { return currentLodSegments; }
    public int getActiveClusterCount() { return clusterAggregator.activeClusterCount; }
    public String getDominantProfileId() { return clusterAggregator.getDominantProfileId(); }
    public float getDominantShare() { return clusterAggregator.getDominantShare(); }
    public String getLastActiveStageId() { return lastActiveStageId; }

    public void renderBlock(VehiclePreset preset, VehicleAcousticGraph.TopologySnapshot topo,
                            AudioSnapshot snap, DopplerMode dopplerMode, float speedOfSound,
                            float[] busGains, boolean[] busMuted,
                            float[] outL, float[] outR, float[] busPeaks,
                            int frames, float sampleRate) {
        renderBlock(preset, topo, snap, dopplerMode, speedOfSound, 0.0f,
                busGains, busMuted, outL, outR, busPeaks, frames, sampleRate);
    }

    public void renderBlock(VehiclePreset preset, VehicleAcousticGraph.TopologySnapshot topo,
                            AudioSnapshot snap, DopplerMode dopplerMode, float speedOfSound,
                            float snapshotAgeSec,
                            float[] busGains, boolean[] busMuted,
                            float[] outL, float[] outR, float[] busPeaks,
                            int frames, float sampleRate) {
        proximity = 0;
        visible = 0;
        lastActiveStageId = "OFF";
        clusterAggregator.activeClusterCount = 0;
        block++;
        if (preset == null || topo == null || snap == null || snap.carriageCount == 0 ||
                snap.carriageCount != topo.carriageCount || snap.bogieCount != topo.bogieCount ||
                snap.bogieCount > routes.length || snap.carriageCount * 3 + carBase > direct.length) {
            resetHistory();
            return;
        }
        if (mode != dopplerMode || profile != preset || topology != topo || epoch != snap.sessionEpoch) resetHistory();
        epoch = snap.sessionEpoch;
        topology = topo;
        profile = preset;
        cfg = preset.exterior;
        state = snap;
        mode = dopplerMode;
        rate = sampleRate;
        speed = speedOfSound;
        age = snapshotAgeSec;
        n = frames;
        left = outL;
        right = outR;
        listener.copyFrom(snap.listener);
        listener.x += age * listener.vx;
        listener.y += age * listener.vy;
        listener.z += age * listener.vz;

        float nearest = Float.MAX_VALUE;
        for (int c = 0; c < snap.carriageCount; c++) {
            CarriageRuntimeState car = snap.carriages[c];
            float x = car.x + age * car.vx, y = car.y + age * car.vy, z = car.z + age * car.vz;
            float r = car.lengthMeters * 0.5f;
            nearest = Math.min(nearest, distancePointToSegment(listener.x, listener.y, listener.z,
                    x - r * car.forwardX, y - r * car.forwardY, z - r * car.forwardZ,
                    x + r * car.forwardX, y + r * car.forwardY, z + r * car.forwardZ));
        }
        vizNearestDistanceMeters = nearest;
        // On approach the signal must be generated before it enters earshot.
        speedBlend = FastMath.clamp((Math.abs(snap.trainSpeedMps) - 12) / 45, 0, 1);
        float cut = Math.min(cfg.cullDistMeters, delayLimit * speed / rate);
        float horizon = cut * (1 + Math.abs(snap.trainSpeedMps) / speed) + TrackRadiation.EXTENT;
        if (nearest > horizon) {
            resetHistory();
            return;
        }
        near = nearest < cfg.nearToMediumDistMeters + (near ? cfg.lodHysteresisMeters : 0);
        int count = clusterAggregator.aggregate(topo, snap, cfg, near, routes);
        CarriageRuntimeState first = snap.carriages[0];
        noseWorldX = first.x + first.forwardX * first.lengthMeters * .5f + age * first.vx;
        float dx = first.vx - listener.ambientWindX;
        float dy = first.vy - listener.ambientWindY;
        float dz = first.vz - listener.ambientWindZ;
        float air = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
        float tunnel = listener.environmentType == EnvironmentType.TUNNEL ? preset.ambient.tunnelAeroBoost : 1;
        signals.prepare(preset, snap, air, tunnel, busGains, busMuted, busPeaks, n);
        track.begin(listener, cfg, speed, cut, signals.gain(SourceBus.WHEEL_RAIL), n,
                mode != DopplerMode.OSCILLATOR_DOPPLER, preset.tuning.reverbEnabled);
        historySamples = Math.min((int) delayLimit + n, historySamples + n);

        if (mode == DopplerMode.DELAY_LINE_DOPPLER) {
            for (int i = 0; i < count; i++) {
                var cl = clusterAggregator.clusters[i];
                // A delayed group shares one history. Use its first powered car's bay.
                String bodyId = preset.defaultCarbodyProfileRef;
                for (int j = 0; j < snap.bogieCount; j++) {
                    int c = snap.bogies[j].carriageIndex;
                    if (routes[j] == i && c >= 0 && c < snap.carriageCount) {
                        bodyId = snap.carriages[c].carbodyProfileId;
                        break;
                    }
                }
                signals.cluster[i].write(preset.getBogie(cl.bogieProfileId), cl.representativeMotor, 1, bodyId, block);
            }
            if (count > 0) lastActiveStageId = signals.cluster[0].em.getActiveStageId();
        }

        emitCar(0, first, first.lengthMeters * 0.5f, 1.5f, signals.nose, 0.32f);
        CarriageRuntimeState last = snap.carriages[snap.carriageCount - 1];
        emitCar(1, last, -last.lengthMeters * 0.5f, 1.5f, signals.wake, 0.39f);
        for (int i = 0; i < snap.bogieCount; i++) {
            BogieRuntimeState b = snap.bogies[i];
            if (!b.active || b.carriageIndex < 0 || b.carriageIndex >= snap.carriageCount) continue;
            CarriageRuntimeState car = snap.carriages[b.carriageIndex];
            BogieAcousticProfile bp = preset.getBogie(b.bogieProfileId);
            float radiation = bp == null ? 1 : bp.radiationGain;
            float weight = 0.36f * radiation;
            WheelRailAcousticProfile rail = bp == null ? null : preset.getWheelRail(bp.wheelRailProfileRef);
            if (rail == null) rail = preset.getFallbackWheelRail();
            track.excite(car, rail, Math.abs(snap.trainSpeedMps), b.x + age * b.vx,
                    car.y + age * car.vy, b.z + age * b.vz, weight);
            emit(2 + i, car, b.x, b.y, b.z, b.vx, b.vy, b.vz, b.y - car.y + 1.5f,
                    signals.wheels[i % signals.wheels.length], weight * (b.carriageIndex == 0 ? 1.18f : 1), i);
        }
        int wr = SourceBus.WHEEL_RAIL.ordinal();
        busPeaks[wr] = Math.max(busPeaks[wr], track.render(outL, outR, n, fade(nearest, horizon)));
        for (int c = 0; c < snap.carriageCount; c++) {
            CarriageRuntimeState car = snap.carriages[c];
            int slot = carBase + 3 * c;
            emitCar(slot, car, 0, 1.8f, signals.bodies[c % signals.bodies.length], 0.26f);
            for (int other : topo.adjacentCarriages[c]) {
                if (other != c + 1) continue;
                emitCar(slot + 1, car, -car.lengthMeters * 0.5f, 2.4f,
                        signals.gaps[c % signals.gaps.length], FastMath.clamp(cfg.exteriorGapGain, 0, 1));
            }
            if (car.roofEquipmentActive) {
                emitCar(slot + 2, car, 0, 5.1f, signals.roofs[(c / 8) % signals.roofs.length],
                        FastMath.clamp(cfg.exteriorPantographGain, 0, 1));
            }
        }
        vizExteriorEmPeak = Math.max(busPeaks[SourceBus.ELECTROMAGNETIC.ordinal()], vizExteriorEmPeak * .86f);
        vizExteriorMechGearPeak = Math.max(Math.max(busPeaks[SourceBus.GEARBOX.ordinal()],
                busPeaks[SourceBus.MOTOR_MECHANICAL.ordinal()]), vizExteriorMechGearPeak * .86f);
        vizExteriorWheelRailPeak = Math.max(busPeaks[SourceBus.WHEEL_RAIL.ordinal()], vizExteriorWheelRailPeak * .86f);
        vizExteriorAeroPeak = Math.max(busPeaks[SourceBus.AERODYNAMIC.ordinal()], vizExteriorAeroPeak * .86f);
        vizExteriorEmSpeedWeight = signals.motorWeight;
        currentLodSegments = visible;
    }

    public void resetTransientState() { resetHistory(); }

    public void resetHistory() {
        track.reset();
        vizExteriorEmPeak = vizExteriorMechGearPeak = vizExteriorWheelRailPeak = vizExteriorAeroPeak = 0;
        currentLodSegments = 0;
        historySamples = 0;
        proximity = 0;
        block++;
    }

    private void emitCar(int slot, CarriageRuntimeState car, float offset, float height,
                         ExteriorSignals.Stream stream, float strength) {
        emit(slot, car, car.x + offset * car.forwardX, car.y + offset * car.forwardY + height - 1.5f,
                car.z + offset * car.forwardZ, car.vx, car.vy, car.vz, height, stream, strength, -1);
    }

    private void solve(float x, float y, float z, float vx, float vy, float vz, PropagationResult result) {
        RetardedTimeSolver.solve(x, y, z, vx, vy, vz, listener, speed, cfg.minEffectiveRadiusMeters,
                cfg.referenceDistanceMeters, cfg.airAbsorptionCutoffNearHz, cfg.airAbsorptionCutoffFarHz, result);
    }

    private static float fade(float distance, float end) {
        float t = FastMath.clamp(4 * (1 - distance / Math.max(1, end)), 0, 1);
        return t * t * (3 - 2 * t);
    }

    // Smooth the transition across a finite source aperture. Edge height,
    // aperture width and residual pressure in shadow are illustrative.
    private static float platformTransmission(float rayHeight) {
        float u = FastMath.clamp(.5f + (rayHeight - 1.25f) / 1.2f, 0, 1);
        return .38f + .62f * u * u * (3 - 2 * u);
    }

    private void emit(int slot, CarriageRuntimeState car, float x, float y, float z,
                      float vx, float vy, float vz, float height, ExteriorSignals.Stream source,
                      float strength, int bogie) {
        x += age * vx;
        y += age * vy;
        z += age * vz;
        solve(x, y, z, vx, vy, vz, ray);
        float range = Math.min(cfg.cullDistMeters, delayLimit * speed / rate);
        if (source.region == Region.GAP) range = Math.min(range, 2.0f * cfg.mediumToFarDistMeters);
        float window = fade(ray.distanceMeters, range);
        if (window <= 0) return;
        float along = (ray.retardedX - listener.x) * car.forwardX
                + (ray.retardedY - listener.y) * car.forwardY
                + (ray.retardedZ - listener.z) * car.forwardZ;
        float axis = along / Math.max(1, ray.distanceMeters);
        float gain = 1.85f * strength * window * FastMath.lerp(1, cfg.occlusionAttenuation, axis * axis);
        // Moving compact source pressure follows retarded-time compression.
        gain *= ray.dopplerFactor;
        // Project the pass-by accents from real site positions. This follows speed and
        // coupler spacing through curves and avoids pulsing the entire train in sync.
        float lateralSq = Math.max(0, ray.distanceMeters * ray.distanceMeters - along * along);
        float widthSq = 10 + .17f * lateralSq;
        float abeam = widthSq / (widthSq + along * along);
        boolean end = source.region == Region.NOSE || source.region == Region.WAKE;
        float pass = FastMath.clamp(end && cfg.exteriorEndPassModulationDepth >= 0
                ? cfg.exteriorEndPassModulationDepth : cfg.exteriorCarPassModulationDepth, 0, 1);
        float accent = switch (source.region) {
            case CAVITY -> .50f;
            case GAP -> 1.45f;
            case NOSE -> .35f;
            case WAKE -> .67f;
            case ROOF -> .75f;
            case BODY -> -.25f;
        };
        gain *= 1 + pass * accent * (abeam - .14f) * (.35f + .65f * speedBlend);
        // Air absorption is already applied per ray in mixPath.
        float barrierHz = cfg.airAbsorptionCutoffNearHz;
        if (listener.environmentType == EnvironmentType.NOISE_BARRIER) {
            // A representative 3 m screen. Low bogies are more shielded than a raised collector.
            float exposed = FastMath.clamp((height + 0.3f * (listener.y - y) - 1) / 2.5f, 0, 1);
            gain *= FastMath.lerp(0.46f, 0.94f, exposed);
            barrierHz = Math.min(barrierHz, FastMath.lerp(780, 9800, exposed * exposed));
        }
        proximity = Math.max(proximity, window * Math.min(1, ray.distanceGain * 1.8f));
        vizSegKind[visible] = source.region;
        vizSegX[visible] = x;
        vizOffsetFromNoseX[visible] = x - noseWorldX;
        vizSegZ[visible] = z;
        vizSegDoppler[visible] = ray.dopplerFactor;
        vizSegWeight[visible++] = gain * ray.distanceGain;

        VariableDelayLine tone = null;
        if (bogie >= 0 && routes[bogie] >= 0) {
            int route = routes[bogie];
            if (mode == DopplerMode.DELAY_LINE_DOPPLER) {
                tone = signals.cluster[route].history;
            } else {
                ExteriorSignals.Drive voice = signals.local[bogie];
                var cl = clusterAggregator.clusters[route];
                float pitch = 1 + (ray.dopplerFactor - 1) * FastMath.clamp(cfg.exteriorDopplerStrength, 0, 1);
                voice.write(profile.getBogie(cl.bogieProfileId), state.bogies[bogie].motor, pitch, car.carbodyProfileId, block);
                if (route == 0) lastActiveStageId = voice.em.getActiveStageId();
                tone = voice.history;
            }
        }

        // Approximate shadow of a raised platform at the underfloor opening.
        // Intersect the ray with the edge in the track cross-section. A canopy
        // ray passes above the edge, independent of the mixer's reverb switch.
        float directDrive = 1, groundDrive = 1;
        if (tone != null && listener.environmentType == EnvironmentType.STATION_PLATFORM) {
            float across = Math.abs((listener.x - x) * car.forwardZ - (listener.z - z) * car.forwardX);
            if (across > 1.8f) {
                float ear = listener.y - y + height;
                float fraction = 1.8f / across;
                directDrive = platformTransmission(height + (ear - height) * fraction);
                groundDrive = platformTransmission(-height + (ear + height) * fraction);
            }
        }
        mixPath(direct[slot], ray, source.history, tone, directDrive, gain, barrierHz, false);
        if (cfg.groundReflectionGain > 0 && height > 0 && listener.y >= y - height) {
            // Mirror about local rail level in world coordinates. Solve the emission time again.
            solve(x, y - 2 * height, z, vx, -vy, vz, echo);
            float incidence = FastMath.clamp((listener.y - echo.retardedY) /
                    Math.max(1, echo.distanceMeters), 0, 1);
            float reflection = Math.min(1, cfg.groundReflectionGain) * (0.66f + 0.34f * incidence);
            mixPath(image[slot], echo, source.history, tone, groundDrive, gain * reflection,
                    Math.min(barrierHz, 1400 + 3600 * incidence), true);
        }
        if (tone != null && listener.environmentType == EnvironmentType.STATION_PLATFORM
                && profile.tuning.reverbEnabled) {
            // One equivalent oblique ceiling path per drive. Keep the excess
            // delay in hybrid mode and the entire flight time in delay mode.
            solve(x, 2 * (car.y + 6.5f) - y, z, vx, -vy, vz, echo);
            float reflected = 1.85f * strength * fade(echo.distanceMeters, range) * echo.dopplerFactor;
            mixPath(canopy[bogie], echo, null, tone, 1, reflected * .52f, 4900, true);
        }
        if (slot < 2 && ray.distanceMeters < 65 && Math.abs(along) < 20) {
            pressure(car, along, gain, slot == 0 ? 1 : -0.72f);
        }
    }

    // Bipolar near-pass transient. Dimensionless audio proxy, never a window pressure in Pa.
    private void pressure(CarriageRuntimeState car, float along, float gain, float sign) {
        CarbodyAcousticProfile body = profile.getCarbody(car.carbodyProfileId);
        AerodynamicAcousticProfile air = body == null ? null : profile.getAero(body.carbodyAeroProfileRef);
        if (air == null) return;
        float speedRatio = state.trainSpeedMps * 0.01f;
        float amplitude = 0.56f * sign * gain * ray.distanceGain * fade(ray.distanceMeters, 65)
                * signals.gain(SourceBus.AERODYNAMIC) * air.bowTailPressureWaveGain * speedRatio * speedRatio;
        float step = age >= 0.15f ? 0 : ((car.vx - listener.vx) * car.forwardX + (car.vy - listener.vy) * car.forwardY
                + (car.vz - listener.vz) * car.forwardZ) * ray.dopplerFactor / rate;
        for (int i = 0; i < n; i++) {
            float t = (along + i * step) / 1.5f;
            float v = -amplitude * t / ((1 + t * t) * (1 + t * t));
            left[i] += v * ray.panGainL;
            right[i] += v * ray.panGainR;
        }
    }

    private void mixPath(Path path, PropagationResult result, VariableDelayLine broadband,
                         VariableDelayLine tone, float driveGain, float gain, float cutoff, boolean reflected) {
        float target = result.delaySeconds * rate;
        float relative = reflected ? Math.max(0, target - ray.delaySeconds * rate) : 0;
        float slope = 1 - result.dopplerFactor;
        float delta = target - path.delay;
        boolean fresh = path.lastBlock != block - 1 || Math.abs(delta) > 0.04f * rate;
        if (fresh) {
            path.filter.resetState();
            path.delay = target;
        }
        // Small corrections accommodate game ticks arriving between audio blocks.
        float correction = fresh ? 0 : FastMath.clamp(delta * 0.12f, -0.025f * n, 0.025f * n);
        // A stalled physics snapshot stops advancing after extrapolation expires.
        // Keep a fixed tap there instead of sweeping past the available history.
        boolean stationary = !fresh && target == path.previousTarget;
        float end = stationary ? target : path.delay + slope * n + correction;
        end = FastMath.clamp(end, 2, delayLimit);
        path.previousTarget = target;
        float extra = 2 + relative;
        float extraEnd = stationary ? extra : Math.max(2, extra + (ray.dopplerFactor - result.dopplerFactor) * n);
        boolean delayedNoise = mode != DopplerMode.OSCILLATOR_DOPPLER;
        boolean delayedDrive = mode == DopplerMode.DELAY_LINE_DOPPLER;
        float startNoise = delayedNoise ? path.delay : extra;
        float endNoise = delayedNoise ? end : extraEnd;
        if (broadband == null) java.util.Arrays.fill(mono, 0, n, 0);
        else broadband.readTapBlockMono(broadband.blockStartWriteIndex(n), n, startNoise, endNoise, mono);
        if (tone != null) {
            tone.readTapBlockMono(tone.blockStartWriteIndex(n), n, delayedDrive ? path.delay : extra,
                    delayedDrive ? end : extraEnd, drive);
        }
        // Suppress stale ring contents after a listener switch or a cold start.
        int skip = Math.max(0, Math.min(n, (int) Math.ceil((startNoise - historySamples + n) /
                Math.max(0.1f, 1 - (endNoise - startNoise) / n))));
        for (int i = 0; i < skip; i++) mono[i] = 0;
        if (tone != null) {
            for (int i = delayedDrive ? skip : 0; i < n; i++) mono[i] += drive[i] * driveGain;
        }
        path.filter.configure(BiquadFilter.FilterType.LOWPASS, rate,
                Math.min(result.airAbsorptionCutoffHz, cutoff), 0.707f, 0);
        path.filter.processBlockInPlace(mono, n);
        path.spatialize(mono, left, right, n, gain * result.distanceGain, result.lateral, fresh);
        path.delay = end;
        path.lastBlock = block;
    }

    private static float distancePointToSegment(float px, float py, float pz,
                                                float ax, float ay, float az,
                                                float bx, float by, float bz) {
        float abx = bx - ax, aby = by - ay, abz = bz - az;
        float apx = px - ax, apy = py - ay, apz = pz - az;
        float abLenSq = abx * abx + aby * aby + abz * abz;
        float t = abLenSq > 1.0e-5f ? FastMath.clamp((apx * abx + apy * aby + apz * abz) / abLenSq, 0.0f, 1.0f) : 0.0f;
        float cx = ax + abx * t;
        float cy = ay + aby * t;
        float cz = az + abz * t;
        float dx = px - cx, dy = py - cy, dz = pz - cz;
        return (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
    }
}
