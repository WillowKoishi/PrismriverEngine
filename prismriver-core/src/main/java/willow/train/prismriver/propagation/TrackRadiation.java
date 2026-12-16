package willow.train.prismriver.propagation;

import java.util.Arrays;
import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerContext;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.EarPath;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.physics.BogieRuntimeState;
import willow.train.prismriver.physics.CarriageRuntimeState;
import willow.train.prismriver.profile.ExteriorLineSourceConfig;
import willow.train.prismriver.profile.WheelRailAcousticProfile;
import willow.train.prismriver.source.WheelRailSource;

/**
 * Incoherent approximation of rail radiation. Every moving contact excites both
 * rails on either side of the contact patch. The rail radiators are stationary.
 * Integrate received power in direction and arrival-time bins, then synthesize
 * independent band noise. No coherent copies of a travelling oscillator.
 */
final class TrackRadiation {
    private static final int DIRECTIONS = 7;
    private static final float SPAN_Q = 10; // estimated effective damping
    private static final float FWHM_SQUARED = (float) (8 * Math.log(2));
    // Resolve the contact closely, and use larger integration intervals where
    // the vibration is weaker. Even at 0.2 dB/m the discarded tail is below 1%.
    private static final float[] EDGES = {1, 2, 3.5f, 5.5f, 8, 11, 15, 20, 27, 36, 48, 64, 84, 110};
    static final float EXTENT = EDGES[EDGES.length - 1];
    private static final float HALF_GAUGE = .7175f;
    // Effective group speed in the rail band. Estimated, not a dispersion solver.
    private static final float RAIL_SPEED = 1400;
    private final float[] weights = new float[EDGES.length];
    private final float[] offsets = new float[EDGES.length];
    private final Sector[] sectors = new Sector[DIRECTIONS];
    private final int cell, mask, rate;
    private int bin, phase;
    private float previousDecay;
    private float vx, vy, vz, seatHz;
    private float nearLoss, airLossPerMeter, contactLoss;
    private float rightX, rightY, rightZ, speed, range, blockWeight;
    private boolean enabled, movingEar;
    private float waveDenominator, imageSpacing, survival, retention, scatter;
    private ListenerContext listener;
    private ExteriorLineSourceConfig config;

    private static final class Sector {
        final float[] arrivals, losses, pitches, firstMoment, secondMoment;
        final BiquadFilter loadedSpan = new BiquadFilter();
        final BiquadFilter lowpass = new BiquadFilter();
        final EarPath ears;
        final NoiseGenerator roughness;
        final BiquadFilter bending = new BiquadFilter();
        final BiquadFilter surface = new BiquadFilter();
        final BiquadFilter radiation = new BiquadFilter();
        final float pan;
        float start, end, storedPower, storedLoss, storedPitch;
        float storedFirst, storedSecond, spanGain, lastSpanGain;

        Sector(int size, int rate, float soundSpeed, float pan, long seed) {
            arrivals = new float[size];
            losses = new float[size];
            pitches = new float[size];
            firstMoment = new float[size];
            secondMoment = new float[size];
            ears = new EarPath(rate, soundSpeed);
            this.pan = pan;
            roughness = new NoiseGenerator(seed);
        }

        void receive(int index, float energy, float loss, float pitch, float frequency) {
            firstMoment[index] += energy * frequency;
            secondMoment[index] += energy * frequency * frequency;
            arrivals[index] += energy;
            losses[index] += energy * loss;
            pitches[index] += energy * pitch;
        }

        void advance(int bin, int rate, float retention, float scatter) {
            start = end;
            lastSpanGain = spanGain;
            // Propagate energy, spectral loss and receiver pitch together through
            // the late field. A scattered path loses highs on each round trip.
            float energy = arrivals[bin], loss = losses[bin], pitchSum = pitches[bin];
            float mean = firstMoment[bin], square = secondMoment[bin];
            float injected = scatter * (1 - retention);
            storedPower = storedPower * retention + energy * injected;
            storedLoss = storedLoss * retention + loss * injected;
            storedPitch = storedPitch * retention + pitchSum * injected;
            storedFirst = storedFirst * retention + mean * injected;
            storedSecond = storedSecond * retention + square * injected;
            if (storedPower < 1e-14f) storedPower = storedLoss = storedPitch = storedFirst = storedSecond = 0;
            energy += storedPower;
            loss += storedLoss + storedPower / (3900 * 3900);
            pitchSum += storedPitch;
            end = (float) Math.sqrt(energy);
            if (energy > 1e-28f) {
                // Approximate a mixture of paths by its power-weighted inverse cutoff squared.
                float pitch = FastMath.clamp(pitchSum / energy, .5f, 1.5f);
                float hz = pitch * (float) Math.sqrt(energy / Math.max(1e-35f, loss));
                // Approximate overlapping loaded spans by the centre and width
                // of their received spectrum. Preserve area as the spread grows.
                float center = (mean + storedFirst) / energy;
                float variance = Math.max(0, (square + storedSecond) / energy - center * center);
                // Convert the variance to a Gaussian FWHM² (8 ln 2).
                float width = center / SPAN_Q;
                float bandwidth = (float) Math.sqrt(width * width + FWHM_SQUARED * variance);
                spanGain = 3.0f * (float) Math.sqrt(width / bandwidth);
                loadedSpan.configure(BiquadFilter.FilterType.BANDPASS, rate, center, center / bandwidth, 0);
                // A moving listener crosses wavefronts of a stationary track.
                // Its velocity, rather than the closing speed of both trains, shifts these modes.
                bending.configure(BiquadFilter.FilterType.BANDPASS, rate, 965 * pitch, 3.5f, 0);
                radiation.configure(BiquadFilter.FilterType.BANDPASS, rate, 2150 * pitch, 1.8f, 0);
                surface.configure(BiquadFilter.FilterType.BANDPASS, rate, 4750 * pitch, 1.5f, 0);
                lowpass.configure(BiquadFilter.FilterType.LOWPASS, rate, hz, .71f, 0);
            }
            arrivals[bin] = losses[bin] = pitches[bin] = firstMoment[bin] = secondMoment[bin] = 0;
        }

        float render(int begin, int count, float fraction, float step, float[] left, float[] right, float window) {
            if (start == 0 && end == 0) return 0;
            float peak = 0;
            for (int i = begin; i < begin + count; i++) {
                float force = roughness.nextWhite();
                // Bending dominates at range. Short-wave contact texture is lost
                // first to contact averaging, air absorption and late reflections.
                float span = FastMath.lerp(lastSpanGain, spanGain, fraction) * loadedSpan.processSample(force);
                float vibration = lowpass.processSample(span
                        + 2.6f * bending.processSample(force)
                        + 2.0f * radiation.processSample(force)
                        + 1.2f * surface.processSample(force));
                peak = Math.max(peak, ears.add(vibration, pan, window * FastMath.lerp(start, end, fraction), left, right, i));
                fraction += step;
            }
            return peak;
        }

        void reset() {
            Arrays.fill(arrivals, 0);
            Arrays.fill(losses, 0);
            Arrays.fill(pitches, 0);
            Arrays.fill(firstMoment, 0);
            Arrays.fill(secondMoment, 0);
            storedFirst = storedSecond = spanGain = lastSpanGain = 0;
            loadedSpan.resetState();
            lowpass.resetState();
            start = end = storedPower = storedLoss = storedPitch = 0;
            ears.reset();
            bending.resetState();
            surface.resetState();
            radiation.resetState();
        }
    }

    TrackRadiation(int rate, int maxBlock, float soundSpeed, int maxDelaySamples, long seed) {
        this.rate = rate;
        cell = Math.max(maxBlock, rate / 200);
        int size = 8;
        while (size * cell < maxDelaySamples + EXTENT / RAIL_SPEED * rate + 4 * cell) size *= 2;
        mask = size - 1;
        for (int i = 0; i < DIRECTIONS; i++) {
            sectors[i] = new Sector(size, rate, soundSpeed, 2f * i / (DIRECTIONS - 1) - 1,
                    seed ^ (0x3e1562dL + 1741L * i));
        }
    }

    void reset() {
        if (enabled) for (Sector sector : sectors) sector.reset();
        enabled = false;
        bin = phase = 0;
    }

    void begin(ListenerContext ear, ExteriorLineSourceConfig cfg, float soundSpeed, float maxRange,
               float busGain, int frames, boolean reflections) {
        if (busGain <= 0 || cfg.exteriorWheelRailGain <= 0) {
            reset();
            return;
        }
        enabled = true;
        listener = ear;
        config = cfg;
        speed = soundSpeed;
        range = maxRange;
        float earSpeed2 = ear.vx * ear.vx + ear.vy * ear.vy + ear.vz * ear.vz;
        movingEar = earSpeed2 > .01f && earSpeed2 < speed * speed * .95f;
        waveDenominator = speed * speed - earSpeed2;
        // Image-source approximation of repeated reflections. Effective cross-section,
        // scattering and escape losses are estimates, not a measured station response.
        imageSpacing = ear.environmentType == EnvironmentType.TUNNEL ? 10 : 16;
        survival = !reflections ? 0 : switch (ear.environmentType) {
            case STATION_PLATFORM -> .92f;
            case TUNNEL -> .93f;
            case NOISE_BARRIER -> .70f;
            case VIADUCT -> .42f;
            default -> 0;
        };
        // Approximate mean oblique round trip by twice the image spacing.
        // The state drains on the audio clock, independent of speed and consist length.
        retention = survival == 0 ? 0 : (float) Math.pow(survival, speed * cell / (2 * imageSpacing * rate));
        scatter = survival * survival * survival * 2.2f;
        float gain = busGain * cfg.exteriorWheelRailGain / (float) Math.sqrt(1 + scatter);
        blockWeight = gain * gain * frames / cell;
        // Approximate air loss proportional to distance and frequency squared.
        // Use the same near and 260 m endpoint frequencies as the compact paths.
        float nearHz = Math.max(10, cfg.airAbsorptionCutoffNearHz);
        float farHz = Math.max(10, cfg.airAbsorptionCutoffFarHz);
        nearLoss = 1 / (nearHz * nearHz);
        airLossPerMeter = Math.max(0, 1 / (farHz * farHz) - nearLoss) / 260;
        rightX = ear.forwardY * ear.upZ - ear.forwardZ * ear.upY;
        rightY = ear.forwardZ * ear.upX - ear.forwardX * ear.upZ;
        rightZ = ear.forwardX * ear.upY - ear.forwardY * ear.upX;
        float len = (float) Math.sqrt(rightX * rightX + rightY * rightY + rightZ * rightZ);
        if (len > 1e-5f) { rightX /= len; rightY /= len; rightZ /= len; }
        else { rightX = rightY = 0; rightZ = 1; }
    }

    void excite(CarriageRuntimeState car, BogieRuntimeState bogie, WheelRailAcousticProfile rail, float trainSpeed,
                float x, float y, float z, float strength, float contactPower) {
        if (!enabled || rail == null || trainSpeed < .15f || rail.midBandGain <= 0) return;
        // One loaded bay of 60 kg/m rail on its effective pad stiffness.
        seatHz = (float) Math.sqrt(1e6 * Math.max(1, rail.padStiffnessMNPerMeter)
                / (60 * Math.max(.1f, rail.supportSpacingMeters))) / (2 * FastMath.PI);
        vx = bogie.vx;
        vy = bogie.vy;
        vz = bogie.vz;
        float decay = FastMath.clamp(rail.railDecayDbPerMeter, .2f, 3f);
        if (decay != previousDecay) {
            // Integral of 10^(-decay*|s|/10) in each patch. Unit total energy
            // over both rails and both directions, independent of quadrature step.
            double k = Math.log(10) * .1 * decay;
            double normalization = .25 / (1 - Math.exp(-k * EXTENT));
            double lo = 0, start = 1;
            for (int i = 0; i < EDGES.length; i++) {
                double width = EDGES[i] - lo;
                double end = Math.exp(-k * EDGES[i]);
                weights[i] = (float) (normalization * (start - end));
                // Use the energy centroid, not the midpoint, for geometric spreading and delay.
                offsets[i] = (float) (lo + 1 / k - width * end / (start - end));
                lo = EDGES[i];
                start = end;
            }
            previousDecay = decay;
        }
        float force = WheelRailSource.rollingAmplitude(rail, trainSpeed) * rail.midBandGain * strength;
        float power = blockWeight * force * force * contactPower;
        if (listener.environmentType == EnvironmentType.NOISE_BARRIER) power *= .13f;
        if (!(power > 0)) return;
        // Spatial roughness maps to temporal frequency f = v / wavelength.
        // Estimate a short-wavelength rolloff at 12 mm due to the contact patch.
        float period = .012f / trainSpeed;
        contactLoss = period * period + nearLoss;
        // Local track tangent, also usable on curved consists. Height is rail-relative.
        float dx = x - listener.x, dy = (y - listener.y) - 1.2f, dz = z - listener.z;
        float limit = range + EXTENT + 1;
        if (dx * dx + dy * dy + dz * dz > limit * limit) return;
        // The image train is much farther away than the dominant loaded rail length.
        // Integrate one equivalent contact per bogie for those longer paths.
        if (survival > 0) {
            float weight = 2 * power;
            for (int order = 1; order <= 18 && weight > .002f * power; order++) {
                float height = imageSpacing * order;
                weight *= survival;
                propagate(dx, dy, dz, 0, weight, height * height);
            }
        }
        for (int railSide = -1; railSide <= 1; railSide += 2) {
            float ox = dx - railSide * HALF_GAUGE * car.forwardZ;
            float oz = dz + railSide * HALF_GAUGE * car.forwardX;
            for (int k = 0; k < EDGES.length; k++) {
                float s = offsets[k];
                if (weights[k] < 1e-6f) break;
                float weight = power * weights[k];
                float alongX = s * car.forwardX, alongY = s * car.forwardY, alongZ = s * car.forwardZ;
                patch(ox + alongX, dy + alongY, oz + alongZ, s, weight);
                patch(ox - alongX, dy - alongY, oz - alongZ, s, weight);
            }
        }
    }

    private void patch(float x, float y, float z, float s, float power) {
        propagate(x, y, z, s / RAIL_SPEED, power, 0);
    }

    private void propagate(float x, float y, float z, float delay, float power, float image2) {
        // Find the intersection of a wave emitted after the structural delay with
        // the listener trajectory. Works in the host-centred meeting coordinates too.
        float pitch = 1;
        if (movingEar) {
            x -= listener.vx * delay;
            y -= listener.vy * delay;
            z -= listener.vz * delay;
            float dot = x * listener.vx + y * listener.vy + z * listener.vz;
            float dist2 = x * x + y * y + z * z + image2;
            float dt = ((float) Math.sqrt(dot * dot + waveDenominator * dist2) - dot) / waveDenominator;
            x -= listener.vx * dt;
            y -= listener.vy * dt;
            z -= listener.vz * dt;
            pitch += (x * listener.vx + y * listener.vy + z * listener.vz)
                    / (speed * Math.max(.1f, speed * dt));
        }
        float r2 = x * x + y * y + z * z + image2;
        if (r2 >= range * range) return;
        float r = (float) Math.sqrt(r2);
        float pan = (x * rightX + y * rightY + z * rightZ) / Math.max(.01f, r);
        float direction = FastMath.clamp((1 + pan) * .5f, 0, 1) * (DIRECTIONS - 1);
        int index = Math.min((int) direction, DIRECTIONS - 2);
        float part = direction - index;
        float edge = FastMath.clamp(4 * (1 - r / range), 0, 1);
        float window = edge * edge * (3 - 2 * edge);
        float radius = Math.max(1, config.minEffectiveRadiusMeters);
        float ref = config.referenceDistanceMeters;
        float emitted = power * window * window * ref * ref;
        // A patch is stationary, but the locus of the applied force moves.
        // d(t + |s| / c_rail + r / c_air)/dt gives the moving-load ratio.
        float radial = (vx * x + vy * y + vz * z) / Math.max(.01f, r);
        float loadDoppler = speed / Math.max(.35f * speed, speed + radial);
        float frequency = seatHz * pitch * loadDoppler;
        float loss = contactLoss + airLossPerMeter * r;
        deposit(index, part, delay + r / speed, emitted / (r2 + radius * radius), loss, pitch, frequency);
        // The ground image is integrated in power here. Compact moving sources
        // retain phase-coherent interference in FiniteLineSource.
        if (image2 == 0 && config.groundReflectionGain > 0 && y <= .30f) {
            float mirror = y - .60f;
            image2 = r2 - y * y + mirror * mirror;
            float g = Math.min(1, config.groundReflectionGain);
            deposit(index, part, delay + (float) Math.sqrt(image2) / speed,
                    emitted * g * g / (image2 + radius * radius), loss, pitch, frequency);
        }
    }

    private void deposit(int i, float pan, float delay, float energy, float loss, float pitch, float frequency) {
        float arrival = (phase + delay * rate) / cell;
        int offset = (int) arrival;
        if (offset >= mask - 1) return;
        int a = (bin + offset) & mask, b = (a + 1) & mask;
        float last = energy * (arrival - offset), first = energy - last;
        sectors[i].receive(a, first * (1 - pan), loss, pitch, frequency);
        sectors[i].receive(b, last * (1 - pan), loss, pitch, frequency);
        sectors[i + 1].receive(a, first * pan, loss, pitch, frequency);
        sectors[i + 1].receive(b, last * pan, loss, pitch, frequency);
    }

    // Fade any remaining late energy before the caller recycles the consist.
    float render(float[] left, float[] right, int frames, float window) {
        if (!enabled) return 0;
        float peak = 0;
        int start = 0;
        while (start < frames) {
            int count = Math.min(frames - start, cell - phase);
            for (Sector sector : sectors)
                peak = Math.max(peak, sector.render(start, count, phase / (float) cell, 1f / cell, left, right, window));
            start += count;
            phase += count;
            if (phase == cell) {
                for (Sector sector : sectors) sector.advance(bin, rate, retention, scatter);
                phase = 0;
                bin = (bin + 1) & mask;
            }
        }
        return peak;
    }
}
