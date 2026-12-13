package willow.train.prismriver.propagation;

import java.util.Arrays;
import willow.train.prismriver.aggregation.TractionClusterAggregator;
import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.dsp.VariableDelayLine;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.MotorState;
import willow.train.prismriver.profile.*;
import willow.train.prismriver.source.*;
import willow.train.prismriver.source.AerodynamicSource.Region;

/** Dry signals shared by propagation taps. Stream count controls noise correlation, never site count. */
final class ExteriorSignals {
    final class Stream {
        final VariableDelayLine history;
        final AerodynamicSource aero;
        final WheelRailSource wheel;
        final Region region;
        final BiquadFilter tread = new BiquadFilter();
        private final BiquadFilter roofWake = new BiquadFilter();
        private final BiquadFilter roofEdge = new BiquadFilter();
        private final BiquadFilter roofSpray = new BiquadFilter();
        final BiquadFilter bodyBand = new BiquadFilter();
        final BiquadFilter rumbleShelf = new BiquadFilter();

        Stream(Region region, long seed, int capacity) {
            seed ^= salt;
            this.region = region;
            history = new VariableDelayLine(capacity);
            aero = new AerodynamicSource(seed, region);
            wheel = region == Region.CAVITY ? new WheelRailSource(seed + 113) : null;
        }

        // Two scales of separated flow in the collector / fairing region.
        // Frequencies scale as St * |U| / D. Effective St/D is estimated from
        // the two moving spectral envelopes, not assigned to an individual rod.
        // Scatter the existing turbulence before propagation. No independent
        // trigger, oscillator or gain change on the rest of the train.
        private void scatterRoof(float airSpeed, float scatter) {
            float wake = FastMath.clamp(3.65f * airSpeed, 70, 650);
            float edge = FastMath.clamp(71 * airSpeed, 1200, .36f * rate);
            roofWake.configure(BiquadFilter.FilterType.BANDPASS, rate, wake, 5.6f, 0);
            roofEdge.configure(BiquadFilter.FilterType.BANDPASS, rate, edge, 4.4f, 0);
            roofSpray.configure(BiquadFilter.FilterType.BANDPASS, rate, 1.85f * edge, 2.1f, 0);
            for (int i = 0; i < n; i++) {
                float incident = scratch[i];
                scratch[i] = incident + scatter * (9.0f * roofWake.processSample(incident)
                        + 12.5f * roofEdge.processSample(incident) + 5f * roofSpray.processSample(incident));
            }
            roofWake.flushState();
            roofEdge.flushState();
            roofSpray.flushState();
        }

        void write(AerodynamicAcousticProfile air, WheelRailAcousticProfile rail,
                   float airSpeed, float tunnelGain, AudioSnapshot snap) {
            Arrays.fill(sum, 0, n, 0);
            if (air != null && gain(SourceBus.AERODYNAMIC) > 0) {
                aero.renderBlock(air, airSpeed, scratch, n, rate, false);
                // Bring out the body of each rush below the bright turbulent hiss.
                float center = switch (region) {
                    case NOSE -> 430;
                    case WAKE -> 155;
                    case GAP -> 275;
                    case CAVITY -> 350;
                    default -> 225;
                };
                bodyBand.configure(BiquadFilter.FilterType.PEAKING,
                        rate, center, .72f, region == Region.ROOF ? 1 : 4.3f);
                bodyBand.processBlockInPlace(scratch, n);
                // Avoid piling the same brown-noise floor under every moving surface.
                // Keep the wake heavy and open up the middle of the passing consist.
                float shelf = switch (region) {
                    case WAKE -> -1.2f;
                    case CAVITY, BODY -> -7.4f;
                    default -> -5.4f;
                };
                rumbleShelf.configure(BiquadFilter.FilterType.LOWSHELF, rate, 170, .71f, shelf);
                rumbleShelf.processBlockInPlace(scratch, n);
                if (region == Region.ROOF && air.roofScatterGain > 0)
                    scatterRoof(airSpeed, FastMath.clamp(air.roofScatterGain, 0, 1));
                add(SourceBus.AERODYNAMIC, tunnelGain * preset.exterior.exteriorAeroGain * 0.24f);
            }
            if (wheel != null && rail != null && gain(SourceBus.WHEEL_RAIL) > 0) {
                wheel.renderBlock(rail, snap.trainSpeedMps, snap.events.curveFlangeIntensity, scratch, n, rate, true);
                // Retain a moving wheel component against the fixed track field.
                // The same sample still passes through retarded time and Doppler.
                float v = Math.abs(snap.trainSpeedMps);
                float moving = v * v / (v * v + 55 * 55);
                tread.configure(BiquadFilter.FilterType.HIGHSHELF, rate, 1500, .74f, 14 * moving);
                tread.processBlockInPlace(scratch, n);
                add(SourceBus.WHEEL_RAIL, .40f * preset.exterior.exteriorWheelRailGain);
            }
            history.writeBlock(sum, n);
        }
    }

    final class Drive {
        final ElectromagneticSource em;
        private final MountRadiation mount = new MountRadiation(scratch.length);
        final GearboxSource gear;
        private long lastBlock = -1;
        private final UnderframeResponse bay = new UnderframeResponse();
        final MotorMechanicalSource mechanical;
        final VariableDelayLine history;

        Drive(long seed, int capacity) {
            seed ^= salt;
            em = new ElectromagneticSource(seed);
            gear = new GearboxSource(seed + 31);
            mechanical = new MotorMechanicalSource(seed + 71);
            history = new VariableDelayLine(capacity);
        }

        void write(BogieAcousticProfile bp, MotorState state, float pitch, String carbodyId, long block) {
            if (lastBlock != block - 1) {
                bay.reset();
            }
            lastBlock = block;
            Arrays.fill(sum, 0, n, 0);
            CarbodyAcousticProfile body = preset.getCarbody(carbodyId);
            if (body == null) body = preset.getFallbackCarbody();
            if (bp != null) {
                if (gain(SourceBus.ELECTROMAGNETIC) > 0 && bp.motorProfileRef != null) {
                    mount.render(em, preset.getMotor(bp.motorProfileRef), state, scratch, n, rate, pitch, body);
                    add(SourceBus.ELECTROMAGNETIC, .66f * motorWeight);
                }
                if (gain(SourceBus.GEARBOX) > 0 && bp.gearboxProfileRef != null) {
                    gear.renderBlock(preset.getGearbox(bp.gearboxProfileRef), state, scratch, n, rate, pitch);
                    add(SourceBus.GEARBOX, .46f * mechanicalWeight * preset.exterior.exteriorGearboxGain);
                }
                if (gain(SourceBus.MOTOR_MECHANICAL) > 0 && bp.mechanicalProfileRef != null) {
                    mechanical.renderBlock(preset.getMechanical(bp.mechanicalProfileRef), state,
                            blower, scratch, n, rate, pitch);
                    add(SourceBus.MOTOR_MECHANICAL, 0.64f * mechanicalWeight * preset.exterior.exteriorMechGain);
                }
            }
            bay.direct(sum, n, rate, body);
            history.writeBlock(sum, n);
        }
    }

    private final long salt;
    float motorWeight;
    private float mechanicalWeight;
    final Stream[] wheels, bodies, gaps, roofs;
    final Stream nose, wake;
    final Drive[] cluster = new Drive[TractionClusterAggregator.MAX_CLUSTERS];
    final Drive[] local;
    private final float[] scratch, sum;
    private VehiclePreset preset;
    private float[] gains, peaks;
    private boolean[] muted;
    private boolean blower;
    private int n;
    private final float rate;

    ExteriorSignals(int sampleRate, int block, int capacity, int bogies, long seed) {
        salt = seed * 0x9E3779B97F4A7C15L;
        rate = sampleRate;
        sum = new float[block];
        scratch = new float[block];
        wheels = streams(Region.CAVITY, 4, 13001, capacity);
        bodies = streams(Region.BODY, 3, 14003, capacity);
        gaps = streams(Region.GAP, 3, 15107, capacity);
        roofs = streams(Region.ROOF, 2, 16547, capacity);
        nose = new Stream(Region.NOSE, 17029, capacity);
        wake = new Stream(Region.WAKE, 18013, capacity);
        for (int i = 0; i < cluster.length; i++) cluster[i] = new Drive(19501L + 103L * i, capacity);
        local = new Drive[bogies];
        // Oscillator mode needs only the path difference to the ground image.
        for (int i = 0; i < bogies; i++) local[i] = new Drive(20011L + 353L * i, block + sampleRate / 100);
    }

    private Stream[] streams(Region region, int count, int seed, int capacity) {
        Stream[] s = new Stream[count];
        for (int i = 0; i < count; i++) s[i] = new Stream(region, seed + 283L * i, capacity);
        return s;
    }

    float gain(SourceBus bus) {
        return muted[bus.ordinal()] ? 0 : gains[bus.ordinal()];
    }

    private void add(SourceBus bus, float scale) {
        int index = bus.ordinal();
        float peak = peaks[index], g = gain(bus) * scale;
        for (int i = 0; i < n; i++) {
            float x = scratch[i] * g;
            sum[i] += x;
            peak = Math.max(peak, Math.abs(x));
        }
        peaks[index] = peak;
    }

    void prepare(VehiclePreset p, AudioSnapshot snap, float windSpeed, float tunnelGain,
                 float[] busGains, boolean[] busMuted, float[] busPeaks, int frames) {
        preset = p;
        var ext = p.exterior;
        float kmh = Math.abs(snap.trainSpeedMps) * 3.6f;
        float blend = FastMath.clamp((kmh - ext.exteriorEmRolloffStartKmh)
                / Math.max(1, ext.exteriorEmRolloffEndKmh - ext.exteriorEmRolloffStartKmh), 0, 1);
        blend = blend * blend * (3 - 2 * blend);
        motorWeight = FastMath.lerp(ext.exteriorEmLowSpeedGain, ext.exteriorEmHighSpeedFloor, blend);
        mechanicalWeight = 1 / (1 + kmh * kmh / 32000);
        n = frames;
        gains = busGains;
        muted = busMuted;
        peaks = busPeaks;
        blower = snap.events.tractionBlowerEnabled;
        CarbodyAcousticProfile car = p.getCarbody(snap.carriages[0].carbodyProfileId);
        if (car == null) car = p.getFallbackCarbody();
        AerodynamicAcousticProfile body = car == null ? null : p.getAero(car.carbodyAeroProfileRef);
        AerodynamicAcousticProfile roof = car == null ? null : p.getAero(car.roofEquipmentAeroProfileRef);
        BogieAcousticProfile axle = p.getBogie(p.defaultPoweredBogieProfileRef);
        if (axle == null && snap.bogieCount > 0) axle = p.getBogie(snap.bogies[0].bogieProfileId);
        WheelRailAcousticProfile wr = axle == null ? null : p.getWheelRail(axle.wheelRailProfileRef);
        if (wr == null) wr = p.getFallbackWheelRail();
        AerodynamicAcousticProfile cavity = axle == null ? null : p.getAero(axle.aeroProfileRef);
        for (Stream s : wheels) s.write(cavity, wr, windSpeed, tunnelGain, snap);
        for (Stream s : bodies) s.write(body, null, windSpeed, tunnelGain, snap);
        for (Stream s : gaps) s.write(body, null, windSpeed, tunnelGain, snap);
        for (Stream s : roofs) s.write(roof, null, windSpeed, tunnelGain, snap);
        nose.write(body, null, windSpeed, tunnelGain, snap);
        wake.write(body, null, windSpeed, tunnelGain, snap);
    }
}
