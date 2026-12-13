package willow.train.prismriver.propagation;

import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.graph.LocalSourceResolver;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.BogieRuntimeState;
import willow.train.prismriver.physics.CarriageRuntimeState;
import willow.train.prismriver.profile.AerodynamicAcousticProfile;
import willow.train.prismriver.profile.BogieAcousticProfile;
import willow.train.prismriver.profile.CarbodyAcousticProfile;
import willow.train.prismriver.profile.VehiclePreset;
import willow.train.prismriver.profile.WheelRailAcousticProfile;
import willow.train.prismriver.source.AerodynamicSource;
import willow.train.prismriver.source.AuxiliarySource;
import willow.train.prismriver.source.ElectromagneticSource;
import willow.train.prismriver.source.GearboxSource;
import willow.train.prismriver.source.MotorMechanicalSource;
import willow.train.prismriver.source.WheelRailSource;

/**
 * Independent Driver Cab acoustic propagation router (Section 6.4).
 * Uses its own parameterized filter bank and front-windshield aero balance;
 * never reuses the passenger cabin filter chain.
 */
public final class DriverCabTransfer {

    private final LocalSourceResolver resolver;
    private final ElectromagneticSource emVoice;
    private final MountRadiation mount;
    private final GearboxSource gearVoice;
    private final MotorMechanicalSource mechVoice;
    private final WheelRailSource wheelVoice;
    private final AerodynamicSource noseAeroVoice;
    private final AerodynamicSource bogieAeroVoice;
    private final AuxiliarySource cabAuxVoice;

    private final BiquadFilter cabFloor = new BiquadFilter();
    private final BiquadFilter cabHighpass = new BiquadFilter();
    private final BiquadFilter cabTractionLowpass = new BiquadFilter();
    private final BiquadFilter cabWindshieldBand = new BiquadFilter();

    private final float[] scratch;
    private int lastCab = -1;
    private long lastEpoch = Long.MIN_VALUE;
    private final UnderframeResponse bay = new UnderframeResponse();
    private final float[] tractionBuf;
    private final float[] aeroBuf;
    private final float[] wheelBuf;
    private final float[] auxBuf;
    private String lastActiveStageId = "OFF";

    public DriverCabTransfer(int maxCarriages, int maxBlockSamples) {
        this(maxCarriages, maxBlockSamples, 0L);
    }

    public DriverCabTransfer(int maxCarriages, int maxBlockSamples, long seedOffset) {
        long s = seedOffset * 0x9E3779B97F4A7C15L;
        this.resolver = new LocalSourceResolver(maxCarriages);
        this.emVoice = new ElectromagneticSource(8101L ^ s);
        this.gearVoice = new GearboxSource(8203L ^ s);
        this.mechVoice = new MotorMechanicalSource(8307L ^ s);
        this.wheelVoice = new WheelRailSource(8411L ^ s);
        this.noseAeroVoice = new AerodynamicSource(8513L ^ s, AerodynamicSource.Region.NOSE);
        this.bogieAeroVoice = new AerodynamicSource(8551L ^ s, AerodynamicSource.Region.CAVITY);
        this.cabAuxVoice = new AuxiliarySource(8617L ^ s);
        mount = new MountRadiation(maxBlockSamples);
        this.scratch = new float[maxBlockSamples];
        this.tractionBuf = new float[maxBlockSamples];
        this.aeroBuf = new float[maxBlockSamples];
        this.wheelBuf = new float[maxBlockSamples];
        this.auxBuf = new float[maxBlockSamples];
    }

    public String getLastActiveStageId() { return lastActiveStageId; }

    public void renderBlock(VehiclePreset preset, VehicleAcousticGraph.TopologySnapshot topo,
                            AudioSnapshot snap, float[] busGains, boolean[] busMuted,
                            float[] outL, float[] outR, float[] busPeaks,
                            int frames, float sampleRate) {
        for (int i = 0; i < frames; i++) {
            tractionBuf[i] = 0.0f;
            aeroBuf[i] = 0.0f;
            wheelBuf[i] = 0.0f;
            auxBuf[i] = 0.0f;
        }
        if (preset == null || topo == null || snap == null || snap.carriageCount == 0) return;

        int cabCarIdx = Math.max(0, Math.min(snap.carriageCount - 1, snap.listener.carriageIndex));
        CarriageRuntimeState cabCar = snap.carriages[cabCarIdx];
        CarbodyAcousticProfile carProfile = preset.getCarbody(cabCar.carbodyProfileId);
        if (carProfile == null && preset.defaultCarbodyProfileRef != null) {
            carProfile = preset.getCarbody(preset.defaultCarbodyProfileRef);
        }
        if (carProfile == null) {
            carProfile = preset.getFallbackCarbody();
        }
        if (carProfile == null) return;

        // Driver cab hears its own car plus immediate trailing motor car (crucial on 14M2T where head car is trailer!)
        int resolved = resolver.resolve(topo, snap, cabCarIdx, 1, 45.0f);
        BogieRuntimeState nearestPowered = null;
        int nearestPoweredHop = 99;
        WheelRailAcousticProfile wrProfile = null;
        AerodynamicAcousticProfile bogieAeroProf = null;

        for (int r = 0; r < resolved; r++) {
            int carIdx = resolver.resolvedCarriageIndices[r];
            int hop = resolver.resolvedHopDistance[r];
            int[] bList = topo.carriageBogies[carIdx];
            for (int b = 0; b < bList.length; b++) {
                int bi = bList[b];
                if (bi < 0 || bi >= snap.bogieCount) continue;
                BogieRuntimeState bs = snap.bogies[bi];
                if (!bs.active) continue;
                BogieAcousticProfile bp = preset.getBogie(bs.bogieProfileId);
                if (bp == null) continue;
                if (hop == 0 && wrProfile == null && bp.wheelRailProfileRef != null) {
                    wrProfile = preset.getWheelRail(bp.wheelRailProfileRef);
                }
                if (hop == 0 && bogieAeroProf == null && bp.aeroProfileRef != null) {
                    bogieAeroProf = preset.getAero(bp.aeroProfileRef);
                }
                if (bs.powered && (nearestPowered == null || hop < nearestPoweredHop)) {
                    nearestPowered = bs;
                    nearestPoweredHop = hop;
                }
            }
        }

        float emG = busMuted[SourceBus.ELECTROMAGNETIC.ordinal()] ? 0.0f : busGains[SourceBus.ELECTROMAGNETIC.ordinal()];
        float gbG = busMuted[SourceBus.GEARBOX.ordinal()] ? 0.0f : busGains[SourceBus.GEARBOX.ordinal()];
        float mcG = busMuted[SourceBus.MOTOR_MECHANICAL.ordinal()] ? 0.0f : busGains[SourceBus.MOTOR_MECHANICAL.ordinal()];
        float wrG = busMuted[SourceBus.WHEEL_RAIL.ordinal()] ? 0.0f : busGains[SourceBus.WHEEL_RAIL.ordinal()];
        float aeG = busMuted[SourceBus.AERODYNAMIC.ordinal()] ? 0.0f : busGains[SourceBus.AERODYNAMIC.ordinal()];
        float axG = busMuted[SourceBus.AUXILIARY.ordinal()] ? 0.0f : busGains[SourceBus.AUXILIARY.ordinal()];

        lastActiveStageId = "OFF";
        if (nearestPowered != null) {
            BogieAcousticProfile bp = preset.getBogie(nearestPowered.bogieProfileId);
            float hopAtten = (nearestPoweredHop == 0) ? 1.0f : 0.52f;
            if (bp != null) {
                if (emG > 0.0f && bp.motorProfileRef != null) {
                    mount.render(emVoice, preset.getMotor(bp.motorProfileRef), nearestPowered.motor,
                            scratch, frames, sampleRate, 1, carProfile);
                    lastActiveStageId = emVoice.getActiveStageId();
                    addPeak(scratch, tractionBuf, frames, emG * hopAtten, busPeaks, SourceBus.ELECTROMAGNETIC.ordinal());
                }
                if (gbG > 0.0f && bp.gearboxProfileRef != null) {
                    gearVoice.renderBlock(preset.getGearbox(bp.gearboxProfileRef), nearestPowered.motor, scratch, frames, sampleRate, 1.0f);
                    addPeak(scratch, tractionBuf, frames, gbG * hopAtten, busPeaks, SourceBus.GEARBOX.ordinal());
                }
                if (mcG > 0.0f && bp.mechanicalProfileRef != null) {
                    mechVoice.renderBlock(preset.getMechanical(bp.mechanicalProfileRef), nearestPowered.motor,
                            snap.events.tractionBlowerEnabled, scratch, frames, sampleRate, 1.0f);
                    addPeak(scratch, tractionBuf, frames, mcG * hopAtten, busPeaks, SourceBus.MOTOR_MECHANICAL.ordinal());
                }
            }
        }

        if (wrG > 0.0f && wrProfile != null) {
            wheelVoice.renderBlock(wrProfile, snap.trainSpeedMps, snap.events.curveFlangeIntensity, wheelBuf, frames, sampleRate);
            scalePeak(wheelBuf, frames, wrG, busPeaks, SourceBus.WHEEL_RAIL.ordinal());
        }

        if (aeG > 0.0f) {
            float relVx = cabCar.vx - snap.listener.ambientWindX;
            float relVy = cabCar.vy - snap.listener.ambientWindY;
            float relVz = cabCar.vz - snap.listener.ambientWindZ;
            float vRel = (float) Math.sqrt(relVx * relVx + relVy * relVy + relVz * relVz);
            float tunnelMul = (snap.listener.environmentType == willow.train.prismriver.api.EnvironmentType.TUNNEL)
                    ? preset.ambient.tunnelAeroBoost : 1.0f;

            AerodynamicAcousticProfile aeroProf = preset.getAero(carProfile.carbodyAeroProfileRef);
            if (aeroProf != null) {
                noseAeroVoice.renderBlock(aeroProf, vRel, aeroBuf, frames, sampleRate, false);
                for (int i = 0; i < frames; i++) aeroBuf[i] *= aeroProf.interiorTransmission * 1.35f * tunnelMul;
            }
            if (bogieAeroProf != null) {
                bogieAeroVoice.renderBlock(bogieAeroProf, vRel, scratch, frames, sampleRate, false);
                for (int i = 0; i < frames; i++) aeroBuf[i] += scratch[i] * bogieAeroProf.interiorTransmission * 0.8f * tunnelMul;
            }
            scalePeak(aeroBuf, frames, aeG, busPeaks, SourceBus.AERODYNAMIC.ordinal());
        }

        if (axG > 0.0f) {
            cabAuxVoice.renderBlock(carProfile.interiorAuxiliaryGain * 1.15f * axG,
                    carProfile.interiorHvacCenterHz * 1.12f, auxBuf, frames, sampleRate);
            float pk = busPeaks[SourceBus.AUXILIARY.ordinal()];
            for (int i = 0; i < frames; i++) pk = Math.max(pk, Math.abs(auxBuf[i]));
            busPeaks[SourceBus.AUXILIARY.ordinal()] = pk;
        }

        if (lastCab != cabCarIdx || lastEpoch != snap.sessionEpoch) {
            bay.reset();
            lastCab = cabCarIdx;
            lastEpoch = snap.sessionEpoch;
        }
        bay.process(tractionBuf, frames, sampleRate, carProfile);
        cabFloor.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, carProfile.airborneCutoffHz, 0.75f, 0);
        cabHighpass.configure(BiquadFilter.FilterType.HIGHPASS, sampleRate, carProfile.driverCabHighpassHz, 0.7f, 0.0f);
        cabTractionLowpass.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, carProfile.driverCabLowpassHz, 0.72f, 0.0f);
        cabWindshieldBand.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, 2600.0f, 0.65f, 0.0f);

        float tG = carProfile.driverCabTractionGain;
        float aG = carProfile.driverCabAeroGain;
        float wG = carProfile.driverCabWheelRailGain * CabinTransfer.rollingTransfer(snap.trainSpeedMps);

        for (int i = 0; i < frames; i++) {
            float tr = cabTractionLowpass.processSample(tractionBuf[i]) * tG;
            float ae = cabWindshieldBand.processSample(aeroBuf[i]) * aG;
            float wr = cabFloor.processSample(wheelBuf[i]) * wG;
            float sum = cabHighpass.processSample(tr + ae + wr) + auxBuf[i];
            outL[i] += sum;
            outR[i] += sum;
        }
        cabFloor.flushState();
        cabHighpass.flushState();
        cabTractionLowpass.flushState();
        cabWindshieldBand.flushState();
    }

    private static void addPeak(float[] src, float[] dst, int frames, float gain, float[] peaks, int idx) {
        float pk = peaks[idx];
        for (int i = 0; i < frames; i++) {
            float v = src[i] * gain;
            dst[i] += v;
            float a = Math.abs(v);
            if (a > pk) pk = a;
        }
        peaks[idx] = pk;
    }

    private static void scalePeak(float[] buf, int frames, float gain, float[] peaks, int idx) {
        float pk = peaks[idx];
        for (int i = 0; i < frames; i++) {
            float v = buf[i] * gain;
            buf[i] = v;
            float a = Math.abs(v);
            if (a > pk) pk = a;
        }
        peaks[idx] = pk;
    }
}
