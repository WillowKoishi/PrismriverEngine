package willow.train.prismriver.propagation;

import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.graph.LocalSourceResolver;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.physics.AudioSnapshot;
import willow.train.prismriver.physics.BogieRuntimeState;
import willow.train.prismriver.physics.CarriageRuntimeState;
import willow.train.prismriver.profile.AerodynamicAcousticProfile;
import willow.train.prismriver.profile.BogieAcousticProfile;
import willow.train.prismriver.profile.CarbodyAcousticProfile;
import willow.train.prismriver.profile.GearboxAcousticProfile;
import willow.train.prismriver.profile.MechanicalAcousticProfile;
import willow.train.prismriver.profile.MotorAcousticProfile;
import willow.train.prismriver.profile.VehiclePreset;
import willow.train.prismriver.profile.WheelRailAcousticProfile;
import willow.train.prismriver.source.AerodynamicSource;
import willow.train.prismriver.source.AuxiliarySource;
import willow.train.prismriver.source.ElectromagneticSource;
import willow.train.prismriver.source.GearboxSource;
import willow.train.prismriver.source.MotorMechanicalSource;
import willow.train.prismriver.source.WheelRailSource;

/**
 * Passenger cabin local acoustic router (Sections 6.2 & 6.3 + v0.2 CarbodyAcousticProfile).
 * Evaluates ONLY self carriage + adjacent coupled carriages via {@link LocalSourceResolver}
 * with independent StructureBorne, Airborne, BodyExcitation, InterCar, and InteriorDirect paths.
 * Zero heap allocation during render.
 */
public final class CabinTransfer {

    private static final int MAX_LOCAL_BOGIE_VOICES = 8;

    private final LocalSourceResolver resolver;
    private final MountRadiation[] mounts = new MountRadiation[MAX_LOCAL_BOGIE_VOICES];
    private final ElectromagneticSource[] emVoices = new ElectromagneticSource[MAX_LOCAL_BOGIE_VOICES];
    private final GearboxSource[] gearVoices = new GearboxSource[MAX_LOCAL_BOGIE_VOICES];
    private final MotorMechanicalSource[] mechVoices = new MotorMechanicalSource[MAX_LOCAL_BOGIE_VOICES];
    private final WheelRailSource wheelRailSelf;
    private final AerodynamicSource carbodyAero;
    private final AerodynamicSource bogieAero;
    private final AerodynamicSource roofAero;
    private final AuxiliarySource auxiliarySource;

    // 3 external paths + inter-car transfer filter banks (continuous state)
    private final BiquadFilter isolation = new BiquadFilter();
    private final BiquadFilter grille = new BiquadFilter();
    private final BiquadFilter floorMode = new BiquadFilter();
    private final BiquadFilter shellMode = new BiquadFilter();
    private final BiquadFilter glazingLp = new BiquadFilter();
    private final BiquadFilter structureBorneLp = new BiquadFilter();
    private final BiquadFilter airborneLp = new BiquadFilter();
    private final BiquadFilter bodyExcitationLp = new BiquadFilter();
    private final BiquadFilter interCarLp = new BiquadFilter();

    // Crossfade smoothing when listener changes carriage
    private long lastEpoch = Long.MIN_VALUE;
    private int lastCarriageIdx = -1;
    private float switchFade = 1.0f;

    // Pre-allocated block scratch buffers
    private final float[] voiceScratch;
    private final UnderframeResponse localBay = new UnderframeResponse();
    private final UnderframeResponse adjacentBay = new UnderframeResponse();
    private final float[] selfTractionBuf;
    private final float[] adjTractionBuf;
    private final float[] aeroBuf;
    private final float[] wheelBuf;
    private final float[] auxBuf;

    private String lastActiveStageId = "OFF";
    private int lastResolvedCarriages = 0;

    public CabinTransfer(int maxCarriages, int maxBlockSamples) {
        this(maxCarriages, maxBlockSamples, 0L);
    }

    public CabinTransfer(int maxCarriages, int maxBlockSamples, long seedOffset) {
        long s = seedOffset * 0x9E3779B97F4A7C15L;
        this.resolver = new LocalSourceResolver(maxCarriages);
        for (int i = 0; i < MAX_LOCAL_BOGIE_VOICES; i++) {
            mounts[i] = new MountRadiation(maxBlockSamples);
            emVoices[i] = new ElectromagneticSource((1001L + i * 97L) ^ s);
            gearVoices[i] = new GearboxSource((2003L + i * 89L) ^ s);
            mechVoices[i] = new MotorMechanicalSource((3007L + i * 83L) ^ s);
        }
        this.wheelRailSelf = new WheelRailSource(4011L ^ s);
        this.carbodyAero = new AerodynamicSource(5017L ^ s);
        this.bogieAero = new AerodynamicSource(5519L ^ s, AerodynamicSource.Region.CAVITY);
        this.roofAero = new AerodynamicSource(6023L ^ s, AerodynamicSource.Region.ROOF);
        this.auxiliarySource = new AuxiliarySource(7031L ^ s);

        this.voiceScratch = new float[maxBlockSamples];
        this.selfTractionBuf = new float[maxBlockSamples];
        this.adjTractionBuf = new float[maxBlockSamples];
        this.aeroBuf = new float[maxBlockSamples];
        this.wheelBuf = new float[maxBlockSamples];
        this.auxBuf = new float[maxBlockSamples];
    }

    public String getLastActiveStageId() { return lastActiveStageId; }
    public int getLastResolvedCarriages() { return lastResolvedCarriages; }

    public void renderBlock(VehiclePreset preset, VehicleAcousticGraph.TopologySnapshot topo,
                            AudioSnapshot snap, int maxHops, float maxDistanceMeters,
                            float[] busGains, boolean[] busMuted,
                            float[] outL, float[] outR, float[] busPeaks,
                            int frames, float sampleRate) {
        renderBlock(preset, topo, snap, maxHops, maxDistanceMeters, busGains, busMuted, outL, outR, busPeaks,
                frames, sampleRate, snap.listener.environmentType == willow.train.prismriver.api.EnvironmentType.TUNNEL);
    }

    private float tunnelAmount;

    public void renderBlock(VehiclePreset preset, VehicleAcousticGraph.TopologySnapshot topo,
                            AudioSnapshot snap, int maxHops, float maxDistanceMeters,
                            float[] busGains, boolean[] busMuted,
                            float[] outL, float[] outR, float[] busPeaks,
                            int frames, float sampleRate, boolean insideTunnel) {
        tunnelAmount += ((insideTunnel ? 1 : 0) - tunnelAmount)
                * (1 - (float) Math.exp(-frames / (sampleRate * .095f)));
        for (int i = 0; i < frames; i++) {
            selfTractionBuf[i] = 0.0f;
            adjTractionBuf[i] = 0.0f;
            aeroBuf[i] = 0.0f;
            wheelBuf[i] = 0.0f;
            auxBuf[i] = 0.0f;
        }
        if (preset == null || topo == null || snap == null || snap.carriageCount == 0) return;

        int lisCarIdx = Math.max(0, Math.min(snap.carriageCount - 1, snap.listener.carriageIndex));

        if (lastCarriageIdx != lisCarIdx || lastEpoch != snap.sessionEpoch) {
            lastEpoch = snap.sessionEpoch;
            lastCarriageIdx = lisCarIdx;
            localBay.reset();
            adjacentBay.reset();
            switchFade = 0.25f;
        }
        if (switchFade < 1.0f) {
            switchFade = Math.min(1.0f, switchFade + (frames / sampleRate) / 0.08f);
        }

        CarriageRuntimeState lisCar = snap.carriages[lisCarIdx];
        CarbodyAcousticProfile carProfile = preset.getCarbody(lisCar.carbodyProfileId);
        if (carProfile == null && preset.defaultCarbodyProfileRef != null) {
            carProfile = preset.getCarbody(preset.defaultCarbodyProfileRef);
        }
        if (carProfile == null) {
            carProfile = preset.getFallbackCarbody();
        }
        if (carProfile == null) return;

        // Resolve ONLY current + adjacent carriages (O(1) bounded by hops + distance)
        int resolvedCars = resolver.resolve(topo, snap, lisCarIdx, maxHops, maxDistanceMeters);
        lastResolvedCarriages = resolvedCars;

        int voiceIdx = 0;
        lastActiveStageId = "OFF";
        float emGain = busMuted[SourceBus.ELECTROMAGNETIC.ordinal()] ? 0.0f : busGains[SourceBus.ELECTROMAGNETIC.ordinal()];
        float gbGain = busMuted[SourceBus.GEARBOX.ordinal()] ? 0.0f : busGains[SourceBus.GEARBOX.ordinal()];
        float mcGain = busMuted[SourceBus.MOTOR_MECHANICAL.ordinal()] ? 0.0f : busGains[SourceBus.MOTOR_MECHANICAL.ordinal()];
        float wrGain = busMuted[SourceBus.WHEEL_RAIL.ordinal()] ? 0.0f : busGains[SourceBus.WHEEL_RAIL.ordinal()];
        float aeGain = busMuted[SourceBus.AERODYNAMIC.ordinal()] ? 0.0f : busGains[SourceBus.AERODYNAMIC.ordinal()];
        float axGain = busMuted[SourceBus.AUXILIARY.ordinal()] ? 0.0f : busGains[SourceBus.AUXILIARY.ordinal()];

        WheelRailAcousticProfile selfWrProfile = null;
        AerodynamicAcousticProfile selfBogieAeroProfile = null;
        int selfPoweredCount = 0;
        int adjPoweredCount = 0;

        // First count powered bogies in resolved set for energy normalization
        for (int r = 0; r < resolvedCars; r++) {
            int carIdx = resolver.resolvedCarriageIndices[r];
            int hop = resolver.resolvedHopDistance[r];
            int[] carBogies = topo.carriageBogies[carIdx];
            for (int b = 0; b < carBogies.length; b++) {
                int bi = carBogies[b];
                if (bi < snap.bogieCount && snap.bogies[bi].active && snap.bogies[bi].powered) {
                    if (hop == 0) selfPoweredCount++; else adjPoweredCount++;
                }
            }
        }
        float selfNorm = selfPoweredCount > 0 ? (1.0f / (float) Math.sqrt(selfPoweredCount)) : 1.0f;
        float adjNorm = adjPoweredCount > 0 ? (1.0f / (float) Math.sqrt(adjPoweredCount)) : 1.0f;
        boolean blowerOn = snap.events.tractionBlowerEnabled;

        for (int r = 0; r < resolvedCars; r++) {
            int carIdx = resolver.resolvedCarriageIndices[r];
            int hop = resolver.resolvedHopDistance[r];
            int[] carBogies = topo.carriageBogies[carIdx];
            float[] targetTraction = (hop == 0) ? selfTractionBuf : adjTractionBuf;
            float normWeight = (hop == 0) ? selfNorm : (adjNorm / (float) hop);

            for (int b = 0; b < carBogies.length && voiceIdx < MAX_LOCAL_BOGIE_VOICES; b++) {
                int bi = carBogies[b];
                if (bi < 0 || bi >= snap.bogieCount) continue;
                BogieRuntimeState bs = snap.bogies[bi];
                if (!bs.active) continue;
                BogieAcousticProfile bp = preset.getBogie(bs.bogieProfileId);
                if (bp == null) continue;

                if (hop == 0 && selfWrProfile == null && bp.wheelRailProfileRef != null) {
                    selfWrProfile = preset.getWheelRail(bp.wheelRailProfileRef);
                }
                if (hop == 0 && selfBogieAeroProfile == null && bp.aeroProfileRef != null) {
                    selfBogieAeroProfile = preset.getAero(bp.aeroProfileRef);
                }

                if (bs.powered) {
                    float rad = bp.radiationGain * normWeight;
                    if (emGain > 0.0f && bp.motorProfileRef != null) {
                        MotorAcousticProfile mp = preset.getMotor(bp.motorProfileRef);
                        mounts[voiceIdx].render(emVoices[voiceIdx], mp, bs.motor, voiceScratch, frames, sampleRate, 1, carProfile);
                        if (hop == 0 || "OFF".equals(lastActiveStageId)) {
                            lastActiveStageId = emVoices[voiceIdx].getActiveStageId();
                        }
                        // Apply dedicated sealed-cabin VVVF insulation factor (realistic softer cabin EM presence)
                        accumulateWithPeak(voiceScratch, targetTraction, frames,
                                emGain * rad * carProfile.cabinVvvfGain, busPeaks, SourceBus.ELECTROMAGNETIC.ordinal());
                    }
                    if (gbGain > 0.0f && bp.gearboxProfileRef != null) {
                        GearboxAcousticProfile gp = preset.getGearbox(bp.gearboxProfileRef);
                        gearVoices[voiceIdx].renderBlock(gp, bs.motor, voiceScratch, frames, sampleRate, 1.0f);
                        accumulateWithPeak(voiceScratch, targetTraction, frames, gbGain * rad, busPeaks, SourceBus.GEARBOX.ordinal());
                    }
                    if (mcGain > 0.0f && bp.mechanicalProfileRef != null) {
                        MechanicalAcousticProfile mcp = preset.getMechanical(bp.mechanicalProfileRef);
                        mechVoices[voiceIdx].renderBlock(mcp, bs.motor, blowerOn && hop == 0, voiceScratch, frames, sampleRate, 1.0f);
                        accumulateWithPeak(voiceScratch, targetTraction, frames, mcGain * rad, busPeaks, SourceBus.MOTOR_MECHANICAL.ordinal());
                    }
                    voiceIdx++;
                }
            }
        }

        // Wheel-rail rolling + curve flange squeal for current carriage
        if (wrGain > 0.0f && selfWrProfile != null) {
            wheelRailSelf.renderBlock(selfWrProfile, snap.trainSpeedMps, snap.events.curveFlangeIntensity,
                    wheelBuf, frames, sampleRate);
            scaleAndPeak(wheelBuf, frames, wrGain * rollingTransfer(snap.trainSpeedMps), busPeaks, SourceBus.WHEEL_RAIL.ordinal());
        }

        // Parametric aerodynamic noise (carbody + bogie cavity + optional roof pantograph)
        if (aeGain > 0.0f) {
            float relVx = lisCar.vx - snap.listener.ambientWindX;
            float relVy = lisCar.vy - snap.listener.ambientWindY;
            float relVz = lisCar.vz - snap.listener.ambientWindZ;
            float vRel = (float) Math.sqrt(relVx * relVx + relVy * relVy + relVz * relVz);
            float tunnelMul = 1 + tunnelAmount * (preset.ambient.tunnelAeroBoost - 1);

            AerodynamicAcousticProfile bodyAeroProf = preset.getAero(carProfile.carbodyAeroProfileRef);
            if (bodyAeroProf != null) {
                carbodyAero.renderBlock(bodyAeroProf, vRel, aeroBuf, frames, sampleRate, false);
                for (int i = 0; i < frames; i++) aeroBuf[i] *= bodyAeroProf.interiorTransmission * tunnelMul;
            }
            if (selfBogieAeroProfile != null) {
                bogieAero.renderBlock(selfBogieAeroProfile, vRel, voiceScratch, frames, sampleRate, false);
                for (int i = 0; i < frames; i++) aeroBuf[i] += voiceScratch[i] * selfBogieAeroProfile.interiorTransmission * tunnelMul;
            }
            if (lisCar.roofEquipmentActive && carProfile.roofEquipmentAeroProfileRef != null) {
                AerodynamicAcousticProfile roofProf = preset.getAero(carProfile.roofEquipmentAeroProfileRef);
                if (roofProf != null) {
                    roofAero.renderBlock(roofProf, vRel, voiceScratch, frames, sampleRate, false);
                    for (int i = 0; i < frames; i++) aeroBuf[i] += voiceScratch[i] * roofProf.interiorTransmission * tunnelMul;
                }
            }
            scaleAndPeak(aeroBuf, frames, aeGain, busPeaks, SourceBus.AERODYNAMIC.ordinal());
        }

        // Interior direct auxiliary HVAC
        if (axGain > 0.0f) {
            auxiliarySource.renderBlock(carProfile.interiorAuxiliaryGain * axGain,
                    carProfile.interiorHvacCenterHz, auxBuf, frames, sampleRate);
            // The grille transmits more airflow than the low fan fundamental.
            grille.configure(BiquadFilter.FilterType.LOWSHELF, sampleRate,
                    .61f * carProfile.interiorHvacCenterHz, .8f, -6);
            grille.processBlockInPlace(auxBuf, frames);
            updatePeak(auxBuf, frames, busPeaks, SourceBus.AUXILIARY.ordinal());
        }

        // Configure continuous 3-path cabin transfer + inter-car transfer filters
        localBay.process(selfTractionBuf, frames, sampleRate, carProfile);
        adjacentBay.process(adjTractionBuf, frames, sampleRate, carProfile);
        structureBorneLp.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, carProfile.structureBorneCutoffHz, 0.72f, 0.0f);
        airborneLp.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, carProfile.airborneCutoffHz, 0.70f, 0.0f);
        bodyExcitationLp.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, carProfile.bodyExcitationCutoffHz, 0.75f, 0.0f);
        interCarLp.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, carProfile.interCarCutoffHz, 0.70f, 0.0f);

        // Low-Q floor and panel responses, driven by the local suspension, rolling and wind signals.
        floorMode.configure(BiquadFilter.FilterType.PEAKING, sampleRate, 92, 1.65f, 3.5f);
        shellMode.configure(BiquadFilter.FilterType.PEAKING, sampleRate, 245, 1.45f, 3.0f);
        glazingLp.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, carProfile.airborneCutoffHz, 0.72f, 0);
        // Estimated floor-panel transmission minimum. Attenuate a broad range
        // of incoming vibration equally for all drives, including coasting.
        isolation.configure(BiquadFilter.FilterType.PEAKING, sampleRate, 390, 1.05f, -7.5f);
        float sbG = carProfile.structureBorneGain;
        float abG = carProfile.airborneGain;
        float beG = carProfile.bodyExcitationGain;
        float icG = carProfile.interCarGain;
        float fade = switchFade;

        for (int i = 0; i < frames; i++) {
            float selfRaw = selfTractionBuf[i] + wheelBuf[i] * 0.75f;
            float structPath = floorMode.processSample(structureBorneLp.processSample(selfRaw)) * sbG;
            float airPath = airborneLp.processSample(selfTractionBuf[i] + wheelBuf[i] * 0.45f) * abG;
            float interCarPath = interCarLp.processSample(adjTractionBuf[i]) * icG;
            float panel = shellMode.processSample(bodyExcitationLp.processSample(aeroBuf[i]));
            float bodyExcPath = panel * beG + glazingLp.processSample(aeroBuf[i]) * abG;

            float mono = (isolation.processSample(structPath + airPath + interCarPath) + bodyExcPath) * fade + auxBuf[i];
            // Subtle natural stereo width between structure-borne & airborne interior reflections
            outL[i] += mono + (airPath - interCarPath) * 0.16f;
            outR[i] += mono - (airPath - interCarPath) * 0.16f;
        }
        isolation.flushState();
        floorMode.flushState();
        shellMode.flushState();
        glazingLp.flushState();
        structureBorneLp.flushState();
        airborneLp.flushState();
        bodyExcitationLp.flushState();
        interCarLp.flushState();
    }

    // Contact motion reaches the floor mechanically even when the radiated
    // rolling pressure is small. Approximate the isolation rolloff with speed
    // (v / wavelength). The input still falls to zero as the train stops.
    static float rollingTransfer(float speedMps) {
        float ratio = speedMps / 15;
        float pole = 1 / (1 + ratio * ratio);
        return 1 + 64 * pole * (float) Math.sqrt(pole);
    }

    private static void accumulateWithPeak(float[] src, float[] dst, int frames, float gain, float[] peaks, int busIdx) {
        float pk = peaks[busIdx];
        for (int i = 0; i < frames; i++) {
            float v = src[i] * gain;
            dst[i] += v;
            float a = Math.abs(v);
            if (a > pk) pk = a;
        }
        peaks[busIdx] = pk;
    }

    private static void scaleAndPeak(float[] buf, int frames, float gain, float[] peaks, int busIdx) {
        float pk = peaks[busIdx];
        for (int i = 0; i < frames; i++) {
            float v = buf[i] * gain;
            buf[i] = v;
            float a = Math.abs(v);
            if (a > pk) pk = a;
        }
        peaks[busIdx] = pk;
    }

    private static void updatePeak(float[] buf, int frames, float[] peaks, int busIdx) {
        float pk = peaks[busIdx];
        for (int i = 0; i < frames; i++) {
            float a = Math.abs(buf[i]);
            if (a > pk) pk = a;
        }
        peaks[busIdx] = pk;
    }
}
