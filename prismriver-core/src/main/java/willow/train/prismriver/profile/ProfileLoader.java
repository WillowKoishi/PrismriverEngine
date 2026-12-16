package willow.train.prismriver.profile;

import willow.train.prismriver.api.DopplerMode;
import willow.train.prismriver.api.ModulationMode;
import willow.train.prismriver.api.OutputMode;
import willow.train.prismriver.api.Provenance;
import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.json.JsonNode;
import willow.train.prismriver.json.JsonParser;
import willow.train.prismriver.json.JsonWriter;

import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;

/**
 * Loads and serializes JSON VehiclePreset files with full provenance preservation.
 */
public final class ProfileLoader {

    private ProfileLoader() {}

    public static VehiclePreset loadBuiltin(String presetName) throws IOException {
        boolean shortSet = "crh380a".equals(presetName);
        String file = shortSet || "crh380al".equals(presetName) ? "crh380al_6041l" : presetName;
        String resourcePath = "/presets/" + file + ".json";
        try (InputStream is = ProfileLoader.class.getResourceAsStream(resourcePath)) {
            if (is == null) {
                throw new IOException("Built-in preset not found: " + resourcePath);
            }
            String json = new String(is.readAllBytes(), StandardCharsets.UTF_8);
            VehiclePreset p = fromJson(json);
            if (shortSet) {
                p.id = p.targetVehicle = "crh380a";
                p.displayName = "CRH380A · 8 辆 (6M2T)";
                p.defaultCars = 8;
                p.defaultPoweredCars = 6;
                p.defaultMotorCount = 24;
                p.pantographCars = new int[]{4, 6};
                p.raisedPantographCars = new int[]{6};
            }
            return p;
        }
    }

    private static int[] carNumbers(JsonNode node) {
        if (node == null || !node.isArray()) return null;
        return node.asArray().stream().mapToInt(n -> n.asInt(-1)).toArray();
    }

    private static void putCarNumbers(JsonNode formation, String key, int[] cars) {
        if (cars == null) return;
        JsonNode list = JsonNode.array();
        for (int car : cars) list.add(car);
        formation.put(key, list);
    }

    public static VehiclePreset loadFromFile(Path path) throws IOException {
        String json = Files.readString(path, StandardCharsets.UTF_8);
        return fromJson(json);
    }

    public static void saveToFile(VehiclePreset preset, Path path) throws IOException {
        Files.writeString(path, toJson(preset), StandardCharsets.UTF_8);
    }

    public static VehiclePreset fromJson(String json) {
        JsonNode root = JsonParser.parse(json);
        VehiclePreset p = new VehiclePreset();
        p.engine = root.getString("engine", "PrismriverEngine");
        p.schemaVersion = root.getString("schemaVersion", "0.2");
        p.id = root.getString("id", "unnamed_preset");
        p.displayName = root.getString("displayName", p.id);
        p.referenceProfileId = root.getString("referenceProfileId", p.id);
        p.targetVehicle = root.getString("targetVehicle", "generic");
        p.transferability = root.getString("transferability", "unverified");
        p.provenance = Provenance.fromString(root.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        p.notes = root.getString("notes", "");

        JsonNode formation = root.get("formation");
        if (formation != null && formation.isObject()) {
            p.defaultCars = formation.getInt("cars", 16);
            p.endCarLengthMeters = formation.getFloat("endCarLengthMeters", 0);
            p.bogieSpacingMeters = formation.getFloat("bogieSpacingMeters", 0);
            p.pantographCars = carNumbers(formation.get("pantographCars"));
            p.raisedPantographCars = carNumbers(formation.get("raisedPantographCars"));
            p.defaultPoweredCars = formation.getInt("poweredCars", 14);
            p.defaultMotorCount = formation.getInt("motorCount", 56);
            p.formationValidationStatus = formation.getString("validationStatus", "verify");
            p.defaultCarbodyProfileRef = formation.getString("defaultCarbodyProfileRef", null);
            p.defaultPoweredBogieProfileRef = formation.getString("defaultPoweredBogieProfileRef", null);
            p.defaultTrailerBogieProfileRef = formation.getString("defaultTrailerBogieProfileRef", null);
        }

        JsonNode motors = root.get("motors");
        if (motors != null && motors.isObject()) {
            for (Map.Entry<String, JsonNode> e : motors.asObject().entrySet()) {
                p.motors.put(e.getKey(), parseMotor(e.getKey(), e.getValue()));
            }
        }
        JsonNode gearboxes = root.get("gearboxes");
        if (gearboxes != null && gearboxes.isObject()) {
            for (Map.Entry<String, JsonNode> e : gearboxes.asObject().entrySet()) {
                p.gearboxes.put(e.getKey(), parseGearbox(e.getKey(), e.getValue()));
            }
        }
        JsonNode mechanicals = root.get("mechanicals");
        if (mechanicals != null && mechanicals.isObject()) {
            for (Map.Entry<String, JsonNode> e : mechanicals.asObject().entrySet()) {
                p.mechanicals.put(e.getKey(), parseMechanical(e.getKey(), e.getValue()));
            }
        }
        JsonNode wheelRails = root.get("wheelRails");
        if (wheelRails != null && wheelRails.isObject()) {
            for (Map.Entry<String, JsonNode> e : wheelRails.asObject().entrySet()) {
                p.wheelRails.put(e.getKey(), parseWheelRail(e.getKey(), e.getValue()));
            }
        }
        JsonNode aeros = root.get("aerodynamics");
        if (aeros != null && aeros.isObject()) {
            for (Map.Entry<String, JsonNode> e : aeros.asObject().entrySet()) {
                p.aerodynamics.put(e.getKey(), parseAero(e.getKey(), e.getValue()));
            }
        }
        JsonNode tracks = root.get("trackAcoustics");
        if (tracks != null && tracks.isObject()) {
            for (Map.Entry<String, JsonNode> e : tracks.asObject().entrySet())
                p.trackAcoustics.put(e.getKey(), parseTrack(e.getKey(), e.getValue()));
        }
        JsonNode brakes = root.get("brakes");
        if (brakes != null && brakes.isObject()) {
            for (Map.Entry<String, JsonNode> e : brakes.asObject().entrySet()) {
                p.brakes.put(e.getKey(), parseBrake(e.getKey(), e.getValue()));
            }
        }
        JsonNode bogies = root.get("bogies");
        if (bogies != null && bogies.isObject()) {
            for (Map.Entry<String, JsonNode> e : bogies.asObject().entrySet()) {
                p.bogies.put(e.getKey(), parseBogie(e.getKey(), e.getValue()));
            }
        }
        JsonNode carbodies = root.get("carbodies");
        if (carbodies != null && carbodies.isObject()) {
            for (Map.Entry<String, JsonNode> e : carbodies.asObject().entrySet()) {
                p.carbodies.put(e.getKey(), parseCarbody(e.getKey(), e.getValue()));
            }
        }
        JsonNode impact = root.get("wheelRailImpact");
        if (impact != null && impact.isObject()) {
            p.wheelRailImpact = new WheelRailImpactProfile();
            p.wheelRailImpact.masterGain = bounded(impact.getFloat("masterGain", 1.35f), 1.35f, 0, 4);
            p.wheelRailImpact.provenance = Provenance.fromString(impact.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
            p.wheelRailImpact.provenanceNote = impact.getString("provenanceNote", p.wheelRailImpact.provenanceNote);
        }
        JsonNode ext = root.get("exterior");
        if (ext != null && ext.isObject()) {
            parseExterior(p.exterior, ext);
        }
        JsonNode amb = root.get("ambient");
        if (amb != null && amb.isObject()) {
            parseAmbient(p.ambient, amb);
        }
        JsonNode tun = root.get("tuning");
        if (tun != null && tun.isObject()) {
            parseTuning(p.tuning, tun);
        }
        p.refreshCaches();
        return p;
    }

    private static MotorAcousticProfile parseMotor(String id, JsonNode n) {
        MotorAcousticProfile m = new MotorAcousticProfile(id);
        m.motorType = n.getString("motorType", m.motorType);
        m.polePairs = n.getInt("polePairs", m.polePairs);
        m.ratedPowerKw = n.getFloat("ratedPowerKw", m.ratedPowerKw);
        m.ratedTorqueNm = n.getFloat("ratedTorqueNm", m.ratedTorqueNm);
        m.nominalSlipHz = n.getFloat("nominalSlipHz", m.nominalSlipHz);
        m.loadAmplitudeMin = n.getFloat("loadAmplitudeMin", m.loadAmplitudeMin);
        m.loadAmplitudeMax = n.getFloat("loadAmplitudeMax", m.loadAmplitudeMax);
        m.loadExponent = n.getFloat("loadExponent", m.loadExponent);
        m.broadbandNoiseGain = n.getFloat("broadbandNoiseGain", m.broadbandNoiseGain);
        m.masterGain = n.getFloat("masterGain", m.masterGain);
        m.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        m.provenanceNote = n.getString("provenanceNote", "");

        JsonNode syn = n.get("synthesis");
        if (syn != null && syn.isObject()) {
            m.fundamentalFromMotorState = syn.getBoolean("fundamentalFromMotorState", true);
            m.harmonicOscillators = syn.getBoolean("harmonicOscillators", true);
            m.resonanceFilters = syn.getBoolean("resonanceFilters", true);
            m.loadDependentAmplitude = syn.getBoolean("loadDependentAmplitude", true);
            m.preserveSpectralSignature = syn.getBoolean("preserveSpectralSignature", true);
        }

        JsonNode harms = n.get("baseHarmonics");
        if (harms != null && harms.isArray()) {
            for (JsonNode h : harms.asArray()) {
                m.baseHarmonics.add(new MotorAcousticProfile.HarmonicEntry(
                        h.getFloat("order", 1.0f),
                        h.getFloat("amplitude", 0.1f)));
            }
        }

        JsonNode stages = n.get("modulationStages");
        if (stages != null && stages.isArray()) {
            for (JsonNode s : stages.asArray()) {
                ModulationStageProfile st = new ModulationStageProfile(
                        s.getString("id", "stage"),
                        ModulationMode.fromString(s.getString("mode", "ASYNCHRONOUS"), ModulationMode.ASYNCHRONOUS),
                        s.getFloat("annotatedCarrierHz", 0.0f),
                        s.getInt("annotatedPulseRatio", 0),
                        s.getFloat("enterFreqHz", 0.0f),
                        s.getFloat("exitFreqHz", 0.0f));
                JsonNode ramp = s.get("carrierRamp");
                if (ramp != null && ramp.isObject()) {
                    st.carrierRamp = new ModulationStageProfile.CarrierRamp(
                            ramp.getFloat("startStatorHz", Float.NaN),
                            ramp.getFloat("endStatorHz", Float.NaN),
                            ramp.getFloat("endCarrierHz", Float.NaN));
                }
                st.transitionMs = s.getFloat("transitionMs", 25.0f);
                st.carrierSpreadHz = s.getFloat("carrierSpreadHz", 0.0f);
                st.stageGain = s.getFloat("stageGain", 1.0f);
                st.provenance = Provenance.fromString(s.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
                st.provenanceNote = s.getString("provenanceNote", "");
                JsonNode sbs = s.get("sidebands");
                if (sbs != null && sbs.isArray()) {
                    for (JsonNode sb : sbs.asArray()) {
                        st.sidebands.add(new ModulationStageProfile.SidebandEntry(
                                sb.getFloat("carrierMult", 0.0f),
                                sb.getFloat("fundMult", 0.0f),
                                sb.getFloat("amplitude", 0.1f)));
                    }
                }
                m.modulationStages.add(st);
            }
        }

        JsonNode res = n.get("resonancePeaks");
        if (res != null && res.isArray()) {
            for (JsonNode r : res.asArray()) {
                m.resonancePeaks.add(new ResonancePeakProfile(
                        r.getFloat("centerFreqHz", 1000.0f),
                        r.getFloat("q", 3.0f),
                        r.getFloat("gainDb", 4.0f),
                        Provenance.fromString(r.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED),
                        r.getString("note", "")));
            }
        }
        return m;
    }

    private static GearboxAcousticProfile parseGearbox(String id, JsonNode n) {
        GearboxAcousticProfile g = new GearboxAcousticProfile(id);
        g.pinionTeeth = n.getInt("pinionTeeth", g.pinionTeeth);
        g.gearTeeth = n.getInt("gearTeeth", g.gearTeeth);
        g.gearRatio = n.getFloat("gearRatio", (float) g.gearTeeth / Math.max(1, g.pinionTeeth));
        g.harmonic1Gain = n.getFloat("harmonic1Gain", g.harmonic1Gain);
        g.harmonic2Gain = n.getFloat("harmonic2Gain", g.harmonic2Gain);
        g.harmonic3Gain = n.getFloat("harmonic3Gain", g.harmonic3Gain);
        g.loadGainMin = n.getFloat("loadGainMin", g.loadGainMin);
        g.loadGainMax = n.getFloat("loadGainMax", g.loadGainMax);
        g.housingResonanceHz = n.getFloat("housingResonanceHz", g.housingResonanceHz);
        g.housingResonanceQ = n.getFloat("housingResonanceQ", g.housingResonanceQ);
        g.housingResonanceDb = n.getFloat("housingResonanceDb", g.housingResonanceDb);
        g.masterGain = n.getFloat("masterGain", g.masterGain);
        g.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        g.provenanceNote = n.getString("provenanceNote", "");
        return g;
    }

    private static MechanicalAcousticProfile parseMechanical(String id, JsonNode n) {
        MechanicalAcousticProfile m = new MechanicalAcousticProfile(id);
        m.rotorUnbalanceGain = n.getFloat("rotorUnbalanceGain", m.rotorUnbalanceGain);
        m.bearingOrder1 = n.getFloat("bearingOrder1", m.bearingOrder1);
        m.bearingOrder2 = n.getFloat("bearingOrder2", m.bearingOrder2);
        m.bearingTonalGain = n.getFloat("bearingTonalGain", m.bearingTonalGain);
        m.mechanicalNoiseGain = n.getFloat("mechanicalNoiseGain", m.mechanicalNoiseGain);
        m.suspensionRumbleGain = n.getFloat("suspensionRumbleGain", m.suspensionRumbleGain);
        m.suspensionCutoffHz = n.getFloat("suspensionCutoffHz", m.suspensionCutoffHz);
        m.coolingBlowerGain = n.getFloat("coolingBlowerGain", m.coolingBlowerGain);
        m.coolingBlowerFreqHz = n.getFloat("coolingBlowerFreqHz", m.coolingBlowerFreqHz);
        m.switchImpactGain = n.getFloat("switchImpactGain", m.switchImpactGain);
        m.airCompressorGain = n.getFloat("airCompressorGain", m.airCompressorGain);
        m.airCompressorPulseHz = n.getFloat("airCompressorPulseHz", m.airCompressorPulseHz);
        m.compressorExhaustGain = n.getFloat("compressorExhaustGain", m.compressorExhaustGain);
        m.masterGain = n.getFloat("masterGain", m.masterGain);
        m.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        m.provenanceNote = n.getString("provenanceNote", "");
        return m;
    }

    private static WheelRailAcousticProfile parseWheelRail(String id, JsonNode n) {
        WheelRailAcousticProfile w = new WheelRailAcousticProfile(id);
        w.wheelDiameterMeters = n.getFloat("wheelDiameterMeters", w.wheelDiameterMeters);
        w.roughnessLevel = n.getFloat("roughnessLevel", w.roughnessLevel);
        w.railDecayDbPerMeter = n.getFloat("railDecayDbPerMeter", w.railDecayDbPerMeter);
        w.supportSpacingMeters = n.getFloat("supportSpacingMeters", w.supportSpacingMeters);
        w.padStiffnessMNPerMeter = n.getFloat("padStiffnessMNPerMeter", w.padStiffnessMNPerMeter);
        w.velocityExponent = n.getFloat("velocityExponent", w.velocityExponent);
        w.referenceVelocityMps = n.getFloat("referenceVelocityMps", w.referenceVelocityMps);
        w.lowBandGain = n.getFloat("lowBandGain", w.lowBandGain);
        w.midBandGain = n.getFloat("midBandGain", w.midBandGain);
        w.highBandGain = n.getFloat("highBandGain", w.highBandGain);
        w.railJointSpacingMeters = n.getFloat("railJointSpacingMeters", w.railJointSpacingMeters);
        w.railJointStrength = n.getFloat("railJointStrength", w.railJointStrength);
        w.flangeSquealGain = n.getFloat("flangeSquealGain", w.flangeSquealGain);
        w.flangeSquealFreq1Hz = n.getFloat("flangeSquealFreq1Hz", w.flangeSquealFreq1Hz);
        w.flangeSquealFreq2Hz = n.getFloat("flangeSquealFreq2Hz", w.flangeSquealFreq2Hz);
        w.flangeSquealFreq3Hz = n.getFloat("flangeSquealFreq3Hz", w.flangeSquealFreq3Hz);
        w.masterGain = n.getFloat("masterGain", w.masterGain);
        w.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        w.provenanceNote = n.getString("provenanceNote", "");
        return w;
    }

    private static AerodynamicAcousticProfile parseAero(String id, JsonNode n) {
        AerodynamicAcousticProfile a = new AerodynamicAcousticProfile(id);
        a.noiseCoefficient = n.getFloat("noiseCoefficient", a.noiseCoefficient);
        a.velocityExponent = n.getFloat("velocityExponent", a.velocityExponent);
        a.referenceVelocityMps = n.getFloat("referenceVelocityMps", a.referenceVelocityMps);
        a.lowBandGain = n.getFloat("lowBandGain", a.lowBandGain);
        a.midBandGain = n.getFloat("midBandGain", a.midBandGain);
        a.highBandGain = n.getFloat("highBandGain", a.highBandGain);
        a.spectralSlope = n.getFloat("spectralSlope", a.spectralSlope);
        a.turbulenceScale = n.getFloat("turbulenceScale", a.turbulenceScale);
        a.vortexStrouhalFactor = n.getFloat("vortexStrouhalFactor", a.vortexStrouhalFactor);
        a.vortexGain = n.getFloat("vortexGain", a.vortexGain);
        a.roofScatterGain = n.getFloat("roofScatterGain", a.roofScatterGain);
        a.bowTailPressureWaveGain = n.getFloat("bowTailPressureWaveGain", a.bowTailPressureWaveGain);
        a.directivity = n.getFloat("directivity", a.directivity);
        a.interiorTransmission = n.getFloat("interiorTransmission", a.interiorTransmission);
        a.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        a.provenanceNote = n.getString("provenanceNote", "");
        return a;
    }

    private static void parseAmbient(AmbientAcousticProfile a, JsonNode n) {
        a.profileId = n.getString("profileId", a.profileId);
        a.openFieldFloorGain = n.getFloat("openFieldFloorGain", a.openFieldFloorGain);
        a.naturalWindGain = n.getFloat("naturalWindGain", a.naturalWindGain);
        a.interiorAmbientTransmission = n.getFloat("interiorAmbientTransmission", a.interiorAmbientTransmission);
        a.viaductResonanceHz = n.getFloat("viaductResonanceHz", a.viaductResonanceHz);
        a.viaductRumbleGain = n.getFloat("viaductRumbleGain", a.viaductRumbleGain);
        a.noiseBarrierReflectionGain = n.getFloat("noiseBarrierReflectionGain", a.noiseBarrierReflectionGain);
        a.noiseBarrierCenterHz = n.getFloat("noiseBarrierCenterHz", a.noiseBarrierCenterHz);
        a.tunnelAeroBoost = n.getFloat("tunnelAeroBoost", a.tunnelAeroBoost);
        a.tunnelEnclosedRoarGain = n.getFloat("tunnelEnclosedRoarGain", a.tunnelEnclosedRoarGain);
        a.tunnelPortalBoomGain = n.getFloat("tunnelPortalBoomGain", a.tunnelPortalBoomGain);
        a.tunnelEarPressureDepth = n.getFloat("tunnelEarPressureDepth", a.tunnelEarPressureDepth);
        a.tunnelEarPressureRecoverySec = n.getFloat("tunnelEarPressureRecoverySec", a.tunnelEarPressureRecoverySec);
        a.pantographArcGain = n.getFloat("pantographArcGain", a.pantographArcGain);
        a.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        a.provenanceNote = n.getString("provenanceNote", a.provenanceNote);
    }

    private static float bounded(float value, float fallback, float min, float max) {
        return Float.isFinite(value) ? Math.max(min, Math.min(max, value)) : fallback;
    }

    private static TrackAcousticProfile parseTrack(String id, JsonNode n) {
        TrackAcousticProfile t = new TrackAcousticProfile(id);
        t.jointGain = bounded(n.getFloat("jointGain", t.jointGain), t.jointGain, 0, 2);
        t.insulatedJointGain = bounded(n.getFloat("insulatedJointGain", t.insulatedJointGain), t.insulatedJointGain, 0, 2);
        t.fixedFrogGain = bounded(n.getFloat("fixedFrogGain", t.fixedFrogGain), t.fixedFrogGain, 0, 2);
        t.movableFrogGain = bounded(n.getFloat("movableFrogGain", t.movableFrogGain), t.movableFrogGain, 0, 2);
        t.weldGain = bounded(n.getFloat("weldGain", t.weldGain), t.weldGain, 0, 2);
        t.wheelFlatGain = bounded(n.getFloat("wheelFlatGain", t.wheelFlatGain), t.wheelFlatGain, 0, 2);
        t.genericGain = bounded(n.getFloat("genericGain", t.genericGain), t.genericGain, 0, 2);
        t.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        t.provenanceNote = n.getString("provenanceNote", t.provenanceNote);
        return t;
    }

    private static BrakeAcousticProfile parseBrake(String id, JsonNode n) {
        BrakeAcousticProfile b = new BrakeAcousticProfile(id);
        try { b.type = BrakeAcousticProfile.Type.valueOf(n.getString("type", "NONE")); }
        catch (IllegalArgumentException ignored) { b.type = BrakeAcousticProfile.Type.NONE; }
        try { b.actuator = BrakeAcousticProfile.Actuator.valueOf(n.getString("actuator", "NONE")); }
        catch (IllegalArgumentException ignored) { b.actuator = BrakeAcousticProfile.Actuator.NONE; }
        b.discRadiusM = bounded(n.getFloat("discRadiusM", b.discRadiusM), b.discRadiusM, 0.03f, 2.0f);
        b.wheelRadiusM = bounded(n.getFloat("wheelRadiusM", b.wheelRadiusM), b.wheelRadiusM, 0.05f, 3.0f);
        b.referencePowerW = bounded(n.getFloat("referencePowerW", b.referencePowerW), b.referencePowerW, 1.0f, 1.0e8f);
        b.frictionGain = bounded(n.getFloat("frictionGain", b.frictionGain), b.frictionGain, 0, 1);
        b.squealGain = bounded(n.getFloat("squealGain", b.squealGain), b.squealGain, 0, 1);
        b.groanGain = bounded(n.getFloat("groanGain", b.groanGain), b.groanGain, 0, 1);
        b.squealRatePerSecond = bounded(n.getFloat("squealRatePerSecond", b.squealRatePerSecond), b.squealRatePerSecond, 0, 10);
        b.actuatorGain = bounded(n.getFloat("actuatorGain", b.actuatorGain), b.actuatorGain, 0, 1);
        b.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        b.provenanceNote = n.getString("provenanceNote", b.provenanceNote);
        return b;
    }

    private static BogieAcousticProfile parseBogie(String id, JsonNode n) {
        BogieAcousticProfile b = new BogieAcousticProfile(id);
        b.motorCount = n.getInt("motorCount", b.motorCount);
        b.motorProfileRef = n.getString("motorProfileRef", null);
        b.gearboxProfileRef = n.getString("gearboxProfileRef", null);
        b.mechanicalProfileRef = n.getString("mechanicalProfileRef", null);
        b.wheelRailProfileRef = n.getString("wheelRailProfileRef", null);
        b.brakeProfileRef = n.getString("brakeProfileRef", null);
        b.aeroProfileRef = n.getString("aeroProfileRef", null);
        b.radiationGain = n.getFloat("radiationGain", b.radiationGain);
        b.directivityForwardBias = n.getFloat("directivityForwardBias", b.directivityForwardBias);
        b.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        b.provenanceNote = n.getString("provenanceNote", "");
        return b;
    }

    private static CarbodyAcousticProfile parseCarbody(String id, JsonNode n) {
        CarbodyAcousticProfile c = new CarbodyAcousticProfile(id);
        c.lengthMeters = n.getFloat("lengthMeters", c.lengthMeters);
        c.exteriorVentilationGain = n.getFloat("exteriorVentilationGain", c.exteriorVentilationGain);
        c.underframeReflection = n.getFloat("underframeReflection", c.underframeReflection);
        c.cabinVvvfGain = n.getFloat("cabinVvvfGain", c.cabinVvvfGain);
        c.structureBorneCutoffHz = n.getFloat("structureBorneCutoffHz", c.structureBorneCutoffHz);
        c.structureBorneGain = n.getFloat("structureBorneGain", c.structureBorneGain);
        c.airborneCutoffHz = n.getFloat("airborneCutoffHz", c.airborneCutoffHz);
        c.airborneGain = n.getFloat("airborneGain", c.airborneGain);
        c.bodyExcitationCutoffHz = n.getFloat("bodyExcitationCutoffHz", c.bodyExcitationCutoffHz);
        c.bodyExcitationGain = n.getFloat("bodyExcitationGain", c.bodyExcitationGain);
        c.interCarCutoffHz = n.getFloat("interCarCutoffHz", c.interCarCutoffHz);
        c.interCarGain = n.getFloat("interCarGain", c.interCarGain);
        c.driverCabLowpassHz = n.getFloat("driverCabLowpassHz", c.driverCabLowpassHz);
        c.driverCabHighpassHz = n.getFloat("driverCabHighpassHz", c.driverCabHighpassHz);
        c.driverCabTractionGain = n.getFloat("driverCabTractionGain", c.driverCabTractionGain);
        c.driverCabAeroGain = n.getFloat("driverCabAeroGain", c.driverCabAeroGain);
        c.driverCabWheelRailGain = n.getFloat("driverCabWheelRailGain", c.driverCabWheelRailGain);
        c.carbodyAeroProfileRef = n.getString("carbodyAeroProfileRef", null);
        c.roofEquipmentAeroProfileRef = n.getString("roofEquipmentAeroProfileRef", null);
        c.interiorAuxiliaryGain = n.getFloat("interiorAuxiliaryGain", c.interiorAuxiliaryGain);
        c.interiorHvacCenterHz = n.getFloat("interiorHvacCenterHz", c.interiorHvacCenterHz);
        c.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
        c.provenanceNote = n.getString("provenanceNote", "");
        return c;
    }

    private static void parseExterior(ExteriorLineSourceConfig e, JsonNode n) {
        e.vvvfAggregationEnabled = n.getBoolean("vvvfAggregationEnabled", e.vvvfAggregationEnabled);
        e.dominantThreshold = n.getFloat("dominantThreshold", e.dominantThreshold);
        e.secondaryThreshold = n.getFloat("secondaryThreshold", e.secondaryThreshold);
        e.frequencyClusterTolerance = n.getFloat("frequencyClusterTolerance", e.frequencyClusterTolerance);
        e.maxTractionClusters = n.getInt("maxTractionClusters", e.maxTractionClusters);
        e.lineSourceEnabled = n.getBoolean("lineSourceEnabled", e.lineSourceEnabled);
        String dm = n.getString("defaultDopplerMode", e.defaultDopplerMode.name());
        try { e.defaultDopplerMode = DopplerMode.valueOf(dm.toUpperCase()); } catch (IllegalArgumentException ignored) {}
        e.groundReflectionGain = n.getFloat("groundReflectionGain", e.groundReflectionGain);
        e.lodNearSegments = n.getInt("lodNearSegments", e.lodNearSegments);
        e.lodMediumSegments = n.getInt("lodMediumSegments", e.lodMediumSegments);
        e.lodFarSegments = n.getInt("lodFarSegments", e.lodFarSegments);
        e.nearToMediumDistMeters = n.getFloat("nearToMediumDistMeters", e.nearToMediumDistMeters);
        e.mediumToFarDistMeters = n.getFloat("mediumToFarDistMeters", e.mediumToFarDistMeters);
        e.cullDistMeters = n.getFloat("cullDistMeters", e.cullDistMeters);
        e.lodHysteresisMeters = n.getFloat("lodHysteresisMeters", e.lodHysteresisMeters);
        e.minEffectiveRadiusMeters = n.getFloat("minEffectiveRadiusMeters", e.minEffectiveRadiusMeters);
        e.referenceDistanceMeters = n.getFloat("referenceDistanceMeters", e.referenceDistanceMeters);
        e.airAbsorptionCutoffNearHz = n.getFloat("airAbsorptionCutoffNearHz", e.airAbsorptionCutoffNearHz);
        e.airAbsorptionCutoffFarHz = n.getFloat("airAbsorptionCutoffFarHz", e.airAbsorptionCutoffFarHz);
        e.occlusionAttenuation = n.getFloat("occlusionAttenuation", e.occlusionAttenuation);
        e.exteriorEmLowSpeedGain = n.getFloat("exteriorEmLowSpeedGain", e.exteriorEmLowSpeedGain);
        e.exteriorEmRolloffStartKmh = n.getFloat("exteriorEmRolloffStartKmh", e.exteriorEmRolloffStartKmh);
        e.exteriorEmRolloffEndKmh = n.getFloat("exteriorEmRolloffEndKmh", e.exteriorEmRolloffEndKmh);
        e.exteriorEmHighSpeedFloor = n.getFloat("exteriorEmHighSpeedFloor", e.exteriorEmHighSpeedFloor);
        e.exteriorMechGain = n.getFloat("exteriorMechGain", e.exteriorMechGain);
        e.exteriorGearboxGain = n.getFloat("exteriorGearboxGain", e.exteriorGearboxGain);
        e.exteriorWheelRailGain = n.getFloat("exteriorWheelRailGain", e.exteriorWheelRailGain);
        e.exteriorAeroGain = n.getFloat("exteriorAeroGain", e.exteriorAeroGain);
        e.exteriorGapGain = n.getFloat("exteriorGapGain", e.exteriorGapGain);
        e.exteriorPantographGain = n.getFloat("exteriorPantographGain", e.exteriorPantographGain);
        e.exteriorEndPassModulationDepth = n.getFloat("exteriorEndPassModulationDepth", e.exteriorEndPassModulationDepth);
        e.exteriorCarPassModulationDepth = n.getFloat("exteriorCarPassModulationDepth", e.exteriorCarPassModulationDepth);
        e.exteriorDopplerStrength = n.getFloat("exteriorDopplerStrength", e.exteriorDopplerStrength);
        e.provenance = Provenance.fromString(n.getString("provenance", "ESTIMATED"), Provenance.ESTIMATED);
    }

    private static void parseTuning(TuningProfile t, JsonNode n) {
        String mode = n.getString("defaultMode", "TUNED");
        try { t.defaultMode = OutputMode.valueOf(mode.toUpperCase()); } catch (IllegalArgumentException ignored) {}
        t.preserveFundamental = n.getBoolean("preserveFundamental", t.preserveFundamental);
        t.preservePwmSignature = n.getBoolean("preservePwmSignature", t.preservePwmSignature);
        t.preserveHarmonicStructure = n.getBoolean("preserveHarmonicStructure", t.preserveHarmonicStructure);
        t.limiterThreshold = n.getFloat("limiterThreshold", t.limiterThreshold);
        t.provenance = Provenance.fromString(n.getString("provenance", "TUNED"), Provenance.TUNED);

        JsonNode bg = n.get("busGains");
        if (bg != null && bg.isObject()) {
            for (SourceBus bus : SourceBus.values()) {
                t.busGains[bus.ordinal()] = bg.getFloat(bus.name(), 1.0f);
            }
        }
        JsonNode eq = n.get("tunedEqBands");
        if (eq != null && eq.isArray()) {
            for (JsonNode b : eq.asArray()) {
                t.tunedEqBands.add(new TuningProfile.EqBand(
                        b.getString("type", "PEAKING"),
                        b.getFloat("freqHz", 1000.0f),
                        b.getFloat("q", 1.0f),
                        b.getFloat("gainDb", 0.0f),
                        Provenance.fromString(b.getString("provenance", "TUNED"), Provenance.TUNED)));
            }
        }
        JsonNode ueq = n.get("userEq");
        if (ueq != null && ueq.isObject()) {
            t.userEqEnabled = ueq.getBoolean("enabled", t.userEqEnabled);
            t.lowEqFreqHz = ueq.getFloat("lowFreqHz", t.lowEqFreqHz);
            t.lowEqGainDb = ueq.getFloat("lowGainDb", t.lowEqGainDb);
            t.midEqFreqHz = ueq.getFloat("midFreqHz", t.midEqFreqHz);
            t.midEqQ = ueq.getFloat("midQ", t.midEqQ);
            t.midEqGainDb = ueq.getFloat("midGainDb", t.midEqGainDb);
            t.highEqFreqHz = ueq.getFloat("highFreqHz", t.highEqFreqHz);
            t.highEqGainDb = ueq.getFloat("highGainDb", t.highEqGainDb);
        }
        JsonNode rev = n.get("reverb");
        if (rev != null && rev.isObject()) {
            t.reverbEnabled = rev.getBoolean("enabled", t.reverbEnabled);
            t.reverbWet = rev.getFloat("wet", t.reverbWet);
            t.reverbRoomSize = rev.getFloat("roomSize", t.reverbRoomSize);
            t.reverbDamping = rev.getFloat("damping", t.reverbDamping);
            t.reverbWidth = rev.getFloat("width", t.reverbWidth);
        }
    }

    public static String toJson(VehiclePreset p) {
        JsonNode root = JsonNode.object()
                .put("engine", p.engine)
                .put("schemaVersion", p.schemaVersion)
                .put("id", p.id)
                .put("displayName", p.displayName)
                .put("referenceProfileId", p.referenceProfileId)
                .put("targetVehicle", p.targetVehicle)
                .put("transferability", p.transferability)
                .put("provenance", p.provenance.name())
                .put("notes", p.notes);

        JsonNode formation = JsonNode.object()
                .put("cars", p.defaultCars)
                .put("endCarLengthMeters", p.endCarLengthMeters)
                .put("bogieSpacingMeters", p.bogieSpacingMeters)
                .put("poweredCars", p.defaultPoweredCars)
                .put("motorCount", p.defaultMotorCount)
                .put("validationStatus", p.formationValidationStatus)
                .put("defaultCarbodyProfileRef", p.defaultCarbodyProfileRef)
                .put("defaultPoweredBogieProfileRef", p.defaultPoweredBogieProfileRef)
                .put("defaultTrailerBogieProfileRef", p.defaultTrailerBogieProfileRef);
        putCarNumbers(formation, "pantographCars", p.pantographCars);
        putCarNumbers(formation, "raisedPantographCars", p.raisedPantographCars);
        root.put("formation", formation);

        JsonNode motors = JsonNode.object();
        for (MotorAcousticProfile m : p.motors.values()) {
            JsonNode mn = JsonNode.object()
                    .put("motorType", m.motorType)
                    .put("polePairs", m.polePairs)
                    .put("ratedPowerKw", m.ratedPowerKw)
                    .put("ratedTorqueNm", m.ratedTorqueNm)
                    .put("nominalSlipHz", m.nominalSlipHz)
                    .put("loadAmplitudeMin", m.loadAmplitudeMin)
                    .put("loadAmplitudeMax", m.loadAmplitudeMax)
                    .put("loadExponent", m.loadExponent)
                    .put("broadbandNoiseGain", m.broadbandNoiseGain)
                    .put("masterGain", m.masterGain)
                    .put("provenance", m.provenance.name())
                    .put("provenanceNote", m.provenanceNote);
            mn.put("synthesis", JsonNode.object()
                    .put("fundamentalFromMotorState", m.fundamentalFromMotorState)
                    .put("harmonicOscillators", m.harmonicOscillators)
                    .put("resonanceFilters", m.resonanceFilters)
                    .put("loadDependentAmplitude", m.loadDependentAmplitude)
                    .put("preserveSpectralSignature", m.preserveSpectralSignature));
            JsonNode bh = JsonNode.array();
            for (MotorAcousticProfile.HarmonicEntry h : m.baseHarmonics) {
                bh.add(JsonNode.object().put("order", h.order).put("amplitude", h.amplitude));
            }
            mn.put("baseHarmonics", bh);
            JsonNode stArr = JsonNode.array();
            for (ModulationStageProfile st : m.modulationStages) {
                JsonNode sn = JsonNode.object()
                        .put("id", st.id)
                        .put("mode", st.mode.name().toLowerCase())
                        .put("annotatedCarrierHz", st.annotatedCarrierHz)
                        .put("annotatedPulseRatio", st.annotatedPulseRatio)
                        .put("enterFreqHz", st.enterFreqHz)
                        .put("exitFreqHz", st.exitFreqHz)
                        .put("transitionMs", st.transitionMs)
                        .put("carrierSpreadHz", st.carrierSpreadHz)
                        .put("stageGain", st.stageGain)
                        .put("provenance", st.provenance.name())
                        .put("provenanceNote", st.provenanceNote);
                if (st.carrierRamp != null) {
                    sn.put("carrierRamp", JsonNode.object()
                            .put("startStatorHz", st.carrierRamp.startStatorHz())
                            .put("endStatorHz", st.carrierRamp.endStatorHz())
                            .put("endCarrierHz", st.carrierRamp.endCarrierHz()));
                }
                JsonNode sbArr = JsonNode.array();
                for (ModulationStageProfile.SidebandEntry sb : st.sidebands) {
                    sbArr.add(JsonNode.object()
                            .put("carrierMult", sb.carrierMultiplier)
                            .put("fundMult", sb.fundamentalMultiplier)
                            .put("amplitude", sb.amplitude));
                }
                sn.put("sidebands", sbArr);
                stArr.add(sn);
            }
            mn.put("modulationStages", stArr);
            JsonNode rArr = JsonNode.array();
            for (ResonancePeakProfile r : m.resonancePeaks) {
                rArr.add(JsonNode.object()
                        .put("centerFreqHz", r.centerFreqHz)
                        .put("q", r.q)
                        .put("gainDb", r.gainDb)
                        .put("provenance", r.provenance.name())
                        .put("note", r.note));
            }
            mn.put("resonancePeaks", rArr);
            motors.put(m.profileId, mn);
        }
        root.put("motors", motors);

        JsonNode gearboxes = JsonNode.object();
        for (GearboxAcousticProfile g : p.gearboxes.values()) {
            gearboxes.put(g.profileId, JsonNode.object()
                    .put("pinionTeeth", g.pinionTeeth)
                    .put("gearTeeth", g.gearTeeth)
                    .put("gearRatio", g.gearRatio)
                    .put("harmonic1Gain", g.harmonic1Gain)
                    .put("harmonic2Gain", g.harmonic2Gain)
                    .put("harmonic3Gain", g.harmonic3Gain)
                    .put("loadGainMin", g.loadGainMin)
                    .put("loadGainMax", g.loadGainMax)
                    .put("housingResonanceHz", g.housingResonanceHz)
                    .put("housingResonanceQ", g.housingResonanceQ)
                    .put("housingResonanceDb", g.housingResonanceDb)
                    .put("masterGain", g.masterGain)
                    .put("provenance", g.provenance.name())
                    .put("provenanceNote", g.provenanceNote));
        }
        root.put("gearboxes", gearboxes);

        JsonNode mechs = JsonNode.object();
        for (MechanicalAcousticProfile m : p.mechanicals.values()) {
            mechs.put(m.profileId, JsonNode.object()
                    .put("rotorUnbalanceGain", m.rotorUnbalanceGain)
                    .put("bearingOrder1", m.bearingOrder1)
                    .put("bearingOrder2", m.bearingOrder2)
                    .put("bearingTonalGain", m.bearingTonalGain)
                    .put("mechanicalNoiseGain", m.mechanicalNoiseGain)
                    .put("suspensionRumbleGain", m.suspensionRumbleGain)
                    .put("suspensionCutoffHz", m.suspensionCutoffHz)
                    .put("coolingBlowerGain", m.coolingBlowerGain)
                    .put("coolingBlowerFreqHz", m.coolingBlowerFreqHz)
                    .put("switchImpactGain", m.switchImpactGain)
                    .put("airCompressorGain", m.airCompressorGain)
                    .put("airCompressorPulseHz", m.airCompressorPulseHz)
                    .put("compressorExhaustGain", m.compressorExhaustGain)
                    .put("masterGain", m.masterGain)
                    .put("provenance", m.provenance.name())
                    .put("provenanceNote", m.provenanceNote));
        }
        root.put("mechanicals", mechs);

        JsonNode wrs = JsonNode.object();
        for (WheelRailAcousticProfile w : p.wheelRails.values()) {
            wrs.put(w.profileId, JsonNode.object()
                    .put("wheelDiameterMeters", w.wheelDiameterMeters)
                    .put("roughnessLevel", w.roughnessLevel)
                    .put("railDecayDbPerMeter", w.railDecayDbPerMeter)
                    .put("supportSpacingMeters", w.supportSpacingMeters)
                    .put("padStiffnessMNPerMeter", w.padStiffnessMNPerMeter)
                    .put("velocityExponent", w.velocityExponent)
                    .put("referenceVelocityMps", w.referenceVelocityMps)
                    .put("lowBandGain", w.lowBandGain)
                    .put("midBandGain", w.midBandGain)
                    .put("highBandGain", w.highBandGain)
                    .put("railJointSpacingMeters", w.railJointSpacingMeters)
                    .put("railJointStrength", w.railJointStrength)
                    .put("flangeSquealGain", w.flangeSquealGain)
                    .put("flangeSquealFreq1Hz", w.flangeSquealFreq1Hz)
                    .put("flangeSquealFreq2Hz", w.flangeSquealFreq2Hz)
                    .put("flangeSquealFreq3Hz", w.flangeSquealFreq3Hz)
                    .put("masterGain", w.masterGain)
                    .put("provenance", w.provenance.name())
                    .put("provenanceNote", w.provenanceNote));
        }
        root.put("wheelRails", wrs);

        JsonNode aeros = JsonNode.object();
        for (AerodynamicAcousticProfile a : p.aerodynamics.values()) {
            aeros.put(a.profileId, JsonNode.object()
                    .put("noiseCoefficient", a.noiseCoefficient)
                    .put("velocityExponent", a.velocityExponent)
                    .put("referenceVelocityMps", a.referenceVelocityMps)
                    .put("lowBandGain", a.lowBandGain)
                    .put("midBandGain", a.midBandGain)
                    .put("highBandGain", a.highBandGain)
                    .put("spectralSlope", a.spectralSlope)
                    .put("turbulenceScale", a.turbulenceScale)
                    .put("vortexStrouhalFactor", a.vortexStrouhalFactor)
                    .put("vortexGain", a.vortexGain)
                    .put("roofScatterGain", a.roofScatterGain)
                    .put("bowTailPressureWaveGain", a.bowTailPressureWaveGain)
                    .put("directivity", a.directivity)
                    .put("interiorTransmission", a.interiorTransmission)
                    .put("provenance", a.provenance.name())
                    .put("provenanceNote", a.provenanceNote));
        }
        root.put("aerodynamics", aeros);

        JsonNode tracks = JsonNode.object();
        for (TrackAcousticProfile t : p.trackAcoustics.values()) {
            tracks.put(t.profileId, JsonNode.object().put("jointGain", t.jointGain)
                    .put("insulatedJointGain", t.insulatedJointGain).put("fixedFrogGain", t.fixedFrogGain)
                    .put("movableFrogGain", t.movableFrogGain).put("weldGain", t.weldGain)
                    .put("wheelFlatGain", t.wheelFlatGain).put("genericGain", t.genericGain)
                    .put("provenance", t.provenance.name()).put("provenanceNote", t.provenanceNote));
        }
        root.put("trackAcoustics", tracks);
        JsonNode brakes = JsonNode.object();
        for (BrakeAcousticProfile b : p.brakes.values()) {
            brakes.put(b.profileId, JsonNode.object()
                    .put("type", b.type.name()).put("actuator", b.actuator.name())
                    .put("discRadiusM", b.discRadiusM).put("wheelRadiusM", b.wheelRadiusM)
                    .put("referencePowerW", b.referencePowerW).put("frictionGain", b.frictionGain)
                    .put("squealGain", b.squealGain).put("groanGain", b.groanGain)
                    .put("squealRatePerSecond", b.squealRatePerSecond).put("actuatorGain", b.actuatorGain)
                    .put("provenance", b.provenance.name()).put("provenanceNote", b.provenanceNote));
        }
        root.put("brakes", brakes);

        JsonNode bogies = JsonNode.object();
        for (BogieAcousticProfile b : p.bogies.values()) {
            bogies.put(b.profileId, JsonNode.object()
                    .put("motorCount", b.motorCount)
                    .put("motorProfileRef", b.motorProfileRef)
                    .put("gearboxProfileRef", b.gearboxProfileRef)
                    .put("mechanicalProfileRef", b.mechanicalProfileRef)
                    .put("wheelRailProfileRef", b.wheelRailProfileRef)
                    .put("brakeProfileRef", b.brakeProfileRef)
                    .put("aeroProfileRef", b.aeroProfileRef)
                    .put("radiationGain", b.radiationGain)
                    .put("directivityForwardBias", b.directivityForwardBias)
                    .put("provenance", b.provenance.name())
                    .put("provenanceNote", b.provenanceNote));
        }
        root.put("bogies", bogies);

        JsonNode cars = JsonNode.object();
        for (CarbodyAcousticProfile c : p.carbodies.values()) {
            cars.put(c.profileId, JsonNode.object()
                    .put("lengthMeters", c.lengthMeters)
                    .put("exteriorVentilationGain", c.exteriorVentilationGain)
                    .put("underframeReflection", c.underframeReflection)
                    .put("cabinVvvfGain", c.cabinVvvfGain)
                    .put("structureBorneCutoffHz", c.structureBorneCutoffHz)
                    .put("structureBorneGain", c.structureBorneGain)
                    .put("airborneCutoffHz", c.airborneCutoffHz)
                    .put("airborneGain", c.airborneGain)
                    .put("bodyExcitationCutoffHz", c.bodyExcitationCutoffHz)
                    .put("bodyExcitationGain", c.bodyExcitationGain)
                    .put("interCarCutoffHz", c.interCarCutoffHz)
                    .put("interCarGain", c.interCarGain)
                    .put("driverCabLowpassHz", c.driverCabLowpassHz)
                    .put("driverCabHighpassHz", c.driverCabHighpassHz)
                    .put("driverCabTractionGain", c.driverCabTractionGain)
                    .put("driverCabAeroGain", c.driverCabAeroGain)
                    .put("driverCabWheelRailGain", c.driverCabWheelRailGain)
                    .put("carbodyAeroProfileRef", c.carbodyAeroProfileRef)
                    .put("roofEquipmentAeroProfileRef", c.roofEquipmentAeroProfileRef)
                    .put("interiorAuxiliaryGain", c.interiorAuxiliaryGain)
                    .put("interiorHvacCenterHz", c.interiorHvacCenterHz)
                    .put("provenance", c.provenance.name())
                    .put("provenanceNote", c.provenanceNote));
        }
        root.put("carbodies", cars);

        if (p.wheelRailImpact != null) {
            root.put("wheelRailImpact", JsonNode.object().put("masterGain", p.wheelRailImpact.masterGain)
                    .put("provenance", p.wheelRailImpact.provenance.name())
                    .put("provenanceNote", p.wheelRailImpact.provenanceNote));
        }
        ExteriorLineSourceConfig e = p.exterior;
        root.put("exterior", JsonNode.object()
                .put("vvvfAggregationEnabled", e.vvvfAggregationEnabled)
                .put("dominantThreshold", e.dominantThreshold)
                .put("secondaryThreshold", e.secondaryThreshold)
                .put("frequencyClusterTolerance", e.frequencyClusterTolerance)
                .put("maxTractionClusters", e.maxTractionClusters)
                .put("lineSourceEnabled", e.lineSourceEnabled)
                .put("defaultDopplerMode", e.defaultDopplerMode.name())
                .put("groundReflectionGain", e.groundReflectionGain)
                .put("lodNearSegments", e.lodNearSegments)
                .put("lodMediumSegments", e.lodMediumSegments)
                .put("lodFarSegments", e.lodFarSegments)
                .put("nearToMediumDistMeters", e.nearToMediumDistMeters)
                .put("mediumToFarDistMeters", e.mediumToFarDistMeters)
                .put("cullDistMeters", e.cullDistMeters)
                .put("lodHysteresisMeters", e.lodHysteresisMeters)
                .put("minEffectiveRadiusMeters", e.minEffectiveRadiusMeters)
                .put("referenceDistanceMeters", e.referenceDistanceMeters)
                .put("airAbsorptionCutoffNearHz", e.airAbsorptionCutoffNearHz)
                .put("airAbsorptionCutoffFarHz", e.airAbsorptionCutoffFarHz)
                .put("occlusionAttenuation", e.occlusionAttenuation)
                .put("exteriorEmLowSpeedGain", e.exteriorEmLowSpeedGain)
                .put("exteriorEmRolloffStartKmh", e.exteriorEmRolloffStartKmh)
                .put("exteriorEmRolloffEndKmh", e.exteriorEmRolloffEndKmh)
                .put("exteriorEmHighSpeedFloor", e.exteriorEmHighSpeedFloor)
                .put("exteriorMechGain", e.exteriorMechGain)
                .put("exteriorGearboxGain", e.exteriorGearboxGain)
                .put("exteriorWheelRailGain", e.exteriorWheelRailGain)
                .put("exteriorAeroGain", e.exteriorAeroGain)
                .put("exteriorGapGain", e.exteriorGapGain)
                .put("exteriorPantographGain", e.exteriorPantographGain)
                .put("exteriorEndPassModulationDepth", e.exteriorEndPassModulationDepth)
                .put("exteriorCarPassModulationDepth", e.exteriorCarPassModulationDepth)
                .put("exteriorDopplerStrength", e.exteriorDopplerStrength)
                .put("provenance", e.provenance.name()));

        AmbientAcousticProfile amb = p.ambient;
        root.put("ambient", JsonNode.object()
                .put("profileId", amb.profileId)
                .put("openFieldFloorGain", amb.openFieldFloorGain)
                .put("naturalWindGain", amb.naturalWindGain)
                .put("interiorAmbientTransmission", amb.interiorAmbientTransmission)
                .put("viaductResonanceHz", amb.viaductResonanceHz)
                .put("viaductRumbleGain", amb.viaductRumbleGain)
                .put("noiseBarrierReflectionGain", amb.noiseBarrierReflectionGain)
                .put("noiseBarrierCenterHz", amb.noiseBarrierCenterHz)
                .put("tunnelAeroBoost", amb.tunnelAeroBoost)
                .put("tunnelEnclosedRoarGain", amb.tunnelEnclosedRoarGain)
                .put("tunnelPortalBoomGain", amb.tunnelPortalBoomGain)
                .put("tunnelEarPressureDepth", amb.tunnelEarPressureDepth)
                .put("tunnelEarPressureRecoverySec", amb.tunnelEarPressureRecoverySec)
                .put("pantographArcGain", amb.pantographArcGain)
                .put("provenance", amb.provenance.name())
                .put("provenanceNote", amb.provenanceNote));

        TuningProfile t = p.tuning;
        JsonNode bg = JsonNode.object();
        for (SourceBus bus : SourceBus.values()) {
            bg.put(bus.name(), t.busGains[bus.ordinal()]);
        }
        JsonNode eq = JsonNode.array();
        for (TuningProfile.EqBand b : t.tunedEqBands) {
            eq.add(JsonNode.object()
                    .put("type", b.type)
                    .put("freqHz", b.freqHz)
                    .put("q", b.q)
                    .put("gainDb", b.gainDb)
                    .put("provenance", b.provenance.name()));
        }
        root.put("tuning", JsonNode.object()
                .put("defaultMode", t.defaultMode.name())
                .put("preserveFundamental", t.preserveFundamental)
                .put("preservePwmSignature", t.preservePwmSignature)
                .put("preserveHarmonicStructure", t.preserveHarmonicStructure)
                .put("limiterThreshold", t.limiterThreshold)
                .put("provenance", t.provenance.name())
                .put("busGains", bg)
                .put("tunedEqBands", eq)
                .put("userEq", JsonNode.object()
                        .put("enabled", t.userEqEnabled)
                        .put("lowFreqHz", t.lowEqFreqHz)
                        .put("lowGainDb", t.lowEqGainDb)
                        .put("midFreqHz", t.midEqFreqHz)
                        .put("midQ", t.midEqQ)
                        .put("midGainDb", t.midEqGainDb)
                        .put("highFreqHz", t.highEqFreqHz)
                        .put("highGainDb", t.highEqGainDb))
                .put("reverb", JsonNode.object()
                        .put("enabled", t.reverbEnabled)
                        .put("wet", t.reverbWet)
                        .put("roomSize", t.reverbRoomSize)
                        .put("damping", t.reverbDamping)
                        .put("width", t.reverbWidth)));

        return JsonWriter.toPrettyJson(root);
    }
}
