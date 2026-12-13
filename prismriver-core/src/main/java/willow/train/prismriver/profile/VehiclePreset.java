package willow.train.prismriver.profile;

import willow.train.prismriver.api.Provenance;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Complete parametric vehicle preset containing reusable sub-profiles and formation baseline metadata.
 * No vehicle-specific engine code branches exist; everything is driven by this preset data.
 */
public final class VehiclePreset {
    public String engine = "PrismriverEngine";
    public String schemaVersion = "0.2";
    public String id;
    public String displayName;
    public String referenceProfileId;
    public String targetVehicle;
    public String transferability = "unverified";
    public Provenance provenance = Provenance.ESTIMATED;
    public String notes = "";

    // Formation reference defaults (for studio demo & verification, never hardcoded into engine)
    public int defaultCars = 16;
    public float endCarLengthMeters;
    public float bogieSpacingMeters;
    // One-based car numbers. Null keeps the legacy layout for older profiles.
    public int[] pantographCars;
    public int[] raisedPantographCars;
    public int defaultPoweredCars = 14;
    public int defaultMotorCount = 56;
    public String formationValidationStatus = "verify";

    public String defaultCarbodyProfileRef;
    public String defaultPoweredBogieProfileRef;
    public String defaultTrailerBogieProfileRef;

    public final Map<String, MotorAcousticProfile> motors = new LinkedHashMap<>();
    public final Map<String, GearboxAcousticProfile> gearboxes = new LinkedHashMap<>();
    public final Map<String, MechanicalAcousticProfile> mechanicals = new LinkedHashMap<>();
    public final Map<String, WheelRailAcousticProfile> wheelRails = new LinkedHashMap<>();
    public final Map<String, AerodynamicAcousticProfile> aerodynamics = new LinkedHashMap<>();
    public final Map<String, TrackAcousticProfile> trackAcoustics = new LinkedHashMap<>();
    public final Map<String, BrakeAcousticProfile> brakes = new LinkedHashMap<>();
    public final Map<String, BogieAcousticProfile> bogies = new LinkedHashMap<>();
    public final Map<String, CarbodyAcousticProfile> carbodies = new LinkedHashMap<>();

    public WheelRailImpactProfile wheelRailImpact; // null migrates the legacy switchImpactGain
    public ExteriorLineSourceConfig exterior = new ExteriorLineSourceConfig();
    public AmbientAcousticProfile ambient = new AmbientAcousticProfile("default_ambient");
    public TuningProfile tuning = new TuningProfile();

    // Cached zero-allocation fallback references (populated lazily or via refreshCaches)
    private volatile MechanicalAcousticProfile cachedFirstMechanical;
    private volatile WheelRailAcousticProfile cachedFirstWheelRail;
    private volatile CarbodyAcousticProfile cachedFirstCarbody;

    public void refreshCaches() {
        cachedFirstMechanical = mechanicals.isEmpty() ? null : mechanicals.values().iterator().next();
        cachedFirstWheelRail = wheelRails.isEmpty() ? null : wheelRails.values().iterator().next();
        cachedFirstCarbody = carbodies.isEmpty() ? null : carbodies.values().iterator().next();
    }

    public MechanicalAcousticProfile getFallbackMechanical() {
        MechanicalAcousticProfile m = cachedFirstMechanical;
        if (m == null && !mechanicals.isEmpty()) {
            m = mechanicals.values().iterator().next();
            cachedFirstMechanical = m;
        }
        return m;
    }

    public WheelRailAcousticProfile getFallbackWheelRail() {
        WheelRailAcousticProfile w = cachedFirstWheelRail;
        if (w == null && !wheelRails.isEmpty()) {
            w = wheelRails.values().iterator().next();
            cachedFirstWheelRail = w;
        }
        return w;
    }

    public CarbodyAcousticProfile getFallbackCarbody() {
        CarbodyAcousticProfile c = cachedFirstCarbody;
        if (c == null && !carbodies.isEmpty()) {
            c = carbodies.values().iterator().next();
            cachedFirstCarbody = c;
        }
        return c;
    }

    public MotorAcousticProfile getMotor(String id) { return id == null ? null : motors.get(id); }
    public GearboxAcousticProfile getGearbox(String id) { return id == null ? null : gearboxes.get(id); }
    public MechanicalAcousticProfile getMechanical(String id) { return id == null ? null : mechanicals.get(id); }
    public WheelRailAcousticProfile getWheelRail(String id) { return id == null ? null : wheelRails.get(id); }
    public AerodynamicAcousticProfile getAero(String id) { return id == null ? null : aerodynamics.get(id); }
    public TrackAcousticProfile getTrackAcoustic(String id) { return id == null ? null : trackAcoustics.get(id); }
    public BrakeAcousticProfile getBrake(String id) { return id == null ? null : brakes.get(id); }
    public BogieAcousticProfile getBogie(String id) { return id == null ? null : bogies.get(id); }
    public CarbodyAcousticProfile getCarbody(String id) { return id == null ? null : carbodies.get(id); }
}
