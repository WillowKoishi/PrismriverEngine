package willow.train.prismriver.profile;

import willow.train.prismriver.api.ModulationMode;
import willow.train.prismriver.api.Provenance;

import java.util.ArrayList;
import java.util.List;

/**
 * Single PWM modulation stage definition (e.g., async_400, async_1000, sync_3, sync_1).
 */
public final class ModulationStageProfile {

    public static final class SidebandEntry {
        public float carrierMultiplier;
        public float fundamentalMultiplier;
        public float amplitude;

        public SidebandEntry(float carrierMultiplier, float fundamentalMultiplier, float amplitude) {
            this.carrierMultiplier = carrierMultiplier;
            this.fundamentalMultiplier = fundamentalMultiplier;
            this.amplitude = amplitude;
        }
    }

    public String id;
    public ModulationMode mode;
    /** Carrier frequency in Hz (used when mode == ASYNCHRONOUS). */
    public float annotatedCarrierHz;
    /** Pulse ratio N (used when mode == SYNCHRONOUS, e.g. 3 or 1). */
    public int annotatedPulseRatio;
    /** Stator electrical frequency threshold to enter this stage when accelerating. */
    public float enterFreqHz;
    /** Stator electrical frequency threshold to drop back when decelerating (hysteresis). */
    public float exitFreqHz;
    /** Crossfade transition duration in milliseconds. */
    public float transitionMs = 25.0f;
    /** Subtle carrier dither / spread bandwidth in Hz (0 for fixed tone). */
    public float carrierSpreadHz = 0.0f;
    public float stageGain = 1.0f;
    public final List<SidebandEntry> sidebands = new ArrayList<>();
    public Provenance provenance = Provenance.ESTIMATED;
    public String provenanceNote = "";

    public ModulationStageProfile(String id, ModulationMode mode, float annotatedCarrierHz,
                                  int annotatedPulseRatio, float enterFreqHz, float exitFreqHz) {
        this.id = id;
        this.mode = mode;
        this.annotatedCarrierHz = annotatedCarrierHz;
        this.annotatedPulseRatio = annotatedPulseRatio;
        this.enterFreqHz = enterFreqHz;
        this.exitFreqHz = exitFreqHz;
    }
}
