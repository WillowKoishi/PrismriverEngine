package willow.train.prismriver.api;

public enum TractionMode {
    /** Traction cut off / parked / zero excitation. */
    OFF,
    /** Zero-speed torque / flux excitation hold (e.g. hill start / pre-magnetization). */
    HOLD_EXCITED,
    /** Active motoring traction. */
    TRACTION,
    /** Coasting (inverter gated off, mechanical/gearbox/wheel-rail/aero continue). */
    COASTING,
    /** Regenerative electric braking (negative slip). */
    REGEN_BRAKING
}
