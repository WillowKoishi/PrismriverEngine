package willow.train.prismriver.api;

/**
 * Switchable exterior finite moving line source Doppler implementation strategies.
 */
public enum DopplerMode {
    /**
     * Share spectral parameter frames across line segments; each segment runs its own
     * lightweight phase-accumulating oscillators scaled by its segment-specific Doppler ratio
     * with Nyquist anti-aliasing cutoff (zero comb filtering for tonal VVVF).
     */
    OSCILLATOR_DOPPLER,

    /**
     * Render decorrelated dry buses into ring buffers and read each line segment via
     * 4-point Cubic Hermite variable delay taps (unified propagation delay + Doppler resampling).
     */
    DELAY_LINE_DOPPLER,

    /**
     * Hybrid: tonal deterministic sources (VVVF/gearbox/mechanical) use OSCILLATOR_DOPPLER,
     * while broadband noise sources (wheel-rail/aerodynamic) use DELAY_LINE_DOPPLER.
     */
    HYBRID
}
