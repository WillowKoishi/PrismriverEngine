package willow.train.prismriver.api;

public enum ModulationMode {
    OFF,
    ASYNCHRONOUS,
    SYNCHRONOUS;

    public static ModulationMode fromString(String s, ModulationMode fallback) {
        if (s == null || s.isBlank()) return fallback;
        try {
            return ModulationMode.valueOf(s.trim().toUpperCase());
        } catch (IllegalArgumentException e) {
            return fallback;
        }
    }
}
