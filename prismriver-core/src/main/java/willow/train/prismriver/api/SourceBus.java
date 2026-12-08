package willow.train.prismriver.api;

public enum SourceBus {
    ELECTROMAGNETIC,
    MOTOR_MECHANICAL,
    GEARBOX,
    WHEEL_RAIL,
    AERODYNAMIC,
    AUXILIARY,
    AMBIENT,
    BRAKE;

    public static final int COUNT = values().length;
}
