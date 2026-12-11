package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public final class HardwareNames {
    private HardwareNames() {}

    // Drivetrain (Expansion Hub)
    public static String FRONT_LEFT = "frontLeft";
    public static String FRONT_RIGHT = "frontRight";
    public static String BACK_LEFT = "backLeft";
    public static String BACK_RIGHT = "backRight";

    public static String PINPOINT = "pinpoint";
    public static String IMU = "imu";

    // Motors (Control Hub)
    public static String INTAKE = "intake";
    public static String TRANSFER = "transfer";
    public static String SHOOTER = "shooter";    // flywheel motor with the encoder
    public static String SHOOTER_2 = "shooter2";

    // Servos (Control Hub)
    public static String HOOD = "hoodServo";
    public static String LATCH = "stopperServo";

    public static String TURRET = "turretServo1";
    // TODO delete (quad turret): the other 3 Axons on their own ports. Robot drives all four with
    public static String TURRET_2 = "turretServo2";
    public static String TURRET_3 = "turretServo3";
    public static String TURRET_4 = "turretServo4";
    public static String TURRET_FEEDBACK = "axonFeedback";
    public static String FLOWER_SERVO = "flowerServo";

    public static String LIMELIGHT = "limelight";
    public static int LIMELIGHT_PIPELINE = 0;

    // TODO: add the Arducam name here  when Hive AprilTag vision is added back.
}
