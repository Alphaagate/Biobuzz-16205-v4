
package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Hood {

    private final Servo hood;

    // =========================================
    // BALLISTIC CONFIGURATION
    // =========================================

    // Replace these with your measured dimensions (inches).
    public static double TARGET_HEIGHT_IN = 0.0;
    public static double SHOOTER_EXIT_HEIGHT_IN = 0.0;

    // Desired angle at which the ball enters the target.
    public static double TARGET_ENTRY_ANGLE_DEGREES = 0.0;

    // =========================================
    // HOOD MECHANICAL LIMITS
    // =========================================

    // Example values. Calibrate these for your mechanism.
    public static double MIN_LAUNCH_ANGLE_DEG = 20.0;
    public static double MAX_LAUNCH_ANGLE_DEG = 70.0;

    // Servo positions corresponding to the two launch-angle limits.
    // These are calibration values, NOT universal servo positions.
    public static double SERVO_AT_MIN_ANGLE = 0.30;
    public static double SERVO_AT_MAX_ANGLE = 0.70;

    private double commandedAngle = 0;
    private double servoPosition = 0.5;

    public Hood(HardwareMap hardwareMap) {
        hood = hardwareMap.get(Servo.class, "hoodservo");
    }

    // =========================================
    // BALLISTIC CALCULATION
    // =========================================
    public static final double HOLD = 0.5;



    public void hold() {
        hood.setPosition(HOLD);
    }

    public void setPosition(double p) { servoPosition = clamp(p, 0, 1); hood.setPosition(servoPosition); }

    public CommandBuilder holdhood() { return Commands.instant(this::hold); }

    // =========================================
    // HELPERS
    // =========================================

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public double getCommandedAngle() {
        return commandedAngle;
    }

    public double getServoPosition() {
        return servoPosition;
    }
}
