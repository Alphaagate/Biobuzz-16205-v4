
package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class ServoTurret {

    private DcMotorEx turretMotor;
    private double angleOffsetDeg = 0.0;   // 0 in auto, set from auto's end angle in teleop


    // =========================================
    // FIELD TARGET: HIVE
    // =========================================

    public static double GOAL_X = 60.0;
    public static double GOAL_Y = 60.0;



    // =========================================
    // PHYSICAL CONFIGURATION
    // =========================================

    public static double TURRET_OFFSET_FROM_ROBOT_CENTER = 1.0;

    // =========================================
    // MOTOR AND GEARING
    // =========================================

    // goBILDA 435 RPM Yellow Jacket
    // Encoder resolution at motor gearbox output.

    public static double MOTOR_TICKS_PER_REV = 384.5;

    // External gear teeth
    public static final double TURRET_GEAR_TEETH = 80.0;
    public static final double MOTOR_GEAR_TEETH = 27.0;

    // Motor rotations per turret rotation
    public static final double GEAR_RATIO =
            TURRET_GEAR_TEETH / MOTOR_GEAR_TEETH;


    // =========================================
    // SOFT LIMITS
    // =========================================

    // 0 degrees = forward
    // Positive = counterclockwise

    public static double MIN_ANGLE_DEG = -175.0;
    public static double MAX_ANGLE_DEG = 175.0;


    // =========================================
    // MOTOR TUNING
    // =========================================

    public static double MAX_POWER = 0.6;

    public static double POSITION_P = 10.0;

    public static int TOLERANCE_TICKS = 8;

    public static double TRIM_DEG = 0.0;

    public static double HEADING_OFFSET = 0.0;

    public static double HEADING_OFFSET_STEP =
            Math.toRadians(2.0);


    // =========================================
    // STATE
    // =========================================

    private double distanceToGoal = 0.0;

    private int targetTicks = 0;

    private double targetAngleDeg = 0.0;

    private Pose currentRobotPose = null;


    // =========================================
    // INITIALIZATION
    // =========================================

    public void init(HardwareMap hwMap) {
        init(hwMap, true);
    }

    public void init(HardwareMap hwMap, boolean resetEncoder) {
        turretMotor = hwMap.get(DcMotorEx.class, "turret");
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (resetEncoder) {
            // Turret must be physically centered. Current position becomes 0.
            turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turretMotor.setTargetPosition(0);
        } else {
            // Keep the existing encoder count (e.g. carried over from auto).
            // Hold the CURRENT position, not 0, so it doesn't snap forward.
            turretMotor.setTargetPosition(turretMotor.getCurrentPosition());
        }

        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setPositionPIDFCoefficients(POSITION_P);
        turretMotor.setPower(MAX_POWER);

        targetTicks = turretMotor.getCurrentPosition();
        targetAngleDeg = getTurretAngleDegrees();
    }

    // =========================================
    // AUTOMATIC FIELD TARGETING
    // =========================================

    public void update(Follower follower) {

        aimAtFieldPoint(
                follower.pose(),
                GOAL_X,
                GOAL_Y
        );
    }

    public void setAngleOffsetDeg(double offset) {
        angleOffsetDeg = offset;
    }

    public void aimAtFieldPoint(
            Pose robotPose,
            double goalX,
            double goalY
    ) {

        double dx = goalX - getTurretX(robotPose);

        double dy = goalY - getTurretY(robotPose);

        double distance = Math.hypot(dx, dy);

        double fieldAngle = Math.atan2(dy, dx);

        aimAtFieldAngle(
                robotPose,
                fieldAngle,
                distance
        );
    }


    // =========================================
    // TURRET POSITION CONTROL
    // =========================================


    public void aimAtFieldAngle(
            Pose robotPose,
            double fieldAngle,
            double distance
    ) {
        currentRobotPose = robotPose;
        distanceToGoal = distance;

        // Desired angle relative to the robot, with calibration offsets
        double relative = normalizeAngle(fieldAngle - robotPose.heading());
        relative = normalizeAngle(relative + HEADING_OFFSET);

        double desiredDeg = Math.toDegrees(relative) + TRIM_DEG;

        // Where the turret actually is (NOT normalized; limited by the wire)
        double currentDeg = getTurretAngleDegrees();

        // Equivalent targets: same direction, different number of turns
        double base = normalizeDegrees(desiredDeg);   // -180..180
        double[] candidates = { base, base + 360.0, base - 360.0 };

        double bestTarget = Double.NaN;
        double bestDistance = Double.MAX_VALUE;

        // Pick the candidate INSIDE the wire limits that is closest to the current angle
        for (double candidate : candidates) {
            if (candidate < MIN_ANGLE_DEG || candidate > MAX_ANGLE_DEG) continue;

            double dist = Math.abs(candidate - currentDeg);
            if (dist < bestDistance) {
                bestDistance = dist;
                bestTarget = candidate;
            }
        }

        // If limits are narrower than 360 and the goal is in the dead zone,
        // no candidate fits: go to the nearest limit instead.
        if (Double.isNaN(bestTarget)) {
            double distToMin = Math.abs(base - MIN_ANGLE_DEG);
            double distToMax = Math.abs(base - MAX_ANGLE_DEG);
            bestTarget = (distToMin < distToMax) ? MIN_ANGLE_DEG : MAX_ANGLE_DEG;
        }

        // Final safety clamp
        bestTarget = Math.max(MIN_ANGLE_DEG, Math.min(MAX_ANGLE_DEG, bestTarget));

        targetAngleDeg = bestTarget;
        targetTicks = (int) Math.round((bestTarget - angleOffsetDeg) * ticksPerDegree());
        turretMotor.setTargetPosition(targetTicks);
        turretMotor.setPower(MAX_POWER);
    }

    public int getCurrentTicks() {
        return turretMotor.getCurrentPosition();
    }

    // =========================================
    // TURRET POSITION
    // =========================================

    public double getTurretX(Pose p) {

        return p.x()
                - TURRET_OFFSET_FROM_ROBOT_CENTER
                * Math.cos(p.heading());
    }


    public double getTurretY(Pose p) {

        return p.y()
                - TURRET_OFFSET_FROM_ROBOT_CENTER
                * Math.sin(p.heading());
    }


    // =========================================
    // ENCODER CONVERSION
    // =========================================

    private double ticksPerDegree() {

        return (
                MOTOR_TICKS_PER_REV * GEAR_RATIO
        ) / 360.0;
    }


    // =========================================
    // MOTOR CONTROL
    // =========================================

    public void stop() {

        turretMotor.setPower(0);
    }


    public boolean atTarget() {

        return Math.abs(
                turretMotor.getCurrentPosition()
                        - targetTicks
        ) <= TOLERANCE_TICKS;
    }


    // =========================================
    // MANUAL CALIBRATION
    // =========================================

    public void adjustTrim(double deltaDeg) {

        TRIM_DEG += deltaDeg;
    }

    public CommandBuilder adjustTrimCommand() {
        return Commands.instant(() -> adjustTrim(-5.0));
    }

    public void adjustHeadingOffset(double d) {

        HEADING_OFFSET += d;
    }


    public void resetHeadingOffset() {

        HEADING_OFFSET = 0.0;
    }


    // =========================================
    // ANGLE NORMALIZATION
    // =========================================
    private double normalizeDegrees(double deg) {
        while (deg > 180.0)   deg -= 360.0;
        while (deg <= -180.0) deg += 360.0;
        return deg;
    }
    private double normalizeAngle(double a) {

        while (a > Math.PI) {
            a -= 2.0 * Math.PI;
        }

        while (a < -Math.PI) {
            a += 2.0 * Math.PI;
        }

        return a;
    }


    // =========================================
    // TELEMETRY
    // =========================================

    public double getDistanceToGoal() {

        return distanceToGoal;
    }


    public int getTargetTicks() {

        return targetTicks;
    }


    public double getTargetAngleDegrees() {

        return targetAngleDeg;
    }


    public double getTurretAngleDegrees() {
        return turretMotor.getCurrentPosition() / ticksPerDegree() + angleOffsetDeg;
    }


    public Pose getCurrentRobotPose() {

        return currentRobotPose;
    }
}
