package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.Gate;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.MovingShotCalculator;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.ServoTurret;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.Shooter;

@TeleOp(name = "TeleOpBiobuzz")
public class MarandaTele extends LinearOpMode {

    private boolean rampUp = false;

    // Hood clamp limits
    private static final double MIN_HOOD_POS = 0.0;
    private static final double MAX_HOOD_POS = 1.0;

    // Manual D-pad trim offsets
    private int velocityOffset = 0;
    final int INCREMENT = 20;
    private double hoodOffset = 0.0;
    private double targetHood = 0.46;

    private DcMotorEx frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private boolean isFiring = false;
    private IMU imu;

    @Override
    public void runOpMode() {
        Robot robot;
        Gamepad currentGamepad1 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();

        frontLeftDrive = hardwareMap.get(DcMotorEx.class, "fL");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "fR");
        backLeftDrive = hardwareMap.get(DcMotorEx.class, "bL");
        backRightDrive = hardwareMap.get(DcMotorEx.class, "bR");


        frontLeftDrive.setDirection(DcMotorEx.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorEx.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotorEx.Direction.FORWARD);
        backRightDrive.setDirection(DcMotorEx.Direction.FORWARD);

        // Initialize mechanisms
        robot = new Robot(hardwareMap, false);
        robot.follower.setPose(OpModeStorage.autonomousEndPose);
        robot.follower.update();
        robot.turret.setAngleOffsetDeg(OpModeStorage.turretEndAngleDeg);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        double botHeading, rotX, rotY, x, y, rx;

        waitForStart();

        while (opModeIsActive()) {

            previousGamepad1.copy(currentGamepad1);
            currentGamepad1.copy(gamepad1);

            if (robot.follower.pose().y() >= 70.0) {
                ServoTurret.GOAL_X = 60.0;
                ServoTurret.GOAL_Y = 80.0;
            } else {
                ServoTurret.GOAL_X = 60.0;
                ServoTurret.GOAL_Y = 60.0;
            }

            if (currentGamepad1.left_stick_button && !previousGamepad1.left_stick_button) {
                robot.follower.setPose(new Pose(6, 130, Math.toRadians(90)));  // Dec 1, 2026
            }

            /*--------------------------------------------------
            LOCALIZATION & MOVING SHOT CALCULATOR
            ---------------------------------------------------*/
            robot.follower.update();

            // Aims turret (with velocity lead) and computes quartic flywheel RPM & hood position
            robot.updateMovingShot();

            /*--------------------------------------------------
            RAMP TOGGLE (A Button)
            ---------------------------------------------------*/
            if (currentGamepad1.a && !previousGamepad1.a) {
                rampUp = !rampUp;
            }
            if (rampUp) {
                robot.ramp.rampUp();
            } else {
                robot.ramp.rampDown();
            }

            /*--------------------------------------------------
            INTAKE (Right Bumper) & SHOOTER (Left Bumper)
            ---------------------------------------------------*/
            if (currentGamepad1.right_bumper) {
                if (currentGamepad1.left_bumper) {
                    // Both bumpers: spin shooter, open gate, and feed
                    isFiring = true;
                    robot.shooter.enableMovingShotTarget(); // Dec 1, 2026
                    robot.shooter.on(); // Dec 1, 2026
                    robot.intake.intakeTeleShoot();
                    robot.gate.gateOpen();
                } else {
                    // Right bumper only: intake only
                    isFiring = false;
                    robot.shooter.off(); // Dec 1, 2026
                    robot.intake.intakeTele();
                    robot.gate.gateClosed();
                }
            } else {
                if (currentGamepad1.left_bumper) {
                    // Left bumper only: spin up shooter & open gate
                    isFiring = true;
                    robot.shooter.enableMovingShotTarget();// Dec 1, 2026
                    robot.shooter.on();// Dec 1, 2026
                    robot.intake.stopTele();
                    robot.gate.gateOpen();
                } else {
                    // Neither bumper: stop everything
                    isFiring = false;
                    robot.gate.gateClosed();
                    robot.intake.stopTele();
                    robot.shooter.off(); // Dec 1, 2026
                }
            }

            /*--------------------------------------------------
            D-PAD TRIMS & SHOOTER / HOOD APPLICATION
            ---------------------------------------------------*/
            if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
                velocityOffset += INCREMENT;
            } else if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
                velocityOffset -= INCREMENT;
            }

            if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right) {
                hoodOffset += 0.03;
            } else if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
                hoodOffset -= 0.03;
            }

            // Apply manual velocity offset on top of MovingShotCalculator's target
            if (isFiring && robot.movingShot.getSolution().valid) {
                double adjustedRpm = Math.max(MovingShotCalculator.MIN_RPM,
                        Math.min(MovingShotCalculator.MAX_RPM, robot.movingShot.getSolution().flywheelRpm + velocityOffset));
                robot.shooter.setTargetRpm(adjustedRpm);
            } // Dec 1, 2026

            // Run Shooter P+F controller once per loop
            robot.shooter.periodic(); // Dec 1, 2026

            // Update hood position from MovingShotCalculator when not actively firing
            if (!isFiring && robot.movingShot.getSolution().valid) {
                targetHood = Math.max(MIN_HOOD_POS, Math.min(MAX_HOOD_POS, robot.movingShot.getSolution().hoodPosition + hoodOffset));
                robot.hood.setPosition(targetHood);
            } // Dec 1, 2026

            /*--------------------------------------------------
            FIELD-CENTRIC MECANUM DRIVE
            ---------------------------------------------------*/
            y = -gamepad1.left_stick_y;         // forward/back
            x = gamepad1.left_stick_x;          // strafe
            rx = gamepad1.right_stick_x * 0.8;  // rotation
            botHeading = robot.follower.pose().heading();
            rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
            rotX *= 1.11;

            moveRobot(rotY, rotX, rx);

            /*--------------------------------------------------
            TELEMETRY
            ---------------------------------------------------*/
            telemetry.addData("Pose (X, Y)", "%.1f, %.1f", robot.follower.pose().x(), robot.follower.pose().y());
            telemetry.addData("Dist Real / Eff (in)", "%.1f / %.1f", robot.movingShot.getSolution().distanceToGoal, robot.movingShot.getSolution().effectiveDistance);
            telemetry.addData("Ramp Up", rampUp);
            telemetry.addData("Hood Position", "%.3f", targetHood);
            telemetry.addData("Flywheel Target / Actual", "%.0f / %.0f", robot.shooter.getTargetRpm(), robot.shooter.getVelocityRpm());
            telemetry.addData("Shooter Ready", robot.shooter.atTarget());
            telemetry.addData("Turret Target / Actual (deg)", "%.1f / %.1f", robot.turret.getTargetAngleDegrees(), robot.turret.getTurretAngleDegrees());
            telemetry.update();
        }

        // Stop all motors cleanly on OpMode stop
        robot.shooter.off();
        robot.intake.stopTele();
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
        robot.turret.stop();
    }

    public void moveRobot(double x, double y, double yaw) {
        double frontLeftPower  = x + y + yaw;
        double frontRightPower = x - y - yaw;
        double backLeftPower   = x - y + yaw;
        double backRightPower  = x + y - yaw;

        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);
    }
}