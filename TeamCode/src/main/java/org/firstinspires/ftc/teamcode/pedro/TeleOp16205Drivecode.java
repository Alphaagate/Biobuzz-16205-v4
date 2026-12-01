package org.firstinspires.ftc.teamcode.pedro;

import com.arcrobotics.ftclib.controller.PIDController;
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
import org.firstinspires.ftc.teamcode.pedro.mechanisms.ServoTurret;

@TeleOp(name = "AustinTele")
public class TeleOp16205Drivecode extends LinearOpMode {

    private Follower follower;
    private ServoTurret turret;
    private Gate gate;
    private static final double HIVE_X = 60.0;
    private static final double HIVE_Y = 60.0;
    private static final double SLOPE_A = 73.68;
    private static final double INTERCEPT_B = 1475.55;

    public static double p = 0.015, i = 0.0, d = 0.0;
    public static double f = 0.00041;
    private boolean rampUp = false;
    private boolean lastA = false;

    private boolean idleOn = false;
    private PIDController controller = new PIDController(p, i, d);

    private static int target_velocity = 1500;
    private int velocityOffset = 0;
    final int MAX_VELOCITY = 2200;
    final int INCREMENT = 20;

    private DcMotorEx intake, transfer, frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive, outtakemotor;
    private Servo hoodservo, rampservo;
    private double hoodposition = 0.5;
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

        outtakemotor = hardwareMap.get(DcMotorEx.class, "outtakemotor");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        hoodservo = hardwareMap.get(Servo.class, "hoodservo");
        rampservo = hardwareMap.get(Servo.class, "ramp");

        hoodposition = 0.5;
        hoodservo.setPosition(hoodposition);
        rampservo.setPosition(0);

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);

        frontLeftDrive.setDirection(DcMotorEx.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorEx.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotorEx.Direction.FORWARD);
        backRightDrive.setDirection(DcMotorEx.Direction.FORWARD);

        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        double botHeading, rotX, rotY, x, y, rx;


        gate = new Gate(hardwareMap);
        robot = new Robot(hardwareMap, false);
        robot.follower.setPose(OpModeStorage.autonomousEndPose);
        robot.follower.update();
        robot.turret.setAngleOffsetDeg(OpModeStorage.turretEndAngleDeg);


        waitForStart();

        while (opModeIsActive()) {
            if (robot.follower.pose().y() >= 70.0) {
                ServoTurret.GOAL_X = 60.0;
                ServoTurret.GOAL_Y = 96.0;
            } else {
                ServoTurret.GOAL_X = 60.0;
                ServoTurret.GOAL_Y = 48.0;
            }
            previousGamepad1.copy(currentGamepad1);
            currentGamepad1.copy(gamepad1);

            if (currentGamepad1.start && !previousGamepad1.start) {
                //imu.resetYaw();
                follower.setPose(new Pose(6, 130, Math.toRadians(90)));
            }

            /*--------------------
            OUTTAKE MOTOR CODE
            ---------------------*/
            follower.update();
            robot.turret.update(follower);

            double robotX = follower.pose().x();
            double robotY = follower.pose().y();
            double distanceInches = Math.hypot(robotX - HIVE_X, robotY - HIVE_Y);
            double distanceFeet = distanceInches / 12.0;
            int autoVelocity = (int) Math.round(SLOPE_A * distanceFeet + INTERCEPT_B);
            target_velocity = Math.max(0, Math.min(MAX_VELOCITY, autoVelocity + velocityOffset));

            controller.setPID(p, i, d);
            double flywheelVelo = outtakemotor.getVelocity();
            double feedforward = f * target_velocity;
            // Guard against encoder disconnect so PID doesn't slam 100% power when flywheelVelo reads 0
            double pid = (flywheelVelo > 10.0) ? controller.calculate(flywheelVelo, target_velocity) : 0.0;
            double power = pid + feedforward;
            if (currentGamepad1.x && !previousGamepad1.x){
                idleOn = !idleOn;
            }
           /*--------------------------------------------------
            SHOOT BUTTON (Right Trigger) vs INTAKE BUTTON (Left Trigger)
            ---------------------------------------------------*/

            if (currentGamepad1.left_trigger > 0.3) {
                outtakemotor.setPower(Math.max(0.0, Math.min(1.0, power)));
                // Open gate, spin up flywheel, and feed with both intake & transfer
                if (flywheelVelo >= target_velocity - 100) {
                    isFiring = true;
                }
                if (isFiring) {
                    gate.gateOpen();
                    intake.setPower(0.8);
                    transfer.setPower(0.3);
                } else {
                    gate.gateClosed();
                    intake.setPower(0.0);
                    transfer.setPower(0.0);
                }
            } else {
                // Close gate & stop flywheel whenever shoot button is not pressed
                isFiring = false;
                gate.gateClosed();
                outtakemotor.setPower(idleOn ? 0.3 : 0.0);

                controller.reset();

                if (currentGamepad1.right_trigger > 0.3) {
                    // Intake only + slow transfer (0.1)
                    intake.setPower(0.8);
                    transfer.setPower(0.8);
                } else if (currentGamepad1.right_bumper) {
                    // Reverse/unjam intake
                    transfer.setPower(-0.4);
                    intake.setPower(-0.8);
                } else if (gamepad1.a) {
                    rampservo.setPosition(0);    // Move servo to UP position
                }
                else if (gamepad1.b) {
                    rampservo.setPosition(0.8);
                }//rampup is command builder so the commands dont doanything in teleop
//                else if (currentGamepad1.x && !previousGamepad1.x) {
//                    idleOn = !idleOn;
//                    robot.shooter.setPower(0.3);
//                }

                //                if (gamepad1.y) {
//                    robot.shooter.setPower(0);
//                    idleOn = false;
//                }
                else {

                    intake.setPower(0.0);
                    transfer.setPower(0.0);
                }
            }




            // D-pad velocity trim for outtake motor
            if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
                velocityOffset += INCREMENT;
            } else if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
                velocityOffset -= INCREMENT;
            }

            // Hood servo control
            if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right) {
                robot.turret.adjustTrim(-5.0);
            } else if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
                robot.turret.adjustTrim(5.0);
            }

            hoodservo.setPosition(hoodposition);

            // Field-centric Mecanum drive
            y = -gamepad1.left_stick_y;     // forward/back
            x = gamepad1.left_stick_x;      // strafe
            rx = gamepad1.right_stick_x * 0.8;  // rotation
            //botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            botHeading = follower.pose().heading();
            rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
            rotX *= 1.11;

            moveRobot(rotY, rotX, rx);

            telemetry.addData("Pose (X, Y)", "%.1f, %.1f", robotX, robotY);
            telemetry.addData("Distance to Hive (ft)", "%.2f", distanceFeet);
            telemetry.addData("Hood Position", "%.2f", hoodposition);
            telemetry.addData("Outtake Power", "%.2f", Math.max(0.0, Math.min(1.0, power)));
            telemetry.addData("Target Velocity (ticks/s)", target_velocity);
            telemetry.addData("Actual Velocity (ticks/s)", "%.1f", flywheelVelo);
//            telemetry.addData("Target / Actual (deg)", "%.1f / %.1f", turret.getTargetAngleDegrees(), turret.getTurretAngleDegrees());
            telemetry.update();
        }

        // Stop all motors cleanly on OpMode stop
        outtakemotor.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
        robot.turret.stop();
    }

    public void moveRobot(double x, double y, double yaw) {
        double frontLeftPower    =  x + y + yaw;
        double frontRightPower   =  x - y - yaw;
        double backLeftPower     =  x - y + yaw;
        double backRightPower    =  x + y - yaw;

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