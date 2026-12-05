package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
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

@TeleOp(name = "MarandaTele ")
public class MarandaTele extends LinearOpMode {

    private Follower follower;
    private ServoTurret turret;
    private Shooter shooter; // Dec 1, 2026
    private MovingShotCalculator shotCalculator; // Dec 1, 2026
    private Gate gate;
    private boolean rampUp = false;

    // Hood clamp limits
    private static final double MIN_HOOD_POS = 0.2;
    private static final double MAX_HOOD_POS = 0.65;

    // Manual D-pad trim offsets
    private int velocityOffset = 0;
    final int INCREMENT = 20;
    private double hoodOffset = 0.0;
    private double targetHood = 0.46;

    private DcMotorEx intake, transfer, frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private Servo hoodservo, rampservo;
    private boolean isFiring = false;
    private boolean fireLatched = false; // stays true once shooter hits target, until LB released (prevents gate stutter)
    private IMU imu;

    @Override
    public void runOpMode() {

        // [Fix N3] Enable BulkCachingMode.AUTO on all REV Hubs for faster, more consistent loop times
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        Gamepad currentGamepad1 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();

        Gamepad currentGamepad2 = new Gamepad();
        Gamepad previousGamepad2 = new Gamepad();

        frontLeftDrive = hardwareMap.get(DcMotorEx.class, "fL");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "fR");
        backLeftDrive = hardwareMap.get(DcMotorEx.class, "bL");
        backRightDrive = hardwareMap.get(DcMotorEx.class, "bR");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        hoodservo = hardwareMap.get(Servo.class, "hoodservo");
        rampservo = hardwareMap.get(Servo.class, "ramp");

        hoodservo.setPosition(0.46);
        rampservo.setPosition(1.0);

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
        follower.setPose(new Pose(8.672, 103.9427, Math.toRadians(270)));

        // [Fix N12 / N2] Reset static turret trim at TeleOp init so old trims don't persist
        ServoTurret.TRIM_DEG = 0.0;

        // Initialize mechanisms
        // [Fix B4 - Auto-to-TeleOp handoff] Preserve encoder & load ending Auto pose/turret angle
        turret = new ServoTurret();
        turret.init(hardwareMap,false); //The turret will sit at the physical angle at the end of Auto, Dec 2, 2026
        //Get the end pose from the autonomous program
        if (OpModeStorage.autonomousEndPose != null) {
            follower.setPose(OpModeStorage.autonomousEndPose);
            turret.setAngleOffsetDeg(OpModeStorage.turretEndAngleDeg);
        }

        follower.update();

        shooter = new Shooter(hardwareMap); // Dec 1, 2026
        shotCalculator = new MovingShotCalculator(shooter, turret); // Dec 1, 2026
        // [Fix B2] Disable RPM setting inside MovingShotCalculator so TeleOp sets target RPM only once per loop
        MovingShotCalculator.APPLY_SHOOTER_SPEED = false; //D-pad offset continues to work
        MovingShotCalculator.LEAD_GAIN = 0.0; //TURN OFF shoot on the move, Dec 2, 2026

        gate = new Gate(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        double botHeading, rotX, rotY, x, y, rx;

        waitForStart();

        while (opModeIsActive()) {

            previousGamepad1.copy(currentGamepad1);
            currentGamepad1.copy(gamepad1);

            previousGamepad2.copy(currentGamepad2);
            currentGamepad2.copy(gamepad2);

            if (follower.pose().y() >= 70.0) {
                ServoTurret.GOAL_X = 60.0;
                ServoTurret.GOAL_Y = 84.0;
            } else {
                ServoTurret.GOAL_X = 60.0;
                ServoTurret.GOAL_Y = 60.0;
            }

            // 4-point Relocalization
            if (currentGamepad1.start && !previousGamepad1.start) {
                follower.setPose(new Pose(84.5, 8, Math.toRadians(90)));      // start
            } else if (currentGamepad1.x && !previousGamepad1.x) {
                follower.setPose(new Pose(6.8, 8, Math.toRadians(0)));       // X
            } else if (currentGamepad1.y && !previousGamepad1.y) {
                follower.setPose(new Pose(8, 134.2, Math.toRadians(0)));    // Y
            } else if (currentGamepad1.b && !previousGamepad1.b) {
                follower.setPose(new Pose(7.3, 55.4, Math.toRadians(270)));     // B
            }

            /*--------------------------------------------------
            LOCALIZATION & MOVING SHOT CALCULATOR
            ---------------------------------------------------*/
            follower.update();

            // Aims turret (with velocity lead) and computes quartic flywheel RPM & hood position
            shotCalculator.update(follower); // Dec 1, 2026
            MovingShotCalculator.ShotSolution sol = shotCalculator.getSolution(); // Dec 1, 2026

            /*--------------------------------------------------
            RAMP TOGGLE (A Button)
            ---------------------------------------------------*/
            if (currentGamepad1.a && !previousGamepad1.a) {
                rampUp = !rampUp;
            }
            if (rampUp) {
                rampservo.setPosition(0.05);
            } else {
                rampservo.setPosition(0.9);
            }

            /*--------------------------------------------------
            D-PAD TRIMS & SHOOTER / HOOD APPLICATION
            ---------------------------------------------------*/
            if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
                velocityOffset += INCREMENT;
            } else if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
                velocityOffset -= INCREMENT;
            }

            // [Fix B3] Clamp manual hood trim offset so driver cannot over-drive servo
            if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right) {
                turret.adjustTrim(-3.0);
            } else if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
                turret.adjustTrim(3.0);
            }

           /*--------------------------------------------------
            UNJAM / SPIT (Left Trigger), INTAKE (Right Bumper) & SHOOTER FEED (Left Bumper), Left Bumper + Right Bumper = shoot
            Right Bumper Only — Intake: Runs intake (-1.0) and transfer (0.4) with gate closed and shooter off.
            Left Bumper Only — Pre-Spin / Ready: Spins up shooter to target RPM; holds transfer at 0.0 until shooter.atTarget() is true, then opens gate.
            Left Bumper + Right Bumper — Shoot: Spins shooter + intake (-1.0); as soon as shooter.atTarget() is true, opens gate and feeds transfer (0.8).
            ---------------------------------------------------*/
            isFiring = currentGamepad1.left_bumper;
            // Latch: once the flywheel reaches target while LB is held, stay ready until LB is released
            // (RPM dips from each ball no longer close the gate mid-volley).
            // Never ready if there's no valid shot solution (flywheel is off in that case).
            if (!isFiring || !sol.valid) {
                fireLatched = false;
            } else if (shooter.atTarget()) { //shooter.atTarget():indicating whether the shooter's flywheel has reached—and stabilized at—its target speed.
                fireLatched = true;
            }
            boolean readyToFire = fireLatched;

            if (currentGamepad1.left_trigger > 0.3) {
                // Pull Left Trigger: reverse intake & transfer to unjam / spit out balls
                intake.setPower(1);
                transfer.setPower(-0.9);
                gate.gateClosed();
            } else if (currentGamepad1.right_bumper) {
                if (currentGamepad1.left_bumper) {
                    // Both bumpers: Runs the intake and transfer to feed balls through the open gate into the spinning flywheel to launch them
                    intake.setPower(-0.95);
                    if (readyToFire) {
                        transfer.setPower(0.8);
                        gate.gateOpen();
                    } else {
                        transfer.setPower(0.0); // [Fix B1]
                        gate.gateClosed();      // [Fix N4]
                    }
                } else {
                    // Right bumper only: intake only
                    intake.setPower(-0.95);
                    transfer.setPower(0.3);
                    gate.gateClosed();
                }
            } else {
                if (currentGamepad1.left_bumper) {
                    // Left bumper only: warm up the flywheel while driving into position;
                    intake.setPower(0.0);
                    transfer.setPower(0.0);
                    if (readyToFire) {
                        gate.gateOpen();  //open gate only when shooter.atTarget() is true [Fix N4]
                    } else {
                        gate.gateClosed();
                    }
                } else {
                    // Neither bumper: stop intake/transfer & close gate
                    gate.gateClosed();
                    intake.setPower(0.0);
                    transfer.setPower(0.0);
                }
            }

            // [Fix B2] Single setTargetRpm() call per loop so shooter.atTarget() timer does not reset
            if (currentGamepad1.left_trigger > 0.3) {
                // Priority jam override: stop flywheel while spitting balls
                shooter.off();
            } else if (isFiring && sol.valid) {
                double adjustedRpm = Math.max(MovingShotCalculator.MIN_RPM,
                        Math.min(MovingShotCalculator.MAX_RPM, sol.flywheelRpm + velocityOffset));
                shooter.setTargetRpm(adjustedRpm);
                shooter.on(); // shooter.on() flips the shooter's activated flag to true
                // so that shooter.periodic() actually runs the flywheel's P+F velocity controller and sends power to the flywheel motor(s).
            } else if (currentGamepad2.left_bumper) {
                // Driver 2 holds left bumper -> idle spin ONLY (1000 ticks/s); gate stays closed
                shooter.idleSpin();
                shooter.on();
            } else {
                shooter.off();
            }

            // Run Shooter P+F controller once per loop
            shooter.periodic(); // Dec 1, 2026

            // [B5 kept intentional] Update hood position from MovingShotCalculator when not actively firing
            if (sol.valid) {
                double newHood = Math.max(MIN_HOOD_POS, Math.min(MAX_HOOD_POS, sol.hoodPosition + hoodOffset));
                if (Math.abs(newHood - targetHood) > 0.005) { //deadband prevents micro-buzzing
                    targetHood = newHood;
                    hoodservo.setPosition(targetHood);
                }
            } // Dec 1, 2026

            /*--------------------------------------------------
            FIELD-CENTRIC MECANUM DRIVE
            ---------------------------------------------------*/
            y = -gamepad1.left_stick_y;         // forward/back
            x = gamepad1.left_stick_x;          // strafe
            rx = gamepad1.right_stick_x * 0.8;  // rotation
            botHeading = follower.pose().heading();
            rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
            rotX *= 1.11;

            moveRobot(rotY, rotX, rx);

            /*--------------------------------------------------
            TELEMETRY
            ---------------------------------------------------*/
            telemetry.addData("Pose (X, Y)", "%.1f, %.1f", follower.pose().x(), follower.pose().y());
            telemetry.addData("Dist Real / Eff (in)", "%.1f / %.1f", sol.distanceToGoal, sol.effectiveDistance);
            telemetry.addData("Ramp Up", rampUp);
            telemetry.addData("Hood Position", "%.3f", targetHood);
            telemetry.addData("Flywheel Target / Actual", "%.0f / %.0f", shooter.getTargetRpm(), shooter.getVelocityRpm());
            telemetry.addData("Shooter Ready", shooter.atTarget());
            telemetry.addData("Turret Target / Actual (deg)", "%.1f / %.1f", turret.getTargetAngleDegrees(), turret.getTurretAngleDegrees());
            telemetry.update();
        }

        // Stop all motors cleanly on OpMode stop
        shooter.off();
        intake.setPower(0);
        transfer.setPower(0);
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
        turret.stop();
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