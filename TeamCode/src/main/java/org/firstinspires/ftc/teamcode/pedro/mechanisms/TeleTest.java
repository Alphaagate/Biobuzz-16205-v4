package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedro.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Robot;

import java.util.zip.Adler32;

@TeleOp(name = "TuffTeleTest")
public class TeleTest extends OpMode {
    Robot robot;

    private boolean rampUp = false;
    private boolean lastA = false;
    private boolean idleOn = false;

    Gamepad currentGamepad1 = new Gamepad();
    Gamepad previousGamepad1 = new Gamepad();


    @Override
    public void init() {
        robot = new Robot(hardwareMap, false);
        robot.follower.setPose(OpModeStorage.autonomousEndPose);
        robot.follower.update();
        robot.turret.setAngleOffsetDeg(OpModeStorage.turretEndAngleDeg);
    }

    @Override
    public void loop() {
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                robot.follower.pose().heading()
        );
        robot.follower.manual(powers);
        // Update Pedro's localization and velocity
        robot.follower.update();
        robot.updateMovingShot();
        boolean shooting = gamepad1.left_trigger > 0.3;
        //shooting code below
        //
        //
        //
        //

        if (shooting) {
            robot.shooter.on();
            if (robot.shooter.atTarget()) {
                robot.gate.gateOpen();
                robot.intake.intakeTele();
            } else {
                robot.gate.gateClosed();
                robot.intake.stopTele();
            }
        } else {
            // Trigger released
            robot.gate.gateClosed();
            robot.intake.stopTele();
            // Stop the flywheel
            robot.shooter.off();
        }
        //hood manual control
        //
        //
        //
        //

        if (gamepad1.dpad_right) {
            robot.turret.adjustTrim(-5.0);

        } else if (gamepad1.dpad_left) {
            robot.turret.adjustTrim(5.0);
        }

        if (gamepad1.startWasPressed()) {
            robot.follower.setPose(
                    new Pose(9, 9, Math.toRadians(90))
            );
        }


        //intake and ramp code below
        //
        //
        if (currentGamepad1.right_trigger > 0.3) {
            // Intake only + slow transfer (0.1)
            robot.intake.intakeTele();
        } else if (currentGamepad1.right_bumper) {
            // Reverse/unjam intake
            robot.intake.spitoutTele();
        } else if (gamepad1.a) {
            robot.ramp.rampUp();    // Move servo to UP position
        }
        else if (gamepad1.b) {
            robot.ramp.rampDown();    // Move servo to DOWN position
        }
        else {
            robot.intake.stopTele();
        }

        //Telemetry below
        //
        //
        //
        Pose p = robot.follower.pose();

        telemetry.addData("X", p.x());
        telemetry.addData("Y", p.y());
        telemetry.addData("Heading", Math.toDegrees(p.heading()));

        telemetry.addData("Shooting", shooting);
        telemetry.addData("Shooter Ready", robot.shooter.atTarget());

        telemetry.update();

        previousGamepad1.copy(gamepad1);
    }}