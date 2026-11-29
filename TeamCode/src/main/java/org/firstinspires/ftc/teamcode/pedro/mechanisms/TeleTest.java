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
        // Drive (field centric)
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                robot.follower.pose().heading()
        );
        robot.follower.manual(powers);


        if (currentGamepad1.right_trigger > 0.3) {

//            if (isFiring) {
//                robot.gate.gateOpen();
//                robot.intake.intakeTele();
//            } else {
//                robot.gate.gateClosed();
//                robot.intake.stopTele();
//            }
        } else {
            // Close gate & stop flywheel whenever shoot button is not pressed
            robot.gate.gateClosed();

            if (currentGamepad1.left_trigger > 0.3) {
                // Intake only + slow transfer (0.1)
                robot.intake.intakeTele();
            } else if (currentGamepad1.left_bumper) {
                // Reverse/unjam intake
                robot.intake.intakeTele();
            } else if (gamepad1.a) {
                robot.ramp.rampUp();
            }
            else if (gamepad1.b) {
                robot.ramp.rampUp();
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
                robot.intake.stopTele();
            }
        }





        // Hood servo control
        if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right) {
            robot.turret.adjustTrim(-5.0);
        } else if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
            robot.turret.adjustTrim(5.0);
        }

        // Relocalize
        if (gamepad1.startWasPressed()) {
            robot.follower.setPose(new Pose(9, 9, Math.toRadians(90)));
        }

        // Intake: set power directly, no Ivy needed
        if (gamepad1.left_bumper) {
            robot.intake.intakeTele();      // run intake
        } else {
            robot.intake.stopTele();      // stop intake
        }
// Toggle ramp position with A
        if (gamepad1.a && !lastA) {
            rampUp = !rampUp;

            if (rampUp) {
                robot.gate.gateOpen();
//                robot.ramp.rampUp();    // Move servo to UP position
            } else {
                robot.gate.gateClosed();
//                robot.ramp.rampDown();  // Move servo to DOWN position
            }//rampup is command builder so the commands dont doanything in teleop
        }
        if (gamepad1.rightBumperWasPressed()) {
            robot.shooter.on();
        }
        lastA = gamepad1.a;
        robot.follower.update();


        Pose p = robot.follower.pose();
        telemetry.addData("X", p.x());
        telemetry.addData("Y", p.y());
        telemetry.addData("Heading", Math.toDegrees(p.heading()));
        telemetry.update();
    }
}