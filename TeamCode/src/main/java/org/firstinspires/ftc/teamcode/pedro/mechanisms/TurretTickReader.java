package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedro.Robot;

@TeleOp(name = "Turret Tick Reader")
public class TurretTickReader extends LinearOpMode {

    @Override
    public void runOpMode() {
        Gamepad currentGamepad1 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();
        Robot robot;

        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "turret");

        // Match the direction used in ServoTurret
        turret.setDirection(DcMotorSimple.Direction.FORWARD);

        // Allow the turret to be turned by hand
        turret.setPower(0);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("TURRET ENCODER CALIBRATION");
        telemetry.addLine("Rotate the turret manually.");
        telemetry.update();
        robot = new Robot(hardwareMap, false);

        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);
        waitForStart();

        while (opModeIsActive()) {

            int currentTicks = turret.getCurrentPosition();
            if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right) {
//                hoodOffset += 0.03;
                robot.turret.adjustTrim(-3.0);

            } else if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
//                hoodOffset -= 0.03;
                robot.turret.adjustTrim(3.0);
            }

            telemetry.addData("Current Encoder Ticks", currentTicks);

            telemetry.update();

            idle();
        }

        turret.setPower(0);
    }
}