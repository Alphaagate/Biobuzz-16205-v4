package org.firstinspires.ftc.teamcode.pedro;

import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;


@TeleOp
//@Disabled
public class PIDFflywheel extends OpMode {
    private PIDController controller;
    public static double p = 0, i = 0, d = 0;
    public static double f = 0;
    public static int target = 0;

    private DcMotorEx flywheel1, flywheel2;

    @Override
    public void init() {
        controller = new PIDController(p, i, d);
        flywheel1 = hardwareMap.get(DcMotorEx.class, "o1");
        flywheel2 = hardwareMap.get(DcMotorEx.class, "o2");
    }

    @Override
    public void loop(){
        controller.setPID(p, i, d);
        double flywheelVelo = flywheel1.getVelocity();
        double pid = controller.calculate(flywheelVelo, target);
        double feedforward = f * flywheelVelo;
        double power = pid + feedforward;
        flywheel1.setPower(power);
        flywheel2.setPower(power);
    }
}