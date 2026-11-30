package org.firstinspires.ftc.teamcode.pedro;



import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.teamcode.pedro.mechanisms.OwenFlywheelTuner2;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.OwenIntake;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.ServoTurret;

@Configurable
@TeleOp
public class testtunertele extends OpMode {
    Robot robot;
//    ServoTurret turret;

    // ============================================================================
    // MECHANISMS
    // ===========================================                                              `=================================

    // field
    private boolean shooterOn = false;


    private OwenFlywheelTuner2 shooter = new OwenFlywheelTuner2();
    private boolean shoot = false;
    public static double shootvel;
//    private OwenIntake intake = new OwenIntake();
//    private Servo hood;


    // ============================================================================
    // SETTINGS
    // ============================================================================

    private static final double SLOW_MODE_FACTOR = 0.4;

    // ============================================================================
    // OPMODE LIFECYCLE
    // ============================================================================

    @Override
    public void init() {
        robot = new Robot(hardwareMap, false);
        robot.follower.setPose(OpModeStorage.cornerPose);
        robot.follower.update();

//        hood = hardwareMap.get(Servo.class, "hoodservo");
        shooter.init(hardwareMap);
//        robot.turret.setAngleOffsetDeg(OpModeStorage.turretEndAngleDeg);
        robot.gate.gateOpen();
    }

    @Override
    public void start() {

    }

    @Override
    public void loop() {
//        if (gamepad1.aWasPressed()){
//            shooter.shoot(shootvel);
//        }

// in loop()
        if (gamepad1.aWasPressed()) {
            shooterOn = !shooterOn;
        }

        shooter.shoot(shooterOn ? shootvel : 0);

        // ====================================================================
        // DRIVING
        // ====================================================================
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                robot.follower.pose().heading()
        );
        robot.follower.manual(powers);

        // ====================================================================
        // INTAKE
        // ====================================================================
        if (gamepad1.rightBumperWasPressed()) {
                robot.intake.intakeTele();

        } else if (gamepad1.dpadDownWasPressed()) {
            robot.intake.intakeTeleShoot();
        } else if (gamepad1.rightBumperWasReleased() || gamepad1.dpadDownWasReleased()) {
            robot.intake.stopTele();
        }

        if (gamepad1.dpad_right) {
            robot.turret.adjustTrim(-2);

        } else if (gamepad1.dpad_left) {
            robot.turret.adjustTrim(2);
        }


        telemetry.addData("target", shootvel);
        telemetry.addData("vel", shooter.getVel());
        telemetry.addData("error", shootvel - shooter.getVel());
        telemetry.addData("poseX", robot.follower.pose().x());
        telemetry.addData("poseY", robot.follower.pose().y());
        telemetry.addData("power", shooter.getPower());
        telemetry.addData("strate line diss", distanceToGoal() );
        telemetry.update();
        robot.follower.update();
        robot.turret.update(robot.follower);


    }
    public double distanceToGoal() {
        return robot.follower.pose().distance(new Pose(60,48));
    }
    @Override
    public void stop() {}
}