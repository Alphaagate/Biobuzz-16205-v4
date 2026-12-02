package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

//import com.pedropathing.robot.follower.Follower;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.math.Pose;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;

import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import static com.pedropathing.ivy.commands.Commands.waitUntil;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.ServoTurret;

@Autonomous

public class TwoTipAuto extends LinearOpMode {

    Robot robot;
    protected Command updateShooter;
    private Command auto;
    private DcMotorEx outtake, outtake2, intake;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    //    private final PoseFactory p = PoseFactory.degrees().mirrorX(70.75);
//TODO: red and blue side switch, test which one is for red side and determine if you want to use control pad or make a separate opmode

    private final Pose startPose = poseFactory.of(39, 6, 180);
    private final Pose pickupCornerPose = poseFactory.of(9, 6, 180);
    private final Pose shootCornerStartPose = poseFactory.of(9, 6, 180);
    private final Pose shootCornerPose = poseFactory.of(48, 119, 180);
    private final Pose shootCornerControl1Pose = poseFactory.of(21.5705, 24.1002, 0);
    private final Pose shootCornerControl2Pose = poseFactory.of(27.243, 100.5914, 0);
    private final Pose intakeFlowerPose = poseFactory.of(12, 48, 180);
    private final Pose intakeFlowerControl1Pose = poseFactory.of(23.4129, 106.9907, 0);
    private final Pose intakeFlowerControl2Pose = poseFactory.of(37.8885, 45.2052, 0);
    private final Pose intakeFlowerControl3Pose = poseFactory.of(37.7667, 44.8498, 0);
    private final Pose shootFarStartPose = poseFactory.of(12, 48, 180);
    private final Pose shootFarPose = poseFactory.of(48, 119, 90);
    private final Pose shootFarControl1Pose = poseFactory.of(31.5437, 51.0714, 0);
    private final Pose shootFarControl2Pose = poseFactory.of(6.6204, 111.3712, 0);
    private final Pose shootFarControl3Pose = poseFactory.of(50.3263, 95.8882, 0);
    private final Pose shootFarFlowerPose = poseFactory.of(46, 126.5, 90);
    private final Pose parkPose = poseFactory.of(8.6721, 123, 90);




    //    private Follower robot.follower;
    private Limelight3A limelight;
    // Limelight ball tracking settings
    private static final double TURN_KP = 0.035;
    private static final double MAX_TURN = 0.45;

    private static final double MAX_FORWARD = 0.35;
    private static final double TX_DEADBAND = 1.5;

    private static final double STOP_AREA = 1.0;
    private static final double AREA_KP = 0.40;

    // Stop trying after this many seconds.
    private static final double VISION_TIMEOUT_SECONDS = 3.5;

    private final ElapsedTime visionTimer = new ElapsedTime();

    private boolean visionFoundCloseBall = false;
    private double visionArea = 0.0;
    public double vel;

    protected Path pickupCorner;
    protected Path shootCorner;
    protected Path intakeFlower;
    protected Path shootFar;
    protected Path shootFarFlower;
    protected Path park;


    private void generatePaths() {
//        shootPreloads = line(startPose, pickupCornerStartPose)
//                .linear(startPose, pickupCornerStartPose);

        pickupCorner = line(startPose, pickupCornerPose).constant(pickupCornerPose).with(Constants.foresightConfig.maxPathSpeed.at(0.2));

        shootCorner = curve(shootCornerStartPose, shootCornerControl1Pose, shootCornerControl2Pose, shootCornerPose).linear(shootCornerStartPose, shootCornerPose);

        intakeFlower = curve(shootCornerPose, intakeFlowerControl1Pose, intakeFlowerControl2Pose, intakeFlowerControl3Pose, intakeFlowerPose).constant(intakeFlowerPose);

        shootFar = curve(shootFarStartPose, shootFarControl1Pose, shootFarControl2Pose, shootFarControl3Pose, shootFarPose).linear(shootFarStartPose, shootFarPose);

        shootFarFlower = line(shootFarPose, shootFarFlowerPose).constant(shootFarFlowerPose);

        park = line(shootFarFlowerPose, parkPose).constant(parkPose);//.with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    private Command followWithActionAtDistance(
            Path path,
            double distanceInches,
            Command action
    ) {
        // Make sure the path is long enough.
        if (distanceInches < 0 || distanceInches >= path.curve.length()) {
            throw new IllegalArgumentException(
                    "Trigger distance must be non-negative and less than path length."
            );
        }

        return parallel(
                // Follow the path normally.
                follow(robot.follower, path),

                // Wait until the specified distance has been traveled.
                sequential(
                        waitUntil(() ->
                                robot.follower.following()
                                        && robot.follower.currentCurve() != null
                                        && robot.follower.currentCurve().length()
                                        - robot.follower.remainingDistance()
                                        >= distanceInches
                        ),

                        // Execute the action at the distance marker.
                        action
                )
        );
    }

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, true);
        Scheduler.reset();
        robot.follower.setPose(startPose);

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );
        limelight.setPollRateHz(100);
        // Pollen pipeline
        limelight.pipelineSwitch(0);
        limelight.start();
        robot.ramp.rampUp();
        generatePaths();
        auto = sequential(
                robot.gateopen(),
                robot.rampup(),
                Commands.instant(
                        robot.shooter::enableMovingShotTarget
                ),
                robot.shoot(),
                robot.shootOff(),
                Commands.instant(
                        robot.shooter::idleSpin
                ),
                parallel(
                        // race(waitMs(2000), follow(robot.follower, pickupCorner)),
                        follow(robot.follower, pickupCorner),
                        robot.intake()
                ),
                waitMs(500),
                robot.stopIntake(),
                follow(robot.follower, shootCorner),
                Commands.instant(
                        robot.shooter::enableMovingShotTarget
                ),
                robot.shoot(),
                robot.shootOff(),
                Commands.instant(
                        robot.shooter::idleSpin
                ),
                parallel(
                        robot.stopIntake(),
                        robot.rampdown()
                ),

                sequential(
                        follow(robot.follower, intakeFlower),
                        robot.intake(),
                        waitMs(1000.0)
                        ),
                robot.stopIntake(),
                parallel(
                        follow(robot.follower, shootFar)
                ),
                Commands.instant(
                        robot.shooter::enableMovingShotTarget
                ),
                robot.shoot(),
                waitMs(1000.0),
                robot.shootOff(),
                Commands.instant(
                        robot.shooter::idleSpin
                ),
                parallel(follow(robot.follower, shootFarFlower), robot.intake()),
                waitMs(500.0),

                Commands.instant(
                        robot.shooter::enableMovingShotTarget
                ),
                robot.shoot(),
                waitMs(1000.0),
                robot.shootOff(),
                follow(robot.follower, park));


        telemetry.addLine("Initialized - Ready!");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        robot.shooter.idleSpin();
        schedule(auto);
        while (opModeIsActive()) {
            robot.follower.update();

            if (robot.follower.pose().y() >= 70.0) {
                ServoTurret.GOAL_X = 60.0;
                ServoTurret.GOAL_Y = 92.0;
            } else {
                ServoTurret.GOAL_X = 60.0;
                ServoTurret.GOAL_Y = 48.0;
            }
// Calculates moving-shot compensation,
// commands turret angle, and updates flywheel power.
            robot.updateMovingShot();

// Run Ivy scheduler
            Scheduler.execute();

// Update hood
            robot.updateHoodAim();

            telemetry.addData("Robot X", robot.follower.pose().x());
            telemetry.addData("Robot Y", robot.follower.pose().y());

            telemetry.addData("Robot Heading",
                    Math.toDegrees(robot.follower.pose().heading()));

            telemetry.addData("Turret Current Angle",
                    robot.turret.getTurretAngleDegrees());

            telemetry.addData("Turret Target Angle",
                    robot.turret.getTargetAngleDegrees());

            telemetry.addData("Turret Current Ticks",
                    robot.turret.getCurrentTicks());
            telemetry.addData("Turret Target Ticks",
                    robot.turret.getTargetTicks());

            telemetry.addData("Turret At Target",
                    robot.turret.atTarget());

            telemetry.addData(
                    "Hood Launch Angle",
                    robot.hood.getCommandedAngle()
            );

            telemetry.addData(
                    "Hood Servo Position",
                    robot.hood.getServoPosition()
            );
//            LLResult result = limelight.getLatestResult();
            telemetry.addData("Shooter target", robot.shooter.getTarget());
            telemetry.addData("Shooter vel", robot.shooter.getVelocity());
            telemetry.addData("At target", robot.shooter.atTarget());
            telemetry.addData("Shot valid", robot.movingShot.getSolution().valid);
            telemetry.addData("Flight time", robot.movingShot.getSolution().flightTime);
            telemetry.addData(
                    "Follower Busy",
                    robot.follower.isBusy()
            );

            telemetry.addData(
                    "X",
                    robot.follower.pose().x()
            );

            telemetry.addData(
                    "Y",
                    robot.follower.pose().y()
            );

            telemetry.addData(
                    "Heading (deg)",
                    Math.toDegrees(robot.follower.pose().heading())
            );


            // Only added to let you verify that the Limelight is actually returning data.
//            if (result != null && result.isValid()) {
//                telemetry.addData(
//                        "Limelight",
//                        "Valid"
//                );
//
//                telemetry.addData(
//                        "Pollen blobs",
//                        result.getColorResults().size()
//                );
//            } else {
//                telemetry.addData(
//                        "Limelight",
//                        "No valid result"
//                );
//            }

            telemetry.update();
        }
        robot.shootOff();
        robot.stopIntake();
        OpModeStorage.autonomousEndPose = robot.follower.pose();
        OpModeStorage.turretEndAngleDeg = robot.turret.getTurretAngleDegrees();
    }







}
