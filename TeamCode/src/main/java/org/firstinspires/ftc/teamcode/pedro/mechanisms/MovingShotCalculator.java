package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

/**
 * Shoot-on-the-move solver, driven by the team's outtake calibration log.
 *
 * <p>Units: inches, inches/second, radians. Flywheel speed is in Shooter's units, i.e. the
 * number DcMotorEx.getVelocity() reports (ticks/s).</p>
 *
 * <p>How it works:
 * <ol>
 *   <li><b>Standstill shot</b>: the calibration table (distance -> flywheel speed, hood position)
 *       is looked up by distance to the goal.</li>
 *   <li><b>Moving shot</b>: the ball keeps the robot's velocity while it flies, so we aim at a
 *       "virtual goal" = real goal minus (robot velocity x flight time). The turret aims at the
 *       virtual goal, and flywheel speed + hood come from the table at the virtual-goal distance.
 *       Flight time depends on distance, so it is solved by a few quick iterations.</li>
 * </ol>
 * At standstill the virtual goal is the real goal, so the table is reproduced exactly.
 * Driving toward the goal shortens the virtual distance (less rpm), driving away lengthens it.</p>
 *
 * <p>Pedro's {@link Follower#velocity()} is world-frame, so no heading rotation is needed.</p>
 */
public class MovingShotCalculator {
    // ----- Target -----
    // Field X/Y of the goal live in ServoTurret.GOAL_X / GOAL_Y (usually 60, 48).
    // Height / entry angle are only used to estimate ball flight time and for extrapolating
    // past the ends of the calibration table.
    public static double TARGET_HEIGHT_IN = 59.0;
    public static double SHOOTER_EXIT_HEIGHT_IN = 13.0;
    //TODO: SHOOTER_EXIT_HEIGHT_IN is a placeholder. Measure the real exit height from the floor.
    public static double TARGET_ENTRY_ANGLE_DEGREES = -45.0;
    public static double GRAVITY_IN_PER_SEC_SQUARED = 386.09;

    // ----- Calibration table (from the outtake calibration log) -----
    // Distance = turret pivot to goal. Rows are the averages of the logged shots at each spot.
    // The 46.78 / 48.13 rpm values are pooled (1540 vs 1520 was within shot-to-shot noise) so the
    // speed never dips as distance grows.
    // TO EXTEND: add a row to ALL THREE arrays, keeping distances in ascending order.
    public static final double[] CAL_DIST_IN = {22.34, 39.44, 46.78, 48.13, 63.40};
    public static final double[] CAL_RPM     = {1388,  1500,  1525,  1525,  1570};
    public static final double[] CAL_HOOD    = {0.32,  0.35,  0.38,  0.42,  0.60};

    // ----- Moving-shot tuning -----
    /**
     * 1.0 = full velocity lead. 0.0 = turns the lead off completely (static shot).
     * Tune while strafing past the goal: shots landing behind the goal -> raise it, ahead -> lower it.
     */
    public static double LEAD_GAIN = 1.0;

    /** Extra seconds between "decided to shoot" and the ball leaving (feed delay). Tune on the field. */
    public static double LATENCY_SEC = 0.0;

    /** Passes of the flight-time / virtual-goal solve. 3-4 is plenty. */
    public static int LEAD_ITERATIONS = 4;

    // Reject degenerate or physically impossible solutions instead of commanding a bad shot.
    public static double MIN_DISTANCE_IN = 6.0;
    public static double MIN_RPM = 0.0;
    // kV = 0.00048 and kS = 0.036 -> full power is about 2000. Stay under that so P still has headroom.
    public static double MAX_RPM = 1950.0;

    /** Set false only when a fixed/manual shooter target is wanted for a test. */
    public static boolean APPLY_SHOOTER_SPEED = true;

    private final Shooter shooter;
    private final ServoTurret turret;
    private ShotSolution solution = ShotSolution.invalid();

    public MovingShotCalculator(Shooter shooter, ServoTurret turret) {
        this.shooter = shooter;
        this.turret = turret;
    }

    /**
     * Calculates and applies the latest solution. Call this after follower.update() every loop.
     * The hood position is NOT written here; read getSolution().hoodPosition and send it to the hood.
     */
    public void update(Follower follower) {
        Pose pose = follower.pose();
        Velocity velocity = follower.velocity();
        solution = calculate(pose, velocity);

        if (!solution.valid) {
            return;
        }

        turret.aimAtFieldAngle(pose, solution.turretFieldAngle, solution.distanceToGoal);
        if (APPLY_SHOOTER_SPEED) {
            shooter.setTargetRpm(solution.flywheelRpm);
        }
    }

    // --------------------------------------------------
    // Calibration lookups
    // --------------------------------------------------

    /**
     * Standstill flywheel speed for a distance to the goal.
     * Inside the table: straight-line interpolation between logged points.
     * Outside the table: the last logged speed scaled by the physics launch-speed ratio
     * (the physics shape matches the logged data to within about 3%).
     */
    public static double rpmForDistance(double distanceInches) {
        int last = CAL_DIST_IN.length - 1;

        if (distanceInches <= CAL_DIST_IN[0]) {
            return extrapolateRpm(0, distanceInches);
        }
        if (distanceInches >= CAL_DIST_IN[last]) {
            return extrapolateRpm(last, distanceInches);
        }
        return interpolate(CAL_DIST_IN, CAL_RPM, distanceInches);
    }

    /** Hood servo position for a distance. Holds the end values outside the table. */
    public static double hoodForDistance(double distanceInches) {
        int last = CAL_DIST_IN.length - 1;

        if (distanceInches <= CAL_DIST_IN[0]) {
            return CAL_HOOD[0];
        }
        if (distanceInches >= CAL_DIST_IN[last]) {
            return CAL_HOOD[last];
        }
        return interpolate(CAL_DIST_IN, CAL_HOOD, distanceInches);
    }

    public static boolean isInsideCalibratedRange(double distanceInches) {
        return distanceInches >= CAL_DIST_IN[0]
                && distanceInches <= CAL_DIST_IN[CAL_DIST_IN.length - 1];
    }

    private static double extrapolateRpm(int anchor, double distanceInches) {
        Ballistics at = ballistics(distanceInches);
        Ballistics anchorShot = ballistics(CAL_DIST_IN[anchor]);
        if (!at.valid || !anchorShot.valid) {
            return CAL_RPM[anchor];
        }
        return CAL_RPM[anchor] * at.speed / anchorShot.speed;
    }

    private static double interpolate(double[] xs, double[] ys, double x) {
        for (int i = 1; i < xs.length; i++) {
            if (x <= xs[i]) {
                double fraction = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
                return ys[i - 1] + fraction * (ys[i] - ys[i - 1]);
            }
        }
        return ys[ys.length - 1];
    }

    // --------------------------------------------------
    // Solver
    // --------------------------------------------------

    /**
     * Solves the shot without writing hardware. Public so it can be plotted or unit-tested.
     */
    public ShotSolution calculate(Pose robotPose, Velocity robotVelocity) {
        double turretX = turret.getTurretX(robotPose);
        double turretY = turret.getTurretY(robotPose);
        double deltaX = ServoTurret.GOAL_X - turretX;
        double deltaY = ServoTurret.GOAL_Y - turretY;
        double distance = Math.hypot(deltaX, deltaY);

        if (distance < MIN_DISTANCE_IN || !isFinite(distance)) {
            return ShotSolution.invalid();
        }

        // Velocity of the turret pivot, including the small tangential part from the chassis spinning.
        double offsetX = turretX - robotPose.x();
        double offsetY = turretY - robotPose.y();
        double turretVelocityX = robotVelocity.vx - robotVelocity.omega * offsetY;
        double turretVelocityY = robotVelocity.vy + robotVelocity.omega * offsetX;

        // Start from the standstill shot, then repeatedly move the aim point back by
        // (velocity x flight time) and re-solve flight time for the new distance.
        Ballistics ballistics = ballistics(distance);
        if (!ballistics.valid) {
            return ShotSolution.invalid();
        }

        double aimX = deltaX;
        double aimY = deltaY;
        double effectiveDistance = distance;

        for (int i = 0; i < LEAD_ITERATIONS; i++) {
            double leadTime = LEAD_GAIN * (ballistics.time + LATENCY_SEC);
            aimX = deltaX - turretVelocityX * leadTime;
            aimY = deltaY - turretVelocityY * leadTime;
            effectiveDistance = Math.hypot(aimX, aimY);

            if (effectiveDistance < MIN_DISTANCE_IN || !isFinite(effectiveDistance)) {
                return ShotSolution.invalid();
            }

            ballistics = ballistics(effectiveDistance);
            if (!ballistics.valid) {
                return ShotSolution.invalid();
            }
        }

        double turretFieldAngle = Math.atan2(aimY, aimX);
        double flywheelRpm = clamp(rpmForDistance(effectiveDistance), MIN_RPM, MAX_RPM);
        double hoodPosition = hoodForDistance(effectiveDistance);

        if (!isFinite(flywheelRpm) || !isFinite(hoodPosition) || !isFinite(turretFieldAngle)) {
            return ShotSolution.invalid();
        }

        return new ShotSolution(true, distance, effectiveDistance, ballistics.time,
                ballistics.speed, ballistics.angle, turretFieldAngle, flywheelRpm, hoodPosition,
                !isInsideCalibratedRange(effectiveDistance),
                turretVelocityX, turretVelocityY);
    }

    public ShotSolution getSolution() {
        return solution;
    }

    // --------------------------------------------------
    // Physics (no drag): launch speed / pitch / flight time for a shot that enters the
    // goal at TARGET_ENTRY_ANGLE_DEGREES.
    //   tan(alpha) = 2 * height / d - tan(beta)
    // --------------------------------------------------

    private static class Ballistics {
        final boolean valid;
        final double speed;
        final double angle;
        final double time;

        Ballistics(boolean valid, double speed, double angle, double time) {
            this.valid = valid;
            this.speed = speed;
            this.angle = angle;
            this.time = time;
        }
    }

    private static Ballistics ballistics(double distance) {
        double height = TARGET_HEIGHT_IN - SHOOTER_EXIT_HEIGHT_IN;
        double entryAngle = Math.toRadians(TARGET_ENTRY_ANGLE_DEGREES);
        double launchAngle = Math.atan(2.0 * height / distance - Math.tan(entryAngle));
        double cosLaunch = Math.cos(launchAngle);
        double denominator = cosLaunch * cosLaunch
                * (Math.tan(launchAngle) - Math.tan(entryAngle));

        if (!(denominator > 1e-6) || !isFinite(denominator)) {
            return new Ballistics(false, 0, 0, 0);
        }

        double speed = Math.sqrt(GRAVITY_IN_PER_SEC_SQUARED * distance / denominator);
        double time = distance / (speed * cosLaunch);

        if (!isFinite(speed) || !isFinite(time)) {
            return new Ballistics(false, 0, 0, 0);
        }
        return new Ballistics(true, speed, launchAngle, time);
    }

    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    public static class ShotSolution {
        public final boolean valid;
        /** Real distance from the turret pivot to the goal. */
        public final double distanceToGoal;
        /** Distance to the virtual (lead-adjusted) goal. This is what the table is looked up with. */
        public final double effectiveDistance;
        public final double flightTime;
        /** Physics launch speed at the effective distance (for telemetry only). */
        public final double compensatedLaunchSpeed;
        /** Physics launch pitch in radians at the effective distance (for telemetry only). */
        public final double hoodAngle;
        public final double turretFieldAngle;
        public final double flywheelRpm;
        /** Hood servo position from the calibration table. Send this to the hood. */
        public final double hoodPosition;
        /** True when the effective distance is outside the logged table (untested territory). */
        public final boolean extrapolated;
        public final double turretVelocityX;
        public final double turretVelocityY;

        private ShotSolution(boolean valid, double distanceToGoal, double effectiveDistance,
                             double flightTime, double compensatedLaunchSpeed, double hoodAngle,
                             double turretFieldAngle, double flywheelRpm, double hoodPosition,
                             boolean extrapolated,
                             double turretVelocityX, double turretVelocityY) {
            this.valid = valid;
            this.distanceToGoal = distanceToGoal;
            this.effectiveDistance = effectiveDistance;
            this.flightTime = flightTime;
            this.compensatedLaunchSpeed = compensatedLaunchSpeed;
            this.hoodAngle = hoodAngle;
            this.turretFieldAngle = turretFieldAngle;
            this.flywheelRpm = flywheelRpm;
            this.hoodPosition = hoodPosition;
            this.extrapolated = extrapolated;
            this.turretVelocityX = turretVelocityX;
            this.turretVelocityY = turretVelocityY;
        }

        private static ShotSolution invalid() {
            return new ShotSolution(false, 0, 0, 0, 0, 0, 0, 0, 0, false, 0, 0);
        }
    }
}