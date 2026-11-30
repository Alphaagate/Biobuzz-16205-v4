package org.firstinspires.ftc.teamcode.pedro;
//Make sure this matches your file location

import com.pedropathing.math.Pose;

public class OpModeStorage {
    public static Pose autonomousEndPose = new Pose(0, 0, 0);
    public static Pose cornerPose = new Pose(7, 7, Math.toRadians(90));

    public static double turretEndAngleDeg = 0;
}