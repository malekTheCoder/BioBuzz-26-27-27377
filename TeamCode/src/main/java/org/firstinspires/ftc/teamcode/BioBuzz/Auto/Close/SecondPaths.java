package org.firstinspires.ftc.teamcode.BioBuzz.Auto.Close;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

public class SecondPaths {
    private final Follower f;

    public PathChain preload;

    public PathChain intake;

    public PathChain shoot2;


    public static Pose P_START_2 = new Pose(62.0, 133.0);

    // Path 1 (shoot preload)
    public static Pose P_SHOOT_2 = new Pose(62.0, 118.0);
    public static double H_270_2 = Math.toRadians(270);


    public SecondPaths(Follower follower) {
        f = follower;
    }

    public Pose rotatePose(Pose pose) {
        return new Pose(144 - pose.getX(), 144 - pose.getY());
    }

    public double rotateAngleRad(double angle) {
        return angle + Math.PI;
    }

    // poses above are drawn for RED (start bottom left)
    public static boolean isPathRed = true;

    public void mirrorAll() {
        P_START_2 = rotatePose(P_START_2);

        P_SHOOT_2 = rotatePose(P_SHOOT_2);

        H_270_2 = rotateAngleRad(H_270_2);
    }

    // start pose + heading for follower.setPose()
    public static Pose getStartPose() {
        return new Pose(P_START_2.getX(), P_START_2.getY(), H_270_2);
    }

    public void autoNewPaths() {
        preload = f.pathBuilder()
                .addPath(new BezierLine(P_START_2, P_SHOOT_2))
                .setConstantHeadingInterpolation(H_270_2)
                .build();
    }
}
