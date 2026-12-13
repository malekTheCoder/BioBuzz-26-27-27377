package org.firstinspires.ftc.teamcode.BioBuzz.Auto.Close;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;

public class AuraPaths {

    private final Follower f;

    public PathChain preload;
    public PathChain park;

    public PathChain leave;

    public PathChain intake;
    public PathChain fakeIntake;

    public PathChain tempLeave;
    public PathChain shoot2;

    public PathChain intake3;
    public PathChain shoot3;


    // =============================
    // POSES (ALL CENTRALIZED)
    // =============================

    public static Pose P_START = new Pose(55.2, 9); // 9" = half an 18" robot, so it starts flush with the wall
    public static Pose P_MOVE = new Pose(55.2, 18); // 9" = half an 18" robot, so it starts flush with the wall

    public static Pose P_RSTART = new Pose(134, 8.5); // 9" = half an 18" robot, so it starts flush with the wall
    public static Pose P_RMOVE = new Pose(134, 30); // 9" = half an 18" robot, so it starts flush with the wall

    // Path 1 (shoot preload)


    // Path 2
    public static Pose CP_INTAKE = new Pose (35, 50.5);
    // Path 3
    public static Pose P_INTAKE = new Pose(11.0, 11.0); // front stops 3" from the edge (was 0"), still reaches all 4 balls

    public static Pose CP_SHOOT2 = new Pose (16, 78);

    // Path 4
    public static Pose P_SHOOT2 = new Pose(55, 138); // keeps path 4 clear of the side flower and the hives

    public static Pose CP_Park = new Pose(54, 86.4);

    public static Pose P_PARK = new Pose(4.5, 105.7);

    public static Pose CP_INTAKE2 = new Pose(53,105);
    public static Pose P_INTAKE2 = new Pose(17, 138);

    public static double H_90 = Math.toRadians(90);
    public static double H_91 = Math.toRadians(91);


    public static double H_180 = Math.toRadians(180);

    public static double H_185 = Math.toRadians(185);

    public static double H_270 = Math.toRadians(270);
    public static double H_271 = Math.toRadians(271);

    public static double H_275 = Math.toRadians(285);

    public AuraPaths(Follower follower) {
        f = follower;
    }

    // This field is the same after a half-turn (red starts bottom left, blue starts top right),
    // so the other alliance is a 180Â° rotation around the field center, not a left/right flip
    public Pose rotatePose(Pose pose) {
        return new Pose(144 - pose.getX(), 144 - pose.getY());
    }

    public double rotateAngleRad(double angle) {
        return angle + Math.PI;
    }

    // poses above are drawn for RED (start bottom left)
    public static boolean isPathRed = true;

    public void mirrorAll() {
        P_START = rotatePose(P_START);


        P_RSTART = rotatePose(P_RSTART);
        P_RMOVE = rotatePose(P_RMOVE);

        CP_INTAKE = rotatePose(CP_INTAKE);

        P_INTAKE = rotatePose(P_INTAKE);

        P_MOVE = rotatePose(P_MOVE);
        CP_SHOOT2 = rotatePose(CP_SHOOT2);

        P_SHOOT2 = rotatePose(P_SHOOT2);

        P_PARK = rotatePose(P_PARK);

        CP_Park = rotatePose(CP_Park);

        P_INTAKE2 = rotatePose(P_INTAKE2);


        H_90 = rotateAngleRad(H_90);
        H_91 = rotateAngleRad(H_91);
        H_180 = rotateAngleRad(H_180);
        H_185 = rotateAngleRad(H_185);

        H_275 =rotateAngleRad(H_275);
        H_270 = rotateAngleRad(H_270);
        H_271 = rotateAngleRad(H_271);


    }

    // start pose + heading for follower.setPose()
    public static Pose getStartPose() {
        return new Pose(P_START.getX(), P_START.getY(), H_90);
    }


    // =============================
    // BUILD ALL PATHS
    // =============================

    public void autoNewPaths() {

        tempLeave = f.pathBuilder()
                .addPath(new BezierLine(P_RSTART, P_RMOVE))
                .setLinearHeadingInterpolation(H_270, H_271)
                .build();        // ---------- Path 1 (shoot preload) ----------
        // ---------- Path 2 ----------
        leave = f.pathBuilder()
                .addPath(new BezierLine(P_START, P_MOVE))
                .setLinearHeadingInterpolation(H_90, H_91)
                .build();
        intake = f.pathBuilder()
                .addPath(new BezierCurve(P_START, CP_INTAKE, P_INTAKE))
                .setLinearHeadingInterpolation(H_90, H_270)
                .build();

        // ---------- Path 3 ----------
        shoot2 = f.pathBuilder()
                .addPath(new BezierCurve(P_INTAKE, CP_SHOOT2, P_SHOOT2))
                .setLinearHeadingInterpolation(H_270, H_275)
                .build();

        park = f.pathBuilder()
                .addPath(new BezierCurve(P_SHOOT2, CP_Park, P_PARK))
                .setLinearHeadingInterpolation(H_275, H_180)
                .build();
        intake3 = f.pathBuilder()
                .addPath(new BezierLine(P_SHOOT2, P_INTAKE2))
                .setLinearHeadingInterpolation(H_275, H_185)
                .build();
        shoot3 = f.pathBuilder()
                .addPath(new BezierCurve(P_INTAKE2, CP_INTAKE2, P_SHOOT2))
                .setLinearHeadingInterpolation(H_185, H_275)
                .build();
    }
}