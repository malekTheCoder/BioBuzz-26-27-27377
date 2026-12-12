package org.firstinspires.ftc.teamcode.BioBuzz.TeleOp;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.LimelightEx;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;


@Config
@Configurable
@TeleOp(name = "BioBuzz TeleOp Reloc", group = "BioBuzz")
public class bigbootyreloc extends LinearOpMode {

    public static double RED_START_X = 55.5, RED_START_Y = 8.5, RED_START_HEADING_DEGREES = 90;

    // Auto relocalize settings
    public static boolean AUTO_RELOCALIZE = true;
    public static double AUTO_RELOCALIZE_MAX_SPEED = 2.0;   // in/s, only correct when basically stopped
    public static long AUTO_RELOCALIZE_PERIOD_MS = 250;


    // Driving
    public static boolean FIELD_CENTRIC = false;
    public static double SLOW_MODE_SCALE = 0.35;
    public static double STICK_DEADBAND = 0.05;

    private Follower follower;
    private LimelightEx limelight;

    private boolean lastUp, lastDown, lastRight, lastLeft;
    private long lastAutoRelocalizeMs = 0;
    private String lastAction = "none";

    @Override
    public void runOpMode() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(
                RED_START_X,
                RED_START_Y,
                Math.toRadians(RED_START_HEADING_DEGREES)));

        limelight = new LimelightEx(hardwareMap.get(Limelight3A.class, "limelight"));
        limelight.setPipeline(LimelightEx.PIPELINE_APRILTAG); // pipeline 7

        while (opModeInInit() && !isStopRequested()) {
            follower.update();
            updateLimelight();

            telemetry.addLine("Starting at the red start pose, odometry tracks from here");
            addPoseTelemetry();
            telemetry.update();
            sleep(20);
        }

        waitForStart();
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        follower.startTeleopDrive();

        while (opModeIsActive()) {
            follower.update();
            updateLimelight();

            handleRelocalizeButtons();
            handleAutoRelocalize();
            handleToggles();
            drive();

            telemetry.addData("Drive mode", FIELD_CENTRIC ? "field-centric" : "robot-centric");
            telemetry.addData("Auto reloc", AUTO_RELOCALIZE ? "ON" : "OFF");
            telemetry.addData("Last action", lastAction);
            addPoseTelemetry();
            telemetry.update();
        }

        limelight.stop();
    }

    private void updateLimelight() {
        limelight.updateOrientation(follower.getHeading());
        limelight.update();
    }

    private void drive() {
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(-gamepad1.left_stick_x);
        double turn = deadband(-gamepad1.right_stick_x);

        if (gamepad1.right_bumper) {
            forward *= SLOW_MODE_SCALE;
            strafe *= SLOW_MODE_SCALE;
            turn *= SLOW_MODE_SCALE;
        }

        follower.setTeleOpDrive(forward, strafe, turn, !FIELD_CENTRIC);
    }

    private void handleRelocalizeButtons() {
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        if (up && !lastUp) {
            // On success this calls follower.setPose(visionPose), overwriting the odometry pose
            limelight.relocalize(follower);
            lastAction = "relocalize: " + limelight.getRelocalizeStatus();
        }

        if (down && !lastDown) {
            Pose visionPose = limelight.getPoseEstimate(follower.getHeading());
            if (visionPose != null) {
                follower.setPose(visionPose);
                lastAction = "FORCED relocalize applied";
            } else {
                lastAction = "FORCED relocalize failed: " + limelight.getDiagnosis();
            }
        }

        lastUp = up;
        lastDown = down;
    }

    private void handleAutoRelocalize() {
        if (!AUTO_RELOCALIZE) return;

        long now = System.currentTimeMillis();
        if (now - lastAutoRelocalizeMs < AUTO_RELOCALIZE_PERIOD_MS) return;
        lastAutoRelocalizeMs = now;

        // Only correct while the robot is basically stationary so camera latency doesn't skew the pose
        if (follower.getVelocity().getMagnitude() > AUTO_RELOCALIZE_MAX_SPEED) return;

        if (limelight.relocalize(follower)) {
            lastAction = "auto relocalize applied";
        }
    }

    private void handleToggles() {
        boolean right = gamepad1.dpad_right;
        boolean left = gamepad1.dpad_left;

        if (right && !lastRight) AUTO_RELOCALIZE = !AUTO_RELOCALIZE;
        if (left && !lastLeft) FIELD_CENTRIC = !FIELD_CENTRIC;

        lastRight = right;
        lastLeft = left;
    }

    private void addPoseTelemetry() {
        Pose pose = follower.getPose();
        telemetry.addData("Odometry pose", "x=%.1f y=%.1f h=%.1f deg",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));

        LLResult r = limelight != null ? limelight.getResult() : null;
        if (r != null) {
            telemetry.addData("LL valid", r.isValid());
            telemetry.addData("LL pipeline", r.getPipelineIndex());
            telemetry.addData("LL tags seen", limelight.getTagsSeen());
            telemetry.addData("LL tags used for pose", r.getBotposeTagCount());
            telemetry.addData("LL staleness ms", r.getStaleness());
        } else {
            telemetry.addData("LL result", "null");
        }
        if (limelight != null) {
            telemetry.addData("LL diagnosis", limelight.getDiagnosis());
            telemetry.addData("Reloc status", limelight.getRelocalizeStatus());
        }
    }

    private double deadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0 : v;
    }
}