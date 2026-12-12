package org.firstinspires.ftc.teamcode.BioBuzz.Subsystems;

import static org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common.telemetry;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.Collections;
import java.util.List;

@Config
@Configurable
public class LimelightEx {

    public static long STALENESS_TIME = 300;
    public static double HEADING_OFFSET = 270.0;
    public static double MAX_RELOCALIZE_JUMP_INCHES = 24.0;

    // How often to resend a pipeline switch while the camera is on the wrong pipeline
    public static long PIPELINE_RESEND_MS = 250;

    // Pipeline numbers (must match the Limelight web UI)
    public static int PIPELINE_APRILTAG = 7;
    public static int PIPELINE_POLLEN = 3;
    public static int PIPELINE_NECTAR_BLUE = 4;
    public static int PIPELINE_NECTAR_RED = 5;

    private static final double INCHES_PER_METER = 39.3701;
    private static final double FIELD_CENTER_INCHES = 72.0;

    private final Limelight3A limelight;
    private LLResult result;
    private Pose latestPose;
    private int currentPipeline = -1;   // last pipeline we sent
    private int desiredPipeline = -1;   // pipeline we want the camera on
    private long lastSwitchMs = 0;
    private boolean lastSwitchReturned = false;
    private String relocalizeStatus = "not requested";

    public LimelightEx(Limelight3A limelight) {
        this.limelight = limelight;
        limelight.start();                    // start first, then switch
        setPipeline(PIPELINE_APRILTAG);
    }

    /**
     * Reads the newest result. If the camera is not on the pipeline we asked for,
     * the switch is resent (throttled) until it actually changes.
     */
    public LLResult update() {
        result = limelight.getLatestResult();
        enforcePipeline();
        return result;
    }

    /** Resends the pipeline switch if the camera reports a different pipeline than we want. */
    private void enforcePipeline() {
        if (desiredPipeline < 0) return;
        boolean wrong = result == null || result.getPipelineIndex() != desiredPipeline;
        if (!wrong) return;

        long now = System.currentTimeMillis();
        if (now - lastSwitchMs < PIPELINE_RESEND_MS) return;
        sendSwitch(desiredPipeline);
    }

    private void sendSwitch(int index) {
        lastSwitchReturned = limelight.pipelineSwitch(index);
        currentPipeline = index;
        lastSwitchMs = System.currentTimeMillis();
    }

    /**
     * Feed the robot heading (radians, Pedro frame) to the Limelight. Call this every loop,
     * BEFORE update(), so MegaTag2 always has a fresh heading.
     */
    public void updateOrientation(double robotHeading) {
        if (!Double.isFinite(robotHeading)) return;
        limelight.updateRobotOrientation(Math.toDegrees(robotHeading) - HEADING_OFFSET);
    }

    public LLResult getResult() {
        return result;
    }

    public List<LLResultTypes.ColorResult> getColorResult() {
        return result != null && result.isValid()
                ? result.getColorResults()
                : Collections.emptyList();
    }

    public List<LLResultTypes.DetectorResult> getDetectorResult() {
        return result != null && result.isValid()
                ? result.getDetectorResults()
                : Collections.emptyList();
    }

    /**
     * Sets the pipeline we want. Sends the switch right away if it's a new request, and
     * update() keeps resending it until the camera really reports this pipeline.
     */
    public void setPipeline(int index) {
        desiredPipeline = index;
        if (index != currentPipeline) {
            sendSwitch(index);
        }
    }

    /** True only when the camera itself reports being on the pipeline we asked for. */
    public boolean isOnDesiredPipeline() {
        return result != null && result.getPipelineIndex() == desiredPipeline;
    }

    /**
     * Returns the biggest (closest) ball from the given pipeline, or null.
     * Ignores results still coming from the previous pipeline right after a switch.
     */
    public LLResultTypes.ColorResult getBestBall(int pipelineIndex) {
        if (result == null || !result.isValid()
                || result.getStaleness() >= STALENESS_TIME
                || result.getPipelineIndex() != pipelineIndex) {
            return null;
        }
        LLResultTypes.ColorResult best = null;
        for (LLResultTypes.ColorResult c : result.getColorResults()) {
            if (!Double.isFinite(c.getTargetXDegrees()) || !Double.isFinite(c.getTargetArea())
                    || c.getTargetArea() <= 0) continue;
            if (best == null || c.getTargetArea() > best.getTargetArea()) best = c;
        }
        return best;
    }

    public int getBallCount() {
        return getColorResult().size();
    }

    /** Number of AprilTags the camera is actually detecting right now (from the last update()). */
    public int getTagsSeen() {
        if (result == null || !result.isValid()) return 0;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        return tags == null ? 0 : tags.size();
    }

    /**
     * Plain-English reason why there is (or isn't) a usable AprilTag pose, based on the
     * last update(). Does not change anything, safe to call for telemetry every loop.
     */
    public String getDiagnosis() {
        if (result == null) {
            return "result is null - no data from camera (power/USB? did update() run?)";
        }
        int pipe = result.getPipelineIndex();
        if (pipe != PIPELINE_APRILTAG) {
            return "camera on pipeline " + pipe + ", expected " + PIPELINE_APRILTAG
                    + " (last switch to " + currentPipeline + " returned " + lastSwitchReturned
                    + ", resending every " + PIPELINE_RESEND_MS + " ms - check pipeline "
                    + PIPELINE_APRILTAG + " exists and is saved in the web UI)";
        }
        if (!result.isValid()) {
            return "result NOT valid - pipeline " + pipe + " sees no tags (check pipeline type/exposure in web UI)";
        }
        long stale = result.getStaleness();
        if (stale >= STALENESS_TIME) {
            return "stale: " + stale + " ms (limit " + STALENESS_TIME + ")";
        }
        int seen = getTagsSeen();
        if (result.getBotposeTagCount() == 0) {
            return "valid, tags seen=" + seen + " but botpose tag count is 0 (check field map / tag size in web UI)";
        }
        if (result.getBotpose_MT2() == null) {
            return "tags used=" + result.getBotposeTagCount() + " but MT2 pose is null (heading not being fed?)";
        }
        return "OK - tags used=" + result.getBotposeTagCount();
    }

    /**
     * Gets a fresh MegaTag2 position in Pedro field coordinates.
     * Heading stays from Pedro/odometry because MegaTag2 uses that heading as an input.
     */
    public Pose getPoseEstimate(double robotHeading) {
        if (!Double.isFinite(robotHeading)) {
            latestPose = null;
            return null;
        }
        updateOrientation(robotHeading);
        result = limelight.getLatestResult();

        if (result == null
                || !result.isValid()
                || result.getPipelineIndex() != PIPELINE_APRILTAG
                || result.getStaleness() >= STALENESS_TIME
                || result.getBotposeTagCount() == 0) {
            latestPose = null;
            return null;
        }

        Pose3D limelightPose = result.getBotpose_MT2();
        if (limelightPose == null) {
            latestPose = null;
            return null;
        }

        // Limelight starts at field center. Pedro starts at a field corner.
        double x = limelightPose.getPosition().y * INCHES_PER_METER + FIELD_CENTER_INCHES;
        double y = FIELD_CENTER_INCHES - limelightPose.getPosition().x * INCHES_PER_METER;
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            latestPose = null;
            return null;
        }
        latestPose = new Pose(x, y, robotHeading);
        return latestPose;
    }

    /** Use this once at startup because the old Pedro X/Y may still be unknown. */
    public boolean setStartingPose(Follower drivetrain, double startingHeading) {
        Pose visionPose = getPoseEstimate(startingHeading);
        if (visionPose == null) return false;

        drivetrain.setPose(visionPose);
        return true;
    }

    /** Corrects Pedro X/Y only when the vision pose is close enough to the current pose. */
    public boolean relocalize(Follower drivetrain) {
        Pose visionPose = getPoseEstimate(drivetrain.getHeading());
        if (visionPose == null) {
            relocalizeStatus = "no fresh AprilTag pose - " + getDiagnosis();
            return false;
        }

        Pose currentPose = drivetrain.getPose();
        double jump = Math.hypot(
                visionPose.getX() - currentPose.getX(),
                visionPose.getY() - currentPose.getY()
        );
        if (!Double.isFinite(jump) || jump > MAX_RELOCALIZE_JUMP_INCHES) {
            relocalizeStatus = "rejected pose jump: " + Math.round(jump) + " in";
            return false;
        }

        drivetrain.setPose(visionPose);
        relocalizeStatus = "applied";
        return true;
    }

    public String getRelocalizeStatus() {
        return relocalizeStatus;
    }

    public Limelight3A getLimelight() {
        return limelight;
    }

    public void stop() {
        limelight.stop();
    }
}