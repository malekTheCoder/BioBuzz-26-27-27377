package org.firstinspires.ftc.teamcode.BioBuzz;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;

/**
 * Prints every AprilTag in the SDK's current-game tag library: id, size, field position, orientation.
 * D-pad right / left = next / previous page. Everything is also written to the robot log.
 */
@TeleOp(name = "Print Tag Library", group = "BioBuzz")
public class PrintTagLibrary extends LinearOpMode {

    private static final int TAGS_PER_PAGE = 4;

    @Override
    public void runOpMode() {
        AprilTagLibrary library = AprilTagGameDatabase.getCurrentGameTagLibrary();
        AprilTagMetadata[] tags = library.getAllTags();

        for (AprilTagMetadata m : tags) {
            RobotLog.ii("TagLibrary", describe(m));
        }

        int page = 0;
        int pages = Math.max(1, (int) Math.ceil(tags.length / (double) TAGS_PER_PAGE));
        boolean lastRight = false, lastLeft = false;

        waitForStart();

        while (opModeIsActive()) {
            boolean right = gamepad1.dpad_right;
            boolean left = gamepad1.dpad_left;
            if (right && !lastRight) page = (page + 1) % pages;
            if (left && !lastLeft) page = (page - 1 + pages) % pages;
            lastRight = right;
            lastLeft = left;

            telemetry.addData("Tags in library", tags.length);
            telemetry.addData("Page", (page + 1) + " / " + pages + "  (D-pad left/right)");

            int start = page * TAGS_PER_PAGE;
            int end = Math.min(start + TAGS_PER_PAGE, tags.length);
            for (int i = start; i < end; i++) {
                telemetry.addLine(describe(tags[i]));
            }
            telemetry.update();
        }
    }

    private String describe(AprilTagMetadata m) {
        String pos = "no field position";
        if (m.fieldPosition != null) {
            pos = String.format("pos(%s) = %.3f, %.3f, %.3f",
                    m.distanceUnit, m.fieldPosition.get(0), m.fieldPosition.get(1), m.fieldPosition.get(2));
        }
        String ori = "no orientation";
        if (m.fieldOrientation != null) {
            Quaternion q = m.fieldOrientation;
            ori = String.format("quat(w,x,y,z) = %.4f, %.4f, %.4f, %.4f", q.w, q.x, q.y, q.z);
        }
        return String.format("ID %d [%s] size=%.3f %s | %s | %s",
                m.id, m.name, m.tagsize, m.distanceUnit, pos, ori);
    }
}