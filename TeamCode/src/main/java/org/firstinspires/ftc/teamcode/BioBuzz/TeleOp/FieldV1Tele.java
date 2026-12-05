package org.firstinspires.ftc.teamcode.BioBuzz.TeleOp;

import static org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common.robot;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Robot;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.RobotActions;


@Config
@TeleOp(name = "FieldV1Tele", group = "Main")
public class FieldV1Tele extends LinearOpMode {

    // ---- Flywheel speeds in ticks/sec ----
    public static double TOLERANCE_TPS = 30;
    public static double MAX_TPS = 2000;

    public static double START_X = 55.5, START_Y = 8.5, START_HEADING_DEGREES = 90;

    // ---- Field-centric heading source ----
    // true  = use the Pinpoint heading (same one Pedro uses, no hub orientation needed)
    // false = use the Control Hub IMU (needs the correct Logo/USB orientation below)
    public static boolean USE_PINPOINT_HEADING = true;
    // flip this if forward/strafe go the wrong way after the robot has turned
    public static boolean INVERT_HEADING = false;
    // Where the driver stands compared to the direction the robot faces at START.
    //   90 = driver stands on the robot's RIGHT side at start (driver's forward = robot's left)
    //  -90 = driver stands on the robot's LEFT side at start
    //    0 = driver stands behind the robot at start
    // Picked automatically from the alliance (D-pad left = red, D-pad right = blue).
    public static double RED_DRIVER_OFFSET_DEGREES = 90;
    public static double BLUE_DRIVER_OFFSET_DEGREES = -90;

    private IMU imu;

    public double target = 0;

    public static double goal = 1560;

    public double offset = 0;

    private boolean gatePosition = false;

    // Pinpoint heading (radians) that counts as "forward" for the driver
    private double headingZero = 0;
    // true after OPTIONS/BACK: robot was pointed away from the driver, so no side offset needed
    private boolean headingManuallyReset = false;

    @Override
    public void runOpMode() throws InterruptedException {

        MultipleTelemetry combinedTelemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );
        telemetry = combinedTelemetry;
        Common.dashTelemetry = combinedTelemetry;

        DcMotor frontLeft = hardwareMap.dcMotor.get("front_left");
        DcMotor backLeft = hardwareMap.dcMotor.get("back_left");
        DcMotor frontRight = hardwareMap.dcMotor.get("front_right");
        DcMotor backRight = hardwareMap.dcMotor.get("back_right");

        DcMotor intake = hardwareMap.dcMotor.get("intake");
        DcMotor loader = hardwareMap.dcMotor.get("transfer");

        // Flywheel motors
        loader.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotorEx pollenShooter = hardwareMap.get(
                DcMotorEx.class, "pollenShooter"
        );

        DcMotorEx nectarShooter = hardwareMap.get(
                DcMotorEx.class, "nectarShooter"
        );

        pollenShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        nectarShooter.setDirection(DcMotorSimple.Direction.FORWARD);

        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        nectarShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        imu = hardwareMap.get(IMU.class, "imu");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        );

        imu.initialize(parameters);

        // Gate servos
        Servo pollenGate = hardwareMap.get(Servo.class, "pollen_gate");
        Servo nectarGate = hardwareMap.get(Servo.class, "nectar_gate");

        pollenGate.setDirection(Servo.Direction.FORWARD);
        nectarGate.setDirection(Servo.Direction.FORWARD);

        final double pollenGATE_OPEN = 0;
        final double pollenGATE_CLOSED = .15;
        final double nectarGATE_OPEN = .4;
        final double nectarGATE_CLOSED = .2;

        pollenGate.setPosition(pollenGATE_CLOSED);
        nectarGate.setPosition(nectarGATE_CLOSED);

        robot = new Robot(hardwareMap);

        Pose startingPose = Common.AUTO_END_POSE;
        if (startingPose.getX() == 0 && startingPose.getY() == 0) {
            startingPose = new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEGREES));
        }
        robot.drivetrain.setStartingPose(startingPose);

        boolean lastTurretA = false;
        boolean lastTurretB = false;
        boolean lastTurretX = false;
        boolean lastRed = false;
        boolean lastBlue = false;

        waitForStart();

        if (isStopRequested()) return;

        // Robot's current facing direction becomes "forward" for field-centric driving
        imu.resetYaw();
        robot.run();
        headingZero = robot.drivetrain.getPose().getHeading();

        robot.centerTurret();

        while (opModeIsActive()) {
            if (gamepad1.dpad_left && !lastRed) robot.turret.setAlliance(true);
            if (gamepad1.dpad_right && !lastBlue) robot.turret.setAlliance(false);

            if (gamepad1.b && !lastTurretB) {
                robot.stowTurret();
            } else if (gamepad1.x && !lastTurretX) {
                robot.centerTurret();
            } else if (gamepad1.a && !lastTurretA) {
                robot.startTurretTracking();
            }

            lastTurretA = gamepad1.a;
            lastTurretB = gamepad1.b;
            lastTurretX = gamepad1.x;
            lastRed = gamepad1.dpad_left;
            lastBlue = gamepad1.dpad_right;

            robot.run(); // also updates the Pinpoint pose
            robot.shooter.updatePIDF();

            Pose pose = robot.drivetrain.getPose();

            // ---- Re-zero field-centric heading ----
            // Point the robot straight AWAY from the driver, then press OPTIONS/BACK.
            if (gamepad1.options || gamepad1.back) {
                imu.resetYaw();
                headingZero = pose.getHeading();
                headingManuallyReset = true;
            }

            // ---- Drive inputs ----
            double y = -gamepad1.left_stick_y; // forward (field)
            double x = gamepad1.left_stick_x;  // strafe  (field)
            double rx = gamepad1.right_stick_x; // rotate

            double pollenVelo = pollenShooter.getVelocity();
            double nectarVelo = nectarShooter.getVelocity();

            if (gamepad1.dpadUpWasPressed()) {
                offset += 5;
            }
            if (gamepad1.dpadDownWasPressed()) {
                offset -= 5;
            }
            target = Math.max(0, Math.min(MAX_TPS, goal));

            if (gamepad1.left_bumper) {
                robot.shooter.setPollenVelocity(goal);

                if (Math.abs(target - pollenVelo) < TOLERANCE_TPS) {
                    pollenGate.setPosition(pollenGATE_OPEN);
                    nectarGate.setPosition(nectarGATE_OPEN);
                    intake.setPower(1);
                    loader.setPower(.7);
                }
            } else {
                robot.shooter.setPollenVelocity(0);
                pollenGate.setPosition(pollenGATE_CLOSED);
                nectarGate.setPosition(nectarGATE_CLOSED);
                intake.setPower(0);
                loader.setPower(0);
            }

            if (gamepad1.right_bumper) {
                intake.setPower(1);
                loader.setPower(1);
            }

            if (gamepad1.left_trigger > .1) {
                intake.setPower(-1);
            }

            // ---- Field-centric drive ----
            // rotate the stick vector by the negative of the robot's heading
            double heading;
            if (USE_PINPOINT_HEADING) {
                heading = pose.getHeading() - headingZero;
            } else {
                heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            }
            if (INVERT_HEADING) heading = -heading;
            // robot starts facing the goals, but the driver stands on the side,
            // and which side depends on the alliance
            double driverOffset = headingManuallyReset ? 0 : Math.toRadians(
                    Common.isRed ? RED_DRIVER_OFFSET_DEGREES : BLUE_DRIVER_OFFSET_DEGREES);
            heading -= driverOffset; // make "forward" = away from the driver

            double rotX = x * Math.cos(-heading) - y * Math.sin(-heading); // robot strafe
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading); // robot forward

            double fl = rotY + rotX + rx;
            double bl = rotY - rotX + rx;
            double fr = rotY - rotX - rx;
            double br = rotY + rotX - rx;

            double max = Math.max(
                    1.0,
                    Math.max(
                            Math.max(Math.abs(fl), Math.abs(bl)),
                            Math.max(Math.abs(fr), Math.abs(br))
                    )
            );

            frontLeft.setPower(fl / max);
            backLeft.setPower(bl / max);
            frontRight.setPower(fr / max);
            backRight.setPower(br / max);

            boolean atSpeed = Math.abs(target - pollenVelo) < TOLERANCE_TPS;

            double distance = RobotActions.getDistanceToGoal();

            // ---- Telemetry ----
            telemetry.addData("Alliance / driver offset", "%s / %.0f deg",
                    Common.isRed ? "RED" : "BLUE", Math.toDegrees(driverOffset));
            telemetry.addData("Field heading (deg)", "%.1f", Math.toDegrees(heading));
            telemetry.addData("Pinpoint heading (deg)", "%.1f",
                    Math.toDegrees(pose.getHeading() - headingZero));
            telemetry.addData("Hub IMU heading (deg)", "%.1f",
                    imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.addData("rx", rx);
            telemetry.addData("y", y);
            telemetry.addData(" total target", target);
            telemetry.addData("Pollen velocity", pollenShooter.getVelocity());
            telemetry.addData("Pollen Fake velocity", pollenShooter.getVelocity() * 3.1);

            telemetry.addData("At speed", atSpeed);
            telemetry.addData("status of gate", gatePosition);
            telemetry.addData("gate position", nectarGate.getPosition());
            telemetry.addData("distance in inches", distance * .0254);
            telemetry.addData("Robot X", "%.1f", pose.getX());
            telemetry.addData("Robot Y", "%.1f", pose.getY());
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.getHeading()));
            telemetry.addLine("A=track X=center B=hold Left=red Right=blue  OPTIONS=reset heading (point robot away from driver)");
            robot.printTelemetry();

            telemetry.update();
        }
    }
}