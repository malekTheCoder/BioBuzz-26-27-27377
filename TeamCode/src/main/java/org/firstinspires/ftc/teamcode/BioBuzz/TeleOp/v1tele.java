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
//import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Robot;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.RobotActions;


@Config
@TeleOp(name = "v1tele", group = "Main")
public class v1tele extends LinearOpMode {

    // ---- Flywheel speeds in ticks/sec ----
    public static double TOLERANCE_TPS = 12.5;
    public static double MAX_TPS = 2000;

    // ---- Start spots when auto did NOT run (robot faces its own goal, like auto) ----
    public static double RED_START_X = 55.5, RED_START_Y = 8.5, RED_START_HEADING_DEGREES = 90;
    public static double BLUE_START_X = 86.5, BLUE_START_Y = 130.5, BLUE_START_HEADING_DEGREES = 270;

    public static double RED_DRIVER_FORWARD_DEGREES = 0;
    public static double BLUE_DRIVER_FORWARD_DEGREES = 180;
    public static double loaderShooter = 1400;

    public static double intakeVelo = 2600;


    public double target = 0;
    public double offset = 0;
    public double idle_velo = 1400;


    private IMU imu;
    private boolean gatePosition = false;


    // field direction (radians) that the stick's "forward" means right now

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
        DcMotorEx loader = hardwareMap.get(DcMotorEx.class, "transfer");

        loader.setDirection(DcMotorEx.Direction.REVERSE);
        loader.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        // Flywheel motors
        DcMotorEx pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        DcMotorEx nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");

        pollenShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        nectarShooter.setDirection(DcMotorSimple.Direction.FORWARD);

        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        nectarShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        // Gate servos
        Servo pollenGate = hardwareMap.get(Servo.class, "pollen_gate");
        Servo nectarGate = hardwareMap.get(Servo.class, "nectar_gate");

        pollenGate.setDirection(Servo.Direction.FORWARD);
        nectarGate.setDirection(Servo.Direction.FORWARD);

        final double pollenGATE_OPEN = 0;
        final double pollenGATE_CLOSED = .25;
        final double nectarGATE_OPEN = .4;
        final double nectarGATE_CLOSED = .2;

        pollenGate.setPosition(pollenGATE_CLOSED);
        nectarGate.setPosition(nectarGATE_CLOSED);

        robot = new Robot(hardwareMap);
//        FlowerIntake flowerIntake = new FlowerIntake(hardwareMap);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        boolean lastTurretA = false;
        boolean lastTurretB = false;
        boolean lastTurretX = false;
        boolean lastRed = false;
        boolean lastBlue = false;

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);


        // Did auto just run? (auto saves where it ended)
        boolean autoRan = Common.AUTO_END_POSE.getX() != 0 || Common.AUTO_END_POSE.getY() != 0;

        // ---- INIT: alliance starts as whatever auto picked; dpad can change it ----
        while (opModeInInit()) {



            // Retrieve the IMU from the hardware map


            // relative to ziko


            if (gamepad1.dpad_left) Common.isRed = true;
            if (gamepad1.dpad_right) Common.isRed = false;

            telemetry.addData("Alliance", Common.isRed ? "RED" : "BLUE");
            telemetry.addData("Start position from", autoRan ? "AUTO end" : "alliance start spot");
            telemetry.addLine("dpad_left = RED, dpad_right = BLUE, then press START");
            telemetry.update();
        }

        if (isStopRequested()) return;

        // ---- START: tell the robot where it is ----
        Pose startingPose;
        if (autoRan) {
            startingPose = Common.AUTO_END_POSE;
        } else if (Common.isRed) {
            startingPose = new Pose(RED_START_X, RED_START_Y,
                    Math.toRadians(RED_START_HEADING_DEGREES));
        } else {
            startingPose = new Pose(BLUE_START_X, BLUE_START_Y,
                    Math.toRadians(BLUE_START_HEADING_DEGREES));
        }
        robot.drivetrain.setPose(startingPose);
        // use the auto pose only once, so an old one isn't reused next time
        Common.AUTO_END_POSE = new Pose(0, 0, 0);

        // Turret and driving use the SAME alliance
        robot.turret.setAlliance(Common.isRed);


        robot.centerTurret();

        while (opModeIsActive()) {


            //robot.shooter.setPollenVelocity(1480);

            // Alliance buttons during the match (they do NOT move the robot's position)
            if (gamepad1.dpad_left && !lastRed) {
                robot.turret.setAlliance(true);
            }
            if (gamepad1.dpad_right && !lastBlue) {
                robot.turret.setAlliance(false);
            }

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

            robot.run(); // updates odometry (robot position + heading)
            robot.shooter.updatePIDF();

            Pose pose = robot.drivetrain.getPose();
            double heading = pose.getHeading(); // real field heading from odometry

            // ---- Drive inputs ----
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;




            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);


            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

            double frontLeftPower = (rotY + rotX + rx) / denominator;
            double backLeftPower = (rotY - rotX + rx) / denominator;
            double frontRightPower = (rotY - rotX - rx) / denominator;
            double backRightPower = (rotY + rotX - rx) / denominator;
            double pollenVelo = pollenShooter.getVelocity();


            if (gamepad2.rightBumperWasPressed()) {
                offset += 5;
            }
            if (gamepad2.leftBumperWasPressed()) {
                offset -= 5;
            }

            if (gamepad2.dpad_down) {
                Pose p = robot.drivetrain.getPose();
                robot.drivetrain.setPose(new Pose(p.getX(), 8.5, p.getHeading()));
            }
            if (gamepad2.dpad_up) {
                Pose p = robot.drivetrain.getPose();
                robot.drivetrain.setPose(new Pose(p.getX(), 130.5, p.getHeading()));
            }
            if (gamepad2.dpad_left) {
                Pose p = robot.drivetrain.getPose();
                robot.drivetrain.setPose(new Pose(9.7, p.getY(), p.getHeading()));
            }
            if (gamepad2.dpad_right) {
                Pose p = robot.drivetrain.getPose();
                robot.drivetrain.setPose(new Pose(134, p.getY(), p.getHeading()));
            }


            if (gamepad2.y) {
                imu.resetYaw();
            }


            double bestVelocity = robot.shooter.getClosestVelocity();

            target = Math.max(0, Math.min(MAX_TPS, bestVelocity + offset));


            if (gamepad1.left_bumper) {
                robot.shooter.setPollenVelocity(target);

                if (Math.abs(target - pollenVelo) < TOLERANCE_TPS) {
                    pollenGate.setPosition(pollenGATE_OPEN);
                    nectarGate.setPosition(nectarGATE_OPEN);
                    intake.setPower(1);
                    loader.setVelocity(loaderShooter);
                }
            } else {
                robot.shooter.setPollenVelocity(idle_velo);
                pollenGate.setPosition(pollenGATE_CLOSED);
                nectarGate.setPosition(nectarGATE_CLOSED);
                intake.setPower(0);
                loader.setVelocity(0);



            }

            if (gamepad1.right_bumper) {
                intake.setPower(1);
//                loader.setPower(1);
                loader.setVelocity(intakeVelo);
            }

            if (gamepad1.left_trigger > .1) {
                intake.setPower(-1);
            }

            // ---- Flower intake ----
//            if (gamepad1.dpadUpWasPressed()) {
//                flowerIntake.up();
//            }
//            if (gamepad1.dpadDownWasPressed()) {
//                flowerIntake.down();
//            }


            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);

            boolean atSpeed = Math.abs(target - pollenVelo) < TOLERANCE_TPS;

            double distance = RobotActions.getDistanceToGoal();

            // ---- Telemetry ----
            telemetry.addData("Alliance", Common.isRed ? "RED" : "BLUE");
            telemetry.addData(" total target", target);
            telemetry.addData("Pollen velocity", pollenShooter.getVelocity());
            telemetry.addData("At speed", atSpeed);
            telemetry.addData("IMU heading (deg)", "%.1f", Math.toDegrees(botHeading));
            telemetry.addData("status of gate", gatePosition);
            telemetry.addData("gate position", nectarGate.getPosition());
            telemetry.addData("distance in inches", distance * .0254);
            telemetry.addData("Robot X", "%.1f", pose.getX());
            telemetry.addData("Robot Y", "%.1f", pose.getY());
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(heading));
            telemetry.addLine("A=track X=center B=hold Left=red Right=blue OPTIONS=reset forward");
            robot.printTelemetry();

            telemetry.update();
        }
    }
}