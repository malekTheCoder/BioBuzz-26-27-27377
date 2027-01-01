package org.firstinspires.ftc.teamcode.BioBuzz.Auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import static org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common.dashTelemetry;
import static org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common.robot;

import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Robot;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.RobotActions;


public abstract class AbstractAuto extends LinearOpMode {
    // Motors that stop dead when auto ends or is stopped early
    private static final String[] BRAKE_MOTORS = {
            "front_left", "front_right", "back_left", "back_right", "intake", "transfer"
    };
    // Flywheels are only turned off. They coast down, because braking a fast wheel is hard on it.
    private static final String[] COAST_MOTORS = {"pollenShooter", "nectarShooter"};

    private void setBrakeMode() {
        for (String name : BRAKE_MOTORS) {
            hardwareMap.get(DcMotor.class, name).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    // Does the job of stop(), which LinearOpMode does not let us override.
    private void stopAndSavePose() {
        // STOP interrupts this thread, which can block motor commands. Clear that, then put it back.
        boolean interrupted = Thread.interrupted();
        try {
            setBrakeMode(); // again, because Pedro sets the drive motors to coast when a path starts
            for (String name : BRAKE_MOTORS) hardwareMap.get(DcMotor.class, name).setPower(0);
            for (String name : COAST_MOTORS) {
                DcMotor motor = hardwareMap.get(DcMotor.class, name);
                // Leave speed control first. In that mode, 0 would drive the wheel to a stop.
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setPower(0);
            }
            saveEndPose();
        } finally {
            if (interrupted) Thread.currentThread().interrupt();
        }
    }

    // Keeps tracking while the robot slides, so TeleOp starts from where it really stopped.
    private void saveEndPose() {
        ElapsedTime timer = new ElapsedTime();
        do {
            robot.drivetrain.updatePose(); // only reads the position, does not drive
            Common.AUTO_END_POSE = robot.drivetrain.getPose();
        } while (timer.seconds() < 0.5 // FTC allows only a short time after STOP
                && (timer.seconds() < 0.1 || robot.drivetrain.getVelocity().getMagnitude() > 1)); // inches/sec
    }

    protected final void update() {
        robot.run();
        //robot.printTelemetry();
    }

    @Override
    public final void runOpMode() {
        robot = new Robot(hardwareMap);
        setBrakeMode();

        robot.actionScheduler.setUpdate(this::update);

        configure();

        // set the goal after we pick red or blue
        robot.turret.setAlliance();
        RobotActions.setGoal(Common.getAllianceGoal());

        onInit();

        if (isStopRequested()) return;

        waitForStart();

        resetRuntime();
        robot.drivetrain.setPose(getStartPose());
        robot.shooter.setPollenVelocity(RobotActions.IDLE_VELOCITY); // wheel starts at idle speed, like TeleOp

        try {
            onRun();
        } finally {
            stopAndSavePose(); // runs when auto finishes AND when STOP is pressed early
        }
    }

    protected void onInit() {
        robot.drivetrain.setPose(getStartPose());
    }

    protected void configure() {
        GamepadEx gamepadEx1 = new GamepadEx(gamepad1);
        dashTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        while (opModeInInit()) {
            gamepadEx1.readButtons();

            dashTelemetry.addLine("PRESS A TO TOGGLE SIDES");
            dashTelemetry.addData("IS RED: ", Common.isRed);
            if (gamepadEx1.wasJustPressed(GamepadKeys.Button.A)) Common.isRed = !Common.isRed;

            dashTelemetry.update();
        }
    }
    protected abstract Pose getStartPose();
    protected abstract void onRun();
}
