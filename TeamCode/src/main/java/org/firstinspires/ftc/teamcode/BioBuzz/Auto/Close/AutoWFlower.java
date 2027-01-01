package org.firstinspires.ftc.teamcode.BioBuzz.Auto.Close;

import static org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common.robot;

import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.BioBuzz.Auto.AbstractAuto;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.FollowPathAction;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.RobotActions;

@Autonomous (name = "AutoWFlower")
public class AutoWFlower extends AbstractAuto {
    // Motors that stop dead when auto ends or is stopped early
    private static final String[] BRAKE_MOTORS = {
            "front_left", "front_right", "back_left", "back_right", "intake", "transfer"
    };
    // Flywheels are only turned off. They coast down, because braking a fast wheel is hard on it.
    private static final String[] COAST_MOTORS = {"pollenShooter", "nectarShooter"};

    private Follower f;
    private PathsFlower path;

    @Override
    protected Pose getStartPose() {
        return PathsFlower.getStartPose();
    }

    @Override
    protected void onInit() {
        f = robot.drivetrain;
        path = new PathsFlower(f);

        if (Common.isRed != PathsFlower.isPathRed) {
            PathsFlower.isPathRed = !PathsFlower.isPathRed;
            path.mirrorAll();
        }

        path.autoNewPaths();
        robot.pollenServo.pollenGate(false);
        setBrakeMode();
    }

    @Override
    protected void onRun() {
        robot.shooter.setPollenVelocity(RobotActions.IDLE_VELOCITY); // wheel starts at idle speed, like TeleOp

        try {
            preload();
            intake();
            shoot2();
            flower1();
            flower2();
            shoot3();
        } finally {
            stopAndSavePose(); // runs when auto finishes AND when STOP is pressed early
        }
    }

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

    // Shoots from the start spot, without driving
    private void preload() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        RobotActions.startTurretTracking(),
                        RobotActions.shootAction(3)
                )
        );
        robot.actionScheduler.runBlocking();
    }

    // Path 1: bottom left balls
    private void intake() {
        driveAndIntake(path.intake, .7, 1);
    }

    // Path 2: drive up and shoot
    private void shoot2() {
        driveAndShoot(path.shoot2, .8);
    }

    // Path 3: top flower, ends facing 90. Stays there 5 seconds and shoots during that time
    private void flower1() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new ParallelAction(
                                new InstantAction(() -> f.setMaxPower(.7)),
                                RobotActions.startTurretTracking(),
                                new FollowPathAction(f, path.flower1, true)
                        ),
                        new ParallelAction(
                                new SleepAction(5),
                                RobotActions.shootAction(3)
                        )
                )
        );
        robot.actionScheduler.runBlocking();
    }

    // Path 4: left flower
    private void flower2() {
        driveAndIntake(path.flower2, .7, 1);
    }

    // Path 5: back to the start and shoot
    private void shoot3() {
        driveAndShoot(path.shoot3, .8);
    }

    // Intake runs for the whole drive, then for waitSeconds more once the robot is there
    private void driveAndIntake(PathChain chain, double maxPower, double waitSeconds) {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new ParallelAction(
                                new InstantAction(() -> f.setMaxPower(maxPower)),
                                RobotActions.gateClose(),
                                new InstantAction(() -> robot.intake.intakeElements(1)),
                                new FollowPathAction(f, chain, true)
                        ),
                        RobotActions.intakeAction(1, waitSeconds) // also turns the intake off
                )
        );
        robot.actionScheduler.runBlocking();
    }

    private void driveAndShoot(PathChain chain, double maxPower) {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new ParallelAction(
                                new InstantAction(() -> f.setMaxPower(maxPower)),
                                RobotActions.startTurretTracking(),
                                new FollowPathAction(f, chain, true)
                        ),
                        RobotActions.shootAction(3)
                )
        );
        robot.actionScheduler.runBlocking();
    }
}
