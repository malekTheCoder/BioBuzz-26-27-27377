package org.firstinspires.ftc.teamcode.BioBuzz.Auto.Close;

import static org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common.robot;

import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.BioBuzz.Auto.AbstractAuto;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Actions;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.FollowPathAction;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.RobotActions;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Shooter;

@Autonomous (name = "FullAuto")
public class AuraAuto extends AbstractAuto {
    // Motors that stop dead when auto ends or is stopped early
    private static final String[] BRAKE_MOTORS = {
            "front_left", "front_right", "back_left", "back_right", "intake", "transfer"
    };
    // Flywheels are only turned off. They coast down, because braking a fast wheel is hard on it.
    private static final String[] COAST_MOTORS = {"pollenShooter", "nectarShooter"};

    private Follower f;
    private AuraPaths path;

    @Override
    protected Pose getStartPose() {
        return AuraPaths.getStartPose();    }


    @Override
    protected void onInit() {
        f = robot.drivetrain;
        path = new AuraPaths(f);

        if (Common.isRed != AuraPaths.isPathRed) {
            AuraPaths.isPathRed = !AuraPaths.isPathRed;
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
            intake3();
            shoot3();
            endDelay(3.5);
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


    private void preload() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new SequentialAction(
                                new ParallelAction(
                                        new InstantAction(() -> f.setMaxPower(.5)),
                                        RobotActions.startTurretTracking(),
                                        new FollowPathAction(f, path.leave, true)
                                ),
                                new ParallelAction(
                                        RobotActions.shootAction(3)
                                )
                        )
                )
        );
        robot.actionScheduler.runBlocking();
    }
    private void endDelay(double seconds) {
        robot.actionScheduler.addAction(new SleepAction(seconds));
        robot.actionScheduler.runBlocking();
    }

    private void intake() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new ParallelAction(
                                new Actions.CallbackAction(
                                        RobotActions.intakeAction(.5 ,4),path.intake, 0.01, 0, f, "intaking"
                                ),
                                new FollowPathAction(f, path.intake, true),
                                new InstantAction(() -> f.setMaxPower(.7)),
                                RobotActions.gateClose()
                        ),
                        RobotActions.intakeAction(1, 6)
                )
        );
        robot.actionScheduler.runBlocking();
    }

    private void shoot2() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new ParallelAction(
                                new FollowPathAction(f, path.shoot2, true),
                                new InstantAction(() -> f.setMaxPower(.8)),
                                RobotActions.startTurretTracking()
                        ),
                        RobotActions.shootAction(3.0)
                )
        );
        robot.actionScheduler.runBlocking();
    }
    private void intake3() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new ParallelAction(
                                new FollowPathAction(f, path.intake3, true),
                                new InstantAction(() -> f.setMaxPower(.4)),
                                RobotActions.startTurretTracking()

                        ),
                        RobotActions.intakeAction(1 ,5)
                        )
        );
        robot.actionScheduler.runBlocking();
    }
    private void shoot3() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new ParallelAction(
                                new FollowPathAction(f, path.shoot3, true),
                                new InstantAction(() -> f.setMaxPower(.7)),
                                RobotActions.startTurretTracking(),
                                RobotActions.intakeAction(.5, 3)

                        ),
                        RobotActions.shootAction(3.0)
                )
        );
        robot.actionScheduler.runBlocking();
    }

}