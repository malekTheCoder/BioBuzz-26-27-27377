package org.firstinspires.ftc.teamcode.BioBuzz.Auto.Close;

import static org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common.robot;

import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BioBuzz.Auto.AbstractAuto;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Actions;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.FollowPathAction;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.RobotActions;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Shooter;

@Autonomous (name = "ParkAuto")
public class ParkAuto extends AbstractAuto {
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
    }

    @Override
    protected void onRun() {
   //     preload();
//        intake();
        shoot2();
//        park();
        //intake3();
        //shoot3();
        endDelay(3.5);


    }


    private void preload() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new SequentialAction(
                                new ParallelAction(
                                        RobotActions.startTurretTracking()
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
                        RobotActions.intakeAction(1, 8)
                )
        );
        robot.actionScheduler.runBlocking();
    }

    private void shoot2() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        RobotActions.shootAction(3),
                        new ParallelAction(
                                new FollowPathAction(f, path.leave, true),
                                new InstantAction(() -> f.setMaxPower(.8)),
                                RobotActions.startTurretTracking()
                        )
                )
        );
        robot.actionScheduler.runBlocking();
    }

    private void park() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new ParallelAction(
                                new FollowPathAction(f, path.park, true),
                                new InstantAction(() -> f.setMaxPower(.8))
                        )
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