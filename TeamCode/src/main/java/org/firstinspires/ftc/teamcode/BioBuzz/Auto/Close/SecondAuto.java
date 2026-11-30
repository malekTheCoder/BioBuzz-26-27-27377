package org.firstinspires.ftc.teamcode.BioBuzz.Auto.Close;

import static org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common.robot;

import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BioBuzz.Auto.AbstractAuto;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.FollowPathAction;
import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.RobotActions;

@Autonomous (name = "SecondAuto")
public class SecondAuto extends AbstractAuto {
    private Follower f;
    private NewPaths path;

    @Override
    protected Pose getStartPose() {
        return NewPaths.getStartPose();
    }


    @Override
    protected void onInit() {
        f = robot.drivetrain;
        path = new NewPaths(f);

        if (Common.isRed != NewPaths.isPathRed) {
            NewPaths.isPathRed = !NewPaths.isPathRed;
            path.mirrorAll();
        }

        path.autoNewPaths();
        robot.pollenServo.pollenGate(false);
    }

    @Override
    protected void onRun() {

    }


    private void preload() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new SequentialAction(
                                RobotActions.startTurretTracking(),
                                new ParallelAction(
                                        new InstantAction(() -> f.setMaxPower(.5)),
                                        new FollowPathAction(f, path.preload, true)
                                )
                        )
                )
        );
        robot.actionScheduler.runBlocking();
    }
}