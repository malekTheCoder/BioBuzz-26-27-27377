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

@Autonomous (name = "mechAuto")
public class MechaAuto extends AbstractAuto {
    private Follower f;
    private AuraPaths path;

    @Override
    protected Pose getStartPose() {
        return AuraPaths.getStartPose();
    }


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
        tempLeave();
        endDelay(5);
    }


    private void tempLeave() {
        robot.actionScheduler.addAction(
                new SequentialAction(
                        new ParallelAction(
                                new FollowPathAction(f, path.tempLeave, true),
                                new InstantAction(() -> f.setMaxPower(.8))
                        )
                 //       RobotActions.shootAction(3.0)
                )
        );
        robot.actionScheduler.runBlocking();
    }

    private void endDelay(double seconds) {
        robot.actionScheduler.addAction(new SleepAction(seconds));
        robot.actionScheduler.runBlocking();
    }
}