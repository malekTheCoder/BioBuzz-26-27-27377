package org.firstinspires.ftc.teamcode.BioBuzz.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.FlowerIntake;

@TeleOp(name = "Flower Intake Test", group = "Test")
public class FlowerIntakeTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, "flower_intake");
        double position = FlowerIntake.DOWN;

        telemetry.addLine("Starts from DOWN. The servo does not move until you press a button");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double change = 0;
            if (gamepad1.dpadUpWasPressed()) change += 0.1;
            if (gamepad1.dpadDownWasPressed()) change -= 0.1;
            if (gamepad1.rightBumperWasPressed()) change += 0.01;
            if (gamepad1.leftBumperWasPressed()) change -= 0.01;

            if (change != 0) {
                position = Range.clip(position + change, 0, 1);
                servo.setPosition(position);
            }

            telemetry.addData("Position", "%.2f", position);
            telemetry.addLine("Dpad up/down = +/- 0.1");
            telemetry.addLine("Right/left bumper = +/- 0.01");
            telemetry.update();
        }
    }
}
