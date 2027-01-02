package org.firstinspires.ftc.teamcode.BioBuzz.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class FlowerIntake {

    public static double UP = 0.33; // choose this (0 to 1)
    public static double DOWN = 0;  // choose this (0 to 1)

    private final Servo servo;

    public FlowerIntake(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, "flower_intake");
    }

    public void up() {
        servo.setPosition(UP);
    }

    public void down() {
        servo.setPosition(DOWN);
    }
}
