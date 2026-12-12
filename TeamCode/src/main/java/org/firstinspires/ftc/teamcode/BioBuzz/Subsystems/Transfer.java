package org.firstinspires.ftc.teamcode.BioBuzz.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {

    private DcMotorEx transferMotor;

    public Transfer(HardwareMap hardwareMap) {
        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        transferMotor.setDirection(DcMotorEx.Direction.REVERSE);
        transferMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

    }

    public void loadElements(double velocity) {
        transferMotor.setVelocity(velocity);
    }


    public void stop() {
        transferMotor.setPower(0);
    }
}

