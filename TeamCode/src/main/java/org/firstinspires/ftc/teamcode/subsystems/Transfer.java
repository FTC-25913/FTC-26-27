package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

public class Transfer {
    private final DcMotorEx motor;
    private boolean enabled = false;

    public Transfer(HardwareMap hardwareMap) {
        // Must match the name in your robot config.
        motor = hardwareMap.get(DcMotorEx.class, "transfer");
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setEnabled(boolean on) {
        enabled = on;
        motor.setVelocity(on ? Constants.TRANSFER_SPEED : 0);
    }

    public void stop() {
        setEnabled(false);
    }

    public boolean isEnabled() {
        return enabled;
    }
}