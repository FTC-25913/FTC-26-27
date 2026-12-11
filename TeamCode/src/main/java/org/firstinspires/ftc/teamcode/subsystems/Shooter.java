package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.utils.Constants;

/** The two canons: pollen and nectar. */
public class Shooter {
    private final DcMotorEx pollen, nectar;
    private boolean enabled = false;

    public Shooter(HardwareMap hardwareMap) {
        pollen = hardwareMap.get(DcMotorEx.class, "pollen_shooter");
        nectar = hardwareMap.get(DcMotorEx.class, "nectar_shooter");

        // If a shooter spins the wrong way, flip its direction here.
        pollen.setDirection(DcMotor.Direction.FORWARD);
        nectar.setDirection(DcMotor.Direction.FORWARD);

        // Shooters coast when off so they spin down gently.
        pollen.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        nectar.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Built-in velocity PID: reset encoders once, then RUN_USING_ENCODER.
        for (DcMotorEx m : new DcMotorEx[]{pollen, nectar}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    public void setEnabled(boolean on) {
        enabled = on;
        pollen.setVelocity(on ? Constants.POLLEN_TARGET_VELOCITY : 0);
        nectar.setVelocity(on ? Constants.NECTAR_TARGET_VELOCITY : 0);
    }

    // Functions
    public void stop() {
        setEnabled(false);
    }

    public boolean isEnabled() {
        return enabled;
    }

    public double getPollenVelocity() {
        return pollen.getVelocity();
    }

    public double getNectarVelocity() {
        return nectar.getVelocity();
    }

    public boolean pollenAtSpeed() {
        return enabled && Math.abs(Constants.POLLEN_TARGET_VELOCITY - getPollenVelocity())
                < Constants.VELOCITY_TOLERANCE;
    }

    public boolean nectarAtSpeed() {
        return enabled && Math.abs(Constants.NECTAR_TARGET_VELOCITY - getNectarVelocity())
                < Constants.VELOCITY_TOLERANCE;
    }

    // Telemetry

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Canons", isEnabled() ? "ON" : "OFF");
        telemetry.addData("Pollen Target (tps)", Constants.POLLEN_TARGET_VELOCITY);
        telemetry.addData("Pollen Current (tps)", "%.0f", getPollenVelocity());
        telemetry.addData("Pollen At Speed", pollenAtSpeed());
        telemetry.addData("Nectar Target (tps)", Constants.NECTAR_TARGET_VELOCITY);
        telemetry.addData("Nectar Current (tps)", "%.0f", getNectarVelocity());
        telemetry.addData("Nectar At Speed", nectarAtSpeed());

    }
}
