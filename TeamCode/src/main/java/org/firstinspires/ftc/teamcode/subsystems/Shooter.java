package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.utils.Constants;

/**
 * The two canons: pollen and nectar.
 * Each one has its own velocity PIDF loop. Call update() once every loop.
 */
public class Shooter {
    // PIDF gains. Velocities are in ticks per second, output is motor power.
    // Starting kF = 1 / (motor's max ticks per second). 2800 is a 6000 RPM motor with 28 ticks/rev.
    public static double POLLEN_KP = 0.002;
    public static double POLLEN_KI = 0.0;
    public static double POLLEN_KD = 0.0;
    public static double POLLEN_KF = 1.0 / 2800;

    public static double NECTAR_KP = 0.002;
    public static double NECTAR_KI = 0.0;
    public static double NECTAR_KD = 0.0;
    public static double NECTAR_KF = 1.0 / 2800;

    public static double I_ZONE = 200;      // only integrate when error is smaller than this (tps)
    public static double MAX_I_POWER = 0.2; // most power the I term may add

    private final DcMotorEx pollen, nectar;
    private final VoltageSensor battery;
    private final VelocityPIDF pollenPIDF = new VelocityPIDF();
    private final VelocityPIDF nectarPIDF = new VelocityPIDF();
    private boolean enabled = false;

    public Shooter(HardwareMap hardwareMap) {
        pollen = hardwareMap.get(DcMotorEx.class, "pollen_shooter");
        nectar = hardwareMap.get(DcMotorEx.class, "nectar_shooter");
        battery = hardwareMap.voltageSensor.iterator().next();

        // If a shooter spins the wrong way, flip its direction here.
        pollen.setDirection(DcMotor.Direction.FORWARD);
        nectar.setDirection(DcMotor.Direction.FORWARD);

        // Shooters coast when off so they spin down gently.
        pollen.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        nectar.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Our own PIDF sets the power, so the built-in one is off.
        // RUN_WITHOUT_ENCODER still lets us read velocity.
        for (DcMotorEx m : new DcMotorEx[]{pollen, nectar}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /** Turns both canons on or off. Safe to call every loop. */
    public void setEnabled(boolean on) {
        if (on && !enabled) {
            pollenPIDF.reset(getPollenVelocity());
            nectarPIDF.reset(getNectarVelocity());
        }
        enabled = on;
        if (!on) {
            pollen.setPower(0);
            nectar.setPower(0);
        }
    }

    /** Runs both PIDF loops. Call once every loop, or the canons will not spin up. */
    public void update() {
        if (!enabled) return;

        // Batteries sag during a match, so scale feedforward to a 12 V battery.
        double voltageScale = 12.0 / Math.max(battery.getVoltage(), 8.0);

        pollen.setPower(pollenPIDF.calculate(
                Constants.POLLEN_TARGET_VELOCITY, getPollenVelocity(), voltageScale,
                POLLEN_KP, POLLEN_KI, POLLEN_KD, POLLEN_KF));
        nectar.setPower(nectarPIDF.calculate(
                Constants.NECTAR_TARGET_VELOCITY, getNectarVelocity(), voltageScale,
                NECTAR_KP, NECTAR_KI, NECTAR_KD, NECTAR_KF));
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
        telemetry.addData("Pollen Power", "%.2f", pollen.getPower());
        telemetry.addData("Pollen At Speed", pollenAtSpeed());
        telemetry.addData("Nectar Target (tps)", Constants.NECTAR_TARGET_VELOCITY);
        telemetry.addData("Nectar Current (tps)", "%.0f", getNectarVelocity());
        telemetry.addData("Nectar Power", "%.2f", nectar.getPower());
        telemetry.addData("Nectar At Speed", nectarAtSpeed());
    }

    /** PIDF math for one flywheel. Each canon needs its own, since it remembers past values. */
    private static class VelocityPIDF {
        private final ElapsedTime timer = new ElapsedTime();
        private double integral = 0;
        private double lastVelocity = 0;

        void reset(double velocity) {
            integral = 0;
            lastVelocity = velocity;
            timer.reset();
        }

        double calculate(double target, double velocity, double voltageScale,
                         double kP, double kI, double kD, double kF) {
            double dt = timer.seconds();
            timer.reset();

            double error = target - velocity;

            // I: only near the target, and capped so it can't build up
            if (kI > 0 && Math.abs(error) < I_ZONE) {
                integral += error * dt;
                integral = Range.clip(integral, -MAX_I_POWER / kI, MAX_I_POWER / kI);
            } else {
                integral = 0;
            }

            // D: uses measured velocity, so changing the target causes no kick
            double acceleration = dt > 0 ? (velocity - lastVelocity) / dt : 0;
            lastVelocity = velocity;

            double power = kP * error
                    + kI * integral
                    - kD * acceleration
                    + kF * target * voltageScale;

            // Never below 0, so the flywheel coasts down instead of being driven backward
            return Range.clip(power, 0, 1);
        }
    }
}