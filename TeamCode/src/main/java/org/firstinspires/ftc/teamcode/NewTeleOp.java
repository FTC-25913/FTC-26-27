package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "New BioBuzz TeleOp", group = "Linear Opmode")
public class NewTeleOp extends LinearOpMode {

    // =============================================================================
    // Tuning constants (all velocities are in encoder ticks per second)
    // =============================================================================
    // ticks/sec = RPM * 28 * gearReduction / 60  (28 ticks/rev at the motor shaft)
    // Keep targets BELOW your motor's max ticks/sec or setVelocity() just saturates.
    // Example: a 6000 RPM motor maxes out near 2800 ticks/sec.

    private static final double POLLEN_TARGET_VELOCITY = 1800;
    private static final double NECTAR_TARGET_VELOCITY = 2100;
    private static final double VELOCITY_TOLERANCE = 50;   // "at speed" window

    private static final double INTAKE_SPEED = 2000;
    private static final double TRANSFER_SPEED = 2795.52;

    // Chassis
    private DcMotor leftFront, rightFront, leftRear, rightRear;

    // Mechanisms
    private DcMotorEx pollenShooter, nectarShooter, intake, transfer;

    // Toggle state
    private boolean previousYState = false;
    private boolean areCanonsOn = false;

    private boolean previousAState = false;
    private boolean isIntakeOn = false;

    private boolean previousXState = false;
    private boolean isTransferOn = false;

    @Override
    public void runOpMode() {

        // ---------------- Chassis ----------------
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftRear = hardwareMap.get(DcMotor.class, "leftRear");
        rightRear = hardwareMap.get(DcMotor.class, "rightRear");

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftRear.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightRear.setDirection(DcMotor.Direction.FORWARD);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---------------- Shooters ----------------
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollen_shooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectar_shooter");

        // If a shooter spins the wrong way, flip its direction here.
        pollenShooter.setDirection(DcMotor.Direction.FORWARD);
        nectarShooter.setDirection(DcMotor.Direction.FORWARD);

        // Shooters coast when off so they spin down gently.
        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        nectarShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // ---------------- Intake ----------------
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotor.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---------------- Transfer ----------------
        // Must match the name in your robot config. Previously this was "intake".
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        transfer.setDirection(DcMotor.Direction.FORWARD);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Reset encoders once, then use RUN_USING_ENCODER so setVelocity()
        // uses the motor controller's built-in velocity PID.
        DcMotorEx[] velocityMotors = {pollenShooter, nectarShooter, intake, transfer};
        for (DcMotorEx m : velocityMotors) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // =========================================================================
            // Canons (gamepad2.y toggles)
            // =========================================================================
            boolean currentYState = gamepad2.y;
            if (currentYState && !previousYState) {
                areCanonsOn = !areCanonsOn;
            }
            previousYState = currentYState;

            if (areCanonsOn) {
                pollenShooter.setVelocity(POLLEN_TARGET_VELOCITY);
                nectarShooter.setVelocity(NECTAR_TARGET_VELOCITY);
            } else {
                pollenShooter.setVelocity(0);
                nectarShooter.setVelocity(0);
            }

            // =========================================================================
            // Chassis (mecanum, normalized)
            // =========================================================================
            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            double lf = drive + strafe + turn;
            double rf = drive - strafe - turn;
            double lr = drive - strafe + turn;
            double rr = drive + strafe - turn;

            // Scale all wheels together if any would exceed 1.0 so the
            // driving direction is preserved.
            double max = Math.max(1.0,
                    Math.max(Math.abs(lf),
                            Math.max(Math.abs(rf),
                                    Math.max(Math.abs(lr), Math.abs(rr)))));

            leftFront.setPower(lf / max);
            rightFront.setPower(rf / max);
            leftRear.setPower(lr / max);
            rightRear.setPower(rr / max);

            // =========================================================================
            // Intake (gamepad2.a toggles)
            // =========================================================================
            boolean currentAState = gamepad2.a;
            if (currentAState && !previousAState) {
                isIntakeOn = !isIntakeOn;
            }
            previousAState = currentAState;

            intake.setVelocity(isIntakeOn ? INTAKE_SPEED : 0);

            // =========================================================================
            // Transfer (gamepad2.x toggles)
            // =========================================================================
            boolean currentXState = gamepad2.x;
            if (currentXState && !previousXState) {
                isTransferOn = !isTransferOn;
            }
            previousXState = currentXState;

            transfer.setVelocity(isTransferOn ? TRANSFER_SPEED : 0);

            // =========================================================================
            // Telemetry
            // =========================================================================
            double pollenVel = pollenShooter.getVelocity();
            double nectarVel = nectarShooter.getVelocity();

            telemetry.addData("Canons", areCanonsOn ? "ON" : "OFF");
            telemetry.addData("Pollen Target (tps)", POLLEN_TARGET_VELOCITY);
            telemetry.addData("Pollen Current (tps)", "%.0f", pollenVel);
            telemetry.addData("Pollen At Speed",
                    areCanonsOn && Math.abs(POLLEN_TARGET_VELOCITY - pollenVel) < VELOCITY_TOLERANCE);
            telemetry.addData("Nectar Target (tps)", NECTAR_TARGET_VELOCITY);
            telemetry.addData("Nectar Current (tps)", "%.0f", nectarVel);
            telemetry.addData("Nectar At Speed",
                    areCanonsOn && Math.abs(NECTAR_TARGET_VELOCITY - nectarVel) < VELOCITY_TOLERANCE);
            telemetry.addData("Intake", isIntakeOn ? "ON" : "OFF");
            telemetry.addData("Transfer", isTransferOn ? "ON" : "OFF");
            telemetry.update();
        }

        // Make sure everything stops when the opmode ends.
        pollenShooter.setVelocity(0);
        nectarShooter.setVelocity(0);
        intake.setVelocity(0);
        transfer.setVelocity(0);
    }
}