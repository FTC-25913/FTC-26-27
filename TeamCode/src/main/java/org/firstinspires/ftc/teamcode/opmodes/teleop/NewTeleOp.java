package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.Toggle;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

@TeleOp(name = "New BioBuzz TeleOp", group = "Linear Opmode")
public class NewTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {
        Drivetrain drivetrain = new Drivetrain(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        Vision vision = new Vision(hardwareMap);

        Toggle canonToggle = new Toggle();     // gamepad2.y
        Toggle intakeToggle = new Toggle();    // gamepad1.a
        Toggle transferToggle = new Toggle();  // gamepad2.x

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Chassis
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;
            drivetrain.drive(forward,strafe,turn);

            // Mechanisms
            shooter.setEnabled(canonToggle.update(gamepad2.y));
            intake.setEnabled(intakeToggle.update(gamepad1.a));
            transfer.setEnabled(transferToggle.update(gamepad2.x));

            //Auto aim
            if (gamepad1.right_bumper){
                turn = vision.getAimTurn();
            }

            // Telemetry
            telemetry.addData("Canons", shooter.isEnabled() ? "ON" : "OFF");
            telemetry.addData("Pollen Target (tps)", Constants.POLLEN_TARGET_VELOCITY);
            telemetry.addData("Pollen Current (tps)", "%.0f", shooter.getPollenVelocity());
            telemetry.addData("Pollen At Speed", shooter.pollenAtSpeed());
            telemetry.addData("Nectar Target (tps)", Constants.NECTAR_TARGET_VELOCITY);
            telemetry.addData("Nectar Current (tps)", "%.0f", shooter.getNectarVelocity());
            telemetry.addData("Nectar At Speed", shooter.nectarAtSpeed());
            telemetry.addData("Intake", intake.isEnabled() ? "ON" : "OFF");
            telemetry.addData("Transfer", transfer.isEnabled() ? "ON" : "OFF");
            telemetry.update();
        }

        // Make sure everything stops when the opmode ends.
        shooter.stop();
        intake.stop();
        transfer.stop();
        drivetrain.stop();
        vision.stop();
    }
}