package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "Pinpoint Test")
public class PinpointTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        GoBildaPinpointDriver odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        odo.setOffsets(0, -127, DistanceUnit.MM);   // match AutoStarting
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.resetPosAndIMU();
        sleep(500);
        waitForStart();
        while (opModeIsActive()) {
            odo.update();
            Pose2D p = odo.getPosition();
            telemetry.addData("Status", odo.getDeviceStatus());
            telemetry.addData("x in", "%.2f", p.getX(DistanceUnit.INCH));
            telemetry.addData("y in", "%.2f", p.getY(DistanceUnit.INCH));
            telemetry.addData("heading deg", "%.1f", p.getHeading(AngleUnit.DEGREES));
            telemetry.addData("raw X ticks", odo.getEncoderX());
            telemetry.addData("raw Y ticks", odo.getEncoderY());
            telemetry.update();
        }
    }
}