package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Test: drive straight forward 3 inches using the Pinpoint, then stop.
 * Change DISTANCE_IN to test other distances.
 */
@Autonomous(name = "Forward 3 Test", group = "Test")
public class Forward3 extends LinearOpMode {

    private static final double DISTANCE_IN = 14.0;

    // Same Pinpoint setup as AutoStarting
    private static final String PINPOINT_NAME = "pinpoint";
    private static final double X_POD_OFFSET_MM = 0;
    private static final double Y_POD_OFFSET_MM = -127;

    private static final double KP = 0.06;            // power per inch of error
    private static final double MAX_POWER = 0.4;
    private static final double MIN_POWER = 0.12;     // raise if it stalls short
    private static final double TOLERANCE_IN = 0.5;
    private static final double TIMEOUT_SEC = 4.0;

    private DcMotor leftFront, rightFront, leftRear, rightRear;
    private GoBildaPinpointDriver odo;

    @Override
    public void runOpMode() {
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftRear = hardwareMap.get(DcMotor.class, "leftRear");
        rightRear = hardwareMap.get(DcMotor.class, "rightRear");

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftRear.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightRear.setDirection(DcMotor.Direction.FORWARD);

        DcMotor[] motors = {leftFront, rightFront, leftRear, rightRear};
        for (DcMotor m : motors) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        odo = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        odo.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,   // X (forward) pod
                GoBildaPinpointDriver.EncoderDirection.FORWARD);  // Y (strafe) pod
        odo.resetPosAndIMU();   // keep the robot still
        sleep(300);

        telemetry.addLine("Ready - robot still, press play");
        telemetry.update();

        waitForStart();

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < TIMEOUT_SEC) {
            odo.update();
            Pose2D pose = odo.getPosition();
            double x = pose.getX(DistanceUnit.INCH);
            double error = DISTANCE_IN - x;

            if (Math.abs(error) < TOLERANCE_IN) break;

            double power = Math.max(-MAX_POWER, Math.min(MAX_POWER, error * KP));
            power = Math.signum(power) * Math.max(Math.abs(power), MIN_POWER);
            setPower(power);

            telemetry.addData("x (in)", "%.2f", x);
            telemetry.addData("y (in)", "%.2f", pose.getY(DistanceUnit.INCH));
            telemetry.addData("heading (deg)", "%.1f", pose.getHeading(AngleUnit.DEGREES));
            telemetry.update();
        }
        setPower(0);

        // Show the final reading so you can compare against a tape measure
        while (opModeIsActive()) {
            odo.update();
            telemetry.addData("Final x (in)", "%.2f", odo.getPosition().getX(DistanceUnit.INCH));
            telemetry.update();
        }
    }

    private void setPower(double p) {
        leftFront.setPower(p);
        rightFront.setPower(p);
        leftRear.setPower(p);
        rightRear.setPower(p);
    }
}