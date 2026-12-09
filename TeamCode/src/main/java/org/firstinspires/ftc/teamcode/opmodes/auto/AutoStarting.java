package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * RED side auto: shoot, get garden, shoot again (to tip the hive), park.
 * Odometry: goBILDA Pinpoint (replaces drive-encoder odometry + hub IMU).
 *
 * Uses the Pinpoint driver built into the FTC SDK (com.qualcomm.hardware.gobilda),
 * so there is no driver file to copy into teamcode.
 *
 * Start: back against the wall, facing out into the field.
 *
 * Every move is RELATIVE TO THE ROBOT at the moment the move starts:
 *   move(forward, left, turnDegrees, maxPower)
 *   forward: + = forward, - = backward   (inches)
 *   left:    + = left,    - = right      (inches)
 *   turnDegrees: + = counterclockwise, - = clockwise
 */
@Autonomous(name = "Auto Starting", group = "Linear Opmode")
public class AutoStarting extends LinearOpMode {

    // =============================================================================
    // Tuning constants (velocities are in encoder ticks per second)
    // =============================================================================
    private static final double POLLEN_TARGET_VELOCITY = 1800;
    private static final double NECTAR_TARGET_VELOCITY = 2200;

    private static final double INTAKE_SPEED = 2000;
    private static final double TRANSFER_SPEED = 2795.52;

    // Timing (seconds)
    private static final double TURRET_SPINUP_SEC = 3.0;
    private static final double FIRST_SHOT_SEC = 2.0;
    private static final double SECOND_SHOT_SEC = 3.0;

    // ---------------- Pinpoint setup (MEASURE AND EDIT THESE) ----------------
    // Name of the Pinpoint in the Robot Configuration
    private static final String PINPOINT_NAME = "pinpoint";
    // X pod (forward-facing pod, measures forward/back travel):
    //   offset SIDEWAYS from the robot's center of rotation. Left of center = positive.
    private static final double X_POD_OFFSET_MM = 0;
    // Y pod (sideways-facing pod, measures strafe travel):
    //   offset FORWARD from the robot's center of rotation. Forward of center = positive.
    private static final double Y_POD_OFFSET_MM = -127;

    // Drive-to-point controller
    private static final double POSITION_KP = 0.06;        // power per inch of error
    private static final double HEADING_KP = 1.2;          // power per radian of error
    private static final double MAX_DRIVE_POWER = 0.6;
    private static final double INTAKE_DRIVE_POWER = 0.4;  // slower, so the intake can grab the pollen
    private static final double POSITION_TOLERANCE_IN = 1.0;
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(2);
    private static final double DRIVE_TIMEOUT_SEC = 6.0;

    // Chassis (same names as TeleOp)
    private DcMotor leftFront, rightFront, leftRear, rightRear;

    // Mechanisms (same names as TeleOp)
    private DcMotorEx pollenShooter, nectarShooter, intake, transfer;

    private GoBildaPinpointDriver odo;

    // Robot pose from the Pinpoint.
    // x = forward (in), y = left (in), heading = counterclockwise (radians).
    // Heading is CONTINUOUS (keeps counting past 180 deg instead of wrapping),
    // so "turn 180 counterclockwise" always goes counterclockwise.
    private double x = 0;
    private double y = 0;
    private double heading = 0;
    private double lastPinpointHeading = 0;

    // Where the robot is SUPPOSED to be after each move. move() adds to these,
    // so small errors in one move don't pile up into the next one.
    private double commandedX = 0;
    private double commandedY = 0;
    private double commandedHeading = 0;

    private String stepName = "";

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

        // Drive encoders are no longer used for position (the Pinpoint does that).
        DcMotor[] chassisMotors = {leftFront, rightFront, leftRear, rightRear};
        for (DcMotor m : chassisMotors) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // ---------------- Shooters ----------------
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollen_shooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectar_shooter");

        pollenShooter.setDirection(DcMotor.Direction.FORWARD);
        nectarShooter.setDirection(DcMotor.Direction.FORWARD);

        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        nectarShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // ---------------- Intake ----------------
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotor.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---------------- Transfer ----------------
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

        // ---------------- goBILDA Pinpoint ----------------
        odo = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        // Pod offsets from the robot's center of rotation
        odo.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);

        // Match the pods you bought: goBILDA_4_BAR_POD or goBILDA_SWINGARM_POD
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        // Both should INCREASE when the robot moves forward (X pod) / left (Y pod).
        // If x or y counts the wrong way in telemetry, flip FORWARD <-> REVERSED here.
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,   // X (forward) pod
                GoBildaPinpointDriver.EncoderDirection.FORWARD);  // Y (strafe) pod

        // Zero the position and calibrate the Pinpoint's IMU.
        // KEEP THE ROBOT STILL during this (takes about a quarter second).
        odo.resetPosAndIMU();

        telemetry.addLine("Pinpoint calibrating - keep the robot still");
        telemetry.update();
        sleep(300);

        odo.update();
        lastPinpointHeading = odo.getPosition().getHeading(AngleUnit.RADIANS);

        telemetry.addLine("Ready - back on the wall, facing the field");
        telemetry.update();

        waitForStart();

        // =========================================================================
        // AUTO SEQUENCE
        // =========================================================================

        // ---- 1. Shoot the loaded balls ----
        stepName = "Shoot 1";
        turretsOn();
        waitSeconds(TURRET_SPINUP_SEC);
        intakeOn();
        transferOn();
        waitSeconds(FIRST_SHOT_SEC);
        stopMechanisms();

        // ---- 2. Drive up 20" while spinning 180 counterclockwise ----
        stepName = "Forward 20";
        move(15, 0, 0, MAX_DRIVE_POWER);

        stepName = "Turn 180";
        move(0,0,180, MAX_DRIVE_POWER);

        // ---- 3. Drive 27" to the right ----
        stepName = "Right 27";
        move(0, -27, 0, MAX_DRIVE_POWER);

        // ---- 4. Intake + turrets on, drive 20" forward into the garden ----
        stepName = "Garden intake";
        intakeOn();
        turretsOn();
        move(15, 0, 0, INTAKE_DRIVE_POWER);

        // ---- 5. Back 5" and left 5" (diagonal) while spinning another 180 CCW ----
        stepName = "Diagonal";
        move(-5, 5, 0, MAX_DRIVE_POWER);

        stepName = "spin 180";
        move(0,0,180,MAX_DRIVE_POWER);

        // ---- 6. Right 22", then back 5" ----
        stepName = "Right 22";
        move(0, -22, 0, MAX_DRIVE_POWER);
        stepName = "Back 5";
        move(-5, 0, 0, MAX_DRIVE_POWER);

        // ---- 7. Shoot again (intake and turrets are already on) ----
        stepName = "Shoot 2";
        transferOn();
        waitSeconds(SECOND_SHOT_SEC);
        stopMechanisms();

        // ---- 8. Park: left 24", forward 74", left 24" ----
        stepName = "Park: left 24";
        move(0, 24, 0, MAX_DRIVE_POWER);
        stepName = "Park: forward 74";
        move(74, 0, 0, MAX_DRIVE_POWER);
        stepName = "Park: left 24";
        move(0, 24, 0, MAX_DRIVE_POWER);

        stopChassis();
        stopMechanisms();
    }

    // =============================================================================
    // Move relative to the robot's current (commanded) position and facing.
    //   forwardIn:   + forward, - backward (inches)
    //   leftIn:      + left,    - right    (inches)
    //   turnDegrees: + counterclockwise, - clockwise
    // The robot drives and turns at the same time.
    // =============================================================================
    private void move(double forwardIn, double leftIn, double turnDegrees, double maxPower) {
        double cosH = Math.cos(commandedHeading);
        double sinH = Math.sin(commandedHeading);

        commandedX += forwardIn * cosH - leftIn * sinH;
        commandedY += forwardIn * sinH + leftIn * cosH;
        commandedHeading += Math.toRadians(turnDegrees);

        driveTo(commandedX, commandedY, commandedHeading, maxPower);
    }

    // =============================================================================
    // Mechanism helpers ("turrets" = the pollen and nectar canons from TeleOp)
    // =============================================================================
    private void turretsOn() {
        pollenShooter.setVelocity(POLLEN_TARGET_VELOCITY);
        nectarShooter.setVelocity(NECTAR_TARGET_VELOCITY);
    }

    private void intakeOn() {
        intake.setVelocity(INTAKE_SPEED);
    }

    private void transferOn() {
        transfer.setVelocity(TRANSFER_SPEED);
    }

    private void stopMechanisms() {
        pollenShooter.setVelocity(0);
        nectarShooter.setVelocity(0);
        intake.setVelocity(0);
        transfer.setVelocity(0);
    }

    private void waitSeconds(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            odo.update();   // keep the Pinpoint data fresh
            telemetry.addData("Step", stepName);
            telemetry.addData("Waiting", "%.1f / %.1f s", timer.seconds(), seconds);
            telemetry.update();
        }
    }

    // =============================================================================
    // Odometry: call every loop to update x, y, heading (from the Pinpoint)
    // =============================================================================
    private void updateOdometry() {
        odo.update();

        // Pinpoint X = forward, Y = left, heading = counterclockwise: same
        // convention as the rest of this file, so no conversion is needed.
        Pose2D pose = odo.getPosition();
        x = pose.getX(DistanceUnit.INCH);
        y = pose.getY(DistanceUnit.INCH);

        // The Pinpoint heading wraps at +/-180 deg. Add up the small changes to keep
        // a continuous heading that can go past 180 (e.g. 360 after two full spins).
        double pinpointHeading = pose.getHeading(AngleUnit.RADIANS);
        heading += angleWrap(pinpointHeading - lastPinpointHeading);
        lastPinpointHeading = pinpointHeading;
    }

    // =============================================================================
    // Drive to a field position (inches) and heading (radians). Blocks until there
    // (or until DRIVE_TIMEOUT_SEC runs out, so a stuck move can't freeze the auto).
    // =============================================================================
    private void driveTo(double targetX, double targetY, double targetHeading, double maxPower) {
        ElapsedTime moveTimer = new ElapsedTime();

        while (opModeIsActive() && moveTimer.seconds() < DRIVE_TIMEOUT_SEC) {
            updateOdometry();

            double errorX = targetX - x;
            double errorY = targetY - y;
            // No wrapping here on purpose: the sign tells the robot which way to spin.
            double headingError = targetHeading - heading;
            double distance = Math.hypot(errorX, errorY);

            if (distance < POSITION_TOLERANCE_IN && Math.abs(headingError) < HEADING_TOLERANCE_RAD) {
                break;
            }

            // Convert field error into robot-relative error
            double errorForward = errorX * Math.cos(heading) + errorY * Math.sin(heading);
            double errorLeft = -errorX * Math.sin(heading) + errorY * Math.cos(heading);

            // Same variable names and sign meaning as TeleOp:
            // drive = forward, strafe = RIGHT, turn = CLOCKWISE
            // (odometry uses left/counterclockwise, so strafe and turn are negated)
            double drive = clip(errorForward * POSITION_KP, maxPower);
            double strafe = clip(-errorLeft * POSITION_KP, maxPower);
            double turn = clip(-headingError * HEADING_KP, maxPower);

            setChassisPower(drive, strafe, turn);

            telemetry.addData("Step", stepName);
            telemetry.addData("Pose", "x=%.1f y=%.1f heading=%.0f deg", x, y, Math.toDegrees(heading));
            telemetry.addData("Target", "x=%.1f y=%.1f heading=%.0f deg",
                    targetX, targetY, Math.toDegrees(targetHeading));
            telemetry.update();
        }
        stopChassis();
    }

    // =============================================================================
    // Chassis (mecanum, normalized) - identical math to the TeleOp
    // =============================================================================
    private void setChassisPower(double drive, double strafe, double turn) {
        double lf = drive + strafe + turn;
        double rf = drive - strafe - turn;
        double lr = drive - strafe + turn;
        double rr = drive + strafe - turn;

        double max = Math.max(1.0,
                Math.max(Math.abs(lf),
                        Math.max(Math.abs(rf),
                                Math.max(Math.abs(lr), Math.abs(rr)))));

        leftFront.setPower(lf / max);
        rightFront.setPower(rf / max);
        leftRear.setPower(lr / max);
        rightRear.setPower(rr / max);
    }

    private void stopChassis() {
        setChassisPower(0, 0, 0);
    }

    // =============================================================================
    // Helpers
    // =============================================================================
    private double clip(double value, double maxPower) {
        return Math.max(-maxPower, Math.min(maxPower, value));
    }

    private double angleWrap(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}