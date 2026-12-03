package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * RED side auto: shoot, get garden, shoot again (to tip the hive), park.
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
    // Same values as NewTeleOp
    private static final double POLLEN_TARGET_VELOCITY = 1800;
    private static final double NECTAR_TARGET_VELOCITY = 2200;

    private static final double INTAKE_SPEED = 2000;
    private static final double TRANSFER_SPEED = 2795.52;

    // Timing (seconds)
    private static final double TURRET_SPINUP_SEC = 3.0;   // turrets on, wait before feeding
    private static final double FIRST_SHOT_SEC = 2.0;      // transfer + intake feeding the first shots
    private static final double SECOND_SHOT_SEC = 3.0;     // transfer feeding the second shots

    // Odometry (drive encoders). Change these to match your chassis motors/wheels.
    private static final double TICKS_PER_REV = 537.7;     // goBILDA 312 RPM; edit for your motors
    private static final double GEAR_RATIO = 1.0;          // external gearing, if any
    private static final double WHEEL_DIAMETER_IN = 3.78;  // 96mm mecanum wheels
    private static final double STRAFE_CORRECTION = 1.1;   // strafing slips, tune this

    private static final double TICKS_PER_INCH =
            (TICKS_PER_REV * GEAR_RATIO) / (Math.PI * WHEEL_DIAMETER_IN);

    // Drive-to-point controller
    private static final double POSITION_KP = 0.06;        // power per inch of error
    private static final double HEADING_KP = 1.2;          // power per radian of error
    private static final double MAX_DRIVE_POWER = 0.6;
    private static final double INTAKE_DRIVE_POWER = 0.4;  // slower, so the intake can grab the pollen
    private static final double POSITION_TOLERANCE_IN = 1.0;
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(2);
    private static final double DRIVE_TIMEOUT_SEC = 6.0;   // safety: give up on a move after this long

    // Chassis (same names as TeleOp)
    private DcMotor leftFront, rightFront, leftRear, rightRear;

    // Mechanisms (same names as TeleOp)
    private DcMotorEx pollenShooter, nectarShooter, intake, transfer;

    private IMU imu;

    // Robot pose measured by odometry.
    // x = forward (in), y = left (in), heading = counterclockwise (radians).
    // Heading is CONTINUOUS (it keeps counting past 180 deg instead of wrapping),
    // so "turn 180 counterclockwise" always goes counterclockwise.
    private double x = 0;
    private double y = 0;
    private double heading = 0;
    private double lastYaw = 0;

    // Previous encoder readings, used to find how far each wheel moved
    private int lastLeftFront = 0;
    private int lastRightFront = 0;
    private int lastLeftRear = 0;
    private int lastRightRear = 0;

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

        // Reset encoders once, then read them without using the motor's own PID.
        DcMotor[] chassisMotors = {leftFront, rightFront, leftRear, rightRear};
        for (DcMotor m : chassisMotors) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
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

        // ---------------- IMU ----------------
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,     // match your hub mounting
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        imu.resetYaw();
        lastYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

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
        stepName = "Forward 20 + spin 180";
        move(20, 0, 180, MAX_DRIVE_POWER);

        // ---- 3. Drive 27" to the right ----
        stepName = "Right 27";
        move(0, -27, 0, MAX_DRIVE_POWER);

        // ---- 4. Intake + turrets on, drive 20" forward into the garden ----
        stepName = "Garden intake";
        intakeOn();
        turretsOn();
        move(20, 0, 0, INTAKE_DRIVE_POWER);

        // ---- 5. Back 5" and left 5" (diagonal) while spinning another 180 CCW ----
        stepName = "Diagonal + spin 180";
        move(-5, 5, 180, MAX_DRIVE_POWER);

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
        // Rotate the robot-relative offset into field coordinates using the
        // heading the robot has at the START of this move.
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
            telemetry.addData("Step", stepName);
            telemetry.addData("Waiting", "%.1f / %.1f s", timer.seconds(), seconds);
            telemetry.update();
        }
    }

    // =============================================================================
    // Odometry: call every loop to update x, y, heading
    // =============================================================================
    private void updateOdometry() {
        int currentLeftFront = leftFront.getCurrentPosition();
        int currentRightFront = rightFront.getCurrentPosition();
        int currentLeftRear = leftRear.getCurrentPosition();
        int currentRightRear = rightRear.getCurrentPosition();

        // How far each wheel moved since the last loop (ticks)
        double deltaLeftFront = currentLeftFront - lastLeftFront;
        double deltaRightFront = currentRightFront - lastRightFront;
        double deltaLeftRear = currentLeftRear - lastLeftRear;
        double deltaRightRear = currentRightRear - lastRightRear;

        lastLeftFront = currentLeftFront;
        lastRightFront = currentRightFront;
        lastLeftRear = currentLeftRear;
        lastRightRear = currentRightRear;

        // Robot-relative movement in inches
        double deltaForward = (deltaLeftFront + deltaRightFront + deltaLeftRear + deltaRightRear)
                / 4.0 / TICKS_PER_INCH;
        double deltaLeft = (-deltaLeftFront + deltaRightFront + deltaLeftRear - deltaRightRear)
                / 4.0 / TICKS_PER_INCH * STRAFE_CORRECTION;

        // Heading comes straight from the IMU (more accurate than wheels).
        // The IMU wraps at +/-180 deg, so add up the small changes to keep a
        // continuous heading that can go past 180 (e.g. 360 after two full spins).
        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        heading += angleWrap(yaw - lastYaw);
        lastYaw = yaw;

        // Rotate robot-relative movement into field coordinates
        x += deltaForward * Math.cos(heading) - deltaLeft * Math.sin(heading);
        y += deltaForward * Math.sin(heading) + deltaLeft * Math.cos(heading);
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