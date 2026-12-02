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
 * RED side auto.
 *
 * Start: back against the audience-side wall (the wall the Red Garden sits on),
 * robot facing out into the field, centered between W and X.
 *
 * Field frame (set at start, from the robot's starting position):
 *   +x = forward (away from the wall)
 *   +y = left    (toward the red alliance wall and the Red Garden corner)
 *   heading 0 = facing out into the field, +90 deg = facing along the wall toward the garden
 *
 * Sequence: shoot loaded balls -> intake from the Red Garden -> park
 */
@Autonomous(name = "Auto Starting", group = "Linear Opmode")
public class AutoStarting extends LinearOpMode {

    // =============================================================================
    // Tuning constants (shooter/intake velocities are in encoder ticks per second)
    // =============================================================================
    // Same values as NewTeleOp
    private static final double POLLEN_TARGET_VELOCITY = 1800;
    private static final double NECTAR_TARGET_VELOCITY = 2200;
    private static final double VELOCITY_TOLERANCE = 50;   // "at speed" window

    private static final double INTAKE_SPEED = 2000;
    private static final double TRANSFER_SPEED = 2795.52;

    // Shooting
    private static final double SPINUP_TIMEOUT_SEC = 3.0;     // max wait for shooters to reach speed
    private static final double SHOOT_FEED_TIME_SEC = 4.0;    // how long to run transfer to empty the robot
    private static final double SHOOT_HEADING_RAD = Math.toRadians(0); // turn here before shooting (0 = no turn)

    // Odometry (drive encoders). Change these to match your chassis motors/wheels.
    private static final double TICKS_PER_REV = 537.7;        // goBILDA 312 RPM; edit for your motors
    private static final double GEAR_RATIO = 1.0;             // external gearing, if any
    private static final double WHEEL_DIAMETER_IN = 3.78;     // 96mm mecanum wheels
    private static final double STRAFE_CORRECTION = 1.1;      // strafing slips, tune this

    private static final double TICKS_PER_INCH =
            (TICKS_PER_REV * GEAR_RATIO) / (Math.PI * WHEEL_DIAMETER_IN);

    // Drive-to-point controller
    private static final double POSITION_KP = 0.06;           // power per inch of error
    private static final double HEADING_KP = 1.2;             // power per radian of error
    private static final double MAX_DRIVE_POWER = 0.6;
    private static final double INTAKE_DRIVE_POWER = 0.3;     // slow, so the intake can grab the pollen
    private static final double POSITION_TOLERANCE_IN = 1.0;
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(2);
    private static final double DRIVE_TIMEOUT_SEC = 5.0;      // safety: give up on a move after this long

    // Robot size (measure yours)
    private static final double ROBOT_LENGTH_IN = 18.0;       // front to back
    private static final double ROBOT_WIDTH_IN = 18.0;        // side to side

    // =============================================================================
    // Field positions (inches, in the start-relative frame described above)
    // =============================================================================
    // TODO: measure from the robot's start spot ALONG THE WALL to the red alliance wall.
    private static final double START_DISTANCE_TO_RED_WALL_IN = 60.0;

    private static final double WALL_CLEARANCE_IN = 6.0;      // step off the wall before turning
    private static final double WALL_GAP_IN = 1.0;            // gap between the robot and the wall while intaking
    // Center line for driving along the wall: robot starts with its back on the wall,
    // but when facing along the wall its SIDE is next to the wall instead.
    private static final double GARDEN_X_IN = (ROBOT_WIDTH_IN - ROBOT_LENGTH_IN) / 2.0 + WALL_GAP_IN;
    // Stop short of the pollen, then creep forward into them with the intake running.
    private static final double GARDEN_APPROACH_Y_IN = START_DISTANCE_TO_RED_WALL_IN - 30.0;
    private static final double GARDEN_END_Y_IN = START_DISTANCE_TO_RED_WALL_IN - (ROBOT_LENGTH_IN / 2.0) - 1.0;

    // TODO: set where you want to park (currently back at the start spot)
    private static final double PARK_X_IN = 0.0;
    private static final double PARK_Y_IN = 0.0;
    private static final double PARK_HEADING_RAD = Math.toRadians(0);

    // Chassis (same names as TeleOp)
    private DcMotor leftFront, rightFront, leftRear, rightRear;

    // Mechanisms (same names as TeleOp)
    private DcMotorEx pollenShooter, nectarShooter, intake, transfer;

    private IMU imu;

    // Robot pose on the field.
    // x = forward (in), y = left (in), heading = counterclockwise (radians)
    private double x = 0;
    private double y = 0;
    private double heading = 0;

    // Previous encoder readings, used to find how far each wheel moved
    private int lastLeftFront = 0;
    private int lastRightFront = 0;
    private int lastLeftRear = 0;
    private int lastRightRear = 0;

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

        telemetry.addLine("Ready - back on the wall, centered between W and X");
        telemetry.update();

        waitForStart();

        // =========================================================================
        // Auto sequence
        // =========================================================================
        shootLoadedBalls();
        intakeFromGarden();
        park();

        stopChassis();
        stopMechanisms();
    }

    // =============================================================================
    // Step 1: shoot everything we start with
    // =============================================================================
    private void shootLoadedBalls() {
        // Optional turn toward the hive (does nothing if SHOOT_HEADING_RAD is 0)
        driveTo(0, 0, SHOOT_HEADING_RAD, MAX_DRIVE_POWER);

        // Spin up shooters and wait until both are at speed (or we time out)
        pollenShooter.setVelocity(POLLEN_TARGET_VELOCITY);
        nectarShooter.setVelocity(NECTAR_TARGET_VELOCITY);

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < SPINUP_TIMEOUT_SEC) {
            boolean pollenAtSpeed =
                    Math.abs(POLLEN_TARGET_VELOCITY - pollenShooter.getVelocity()) < VELOCITY_TOLERANCE;
            boolean nectarAtSpeed =
                    Math.abs(NECTAR_TARGET_VELOCITY - nectarShooter.getVelocity()) < VELOCITY_TOLERANCE;
            if (pollenAtSpeed && nectarAtSpeed) break;

            telemetry.addData("Step", "Spinning up canons");
            telemetry.addData("Pollen Current (tps)", "%.0f", pollenShooter.getVelocity());
            telemetry.addData("Nectar Current (tps)", "%.0f", nectarShooter.getVelocity());
            telemetry.update();
        }

        // Feed balls into the shooters
        intake.setVelocity(INTAKE_SPEED);
        transfer.setVelocity(TRANSFER_SPEED);

        timer.reset();
        while (opModeIsActive() && timer.seconds() < SHOOT_FEED_TIME_SEC) {
            telemetry.addData("Step", "Shooting");
            telemetry.addData("Pollen Current (tps)", "%.0f", pollenShooter.getVelocity());
            telemetry.addData("Nectar Current (tps)", "%.0f", nectarShooter.getVelocity());
            telemetry.update();
        }

        stopMechanisms();
    }

    // =============================================================================
    // Step 2: drive along the wall into the Red Garden with the intake running
    // =============================================================================
    private void intakeFromGarden() {
        // Step off the wall so we can turn without scraping it
        driveTo(WALL_CLEARANCE_IN, 0, 0, MAX_DRIVE_POWER);

        // Move toward the garden corner and turn to face along the wall
        driveTo(GARDEN_X_IN, GARDEN_APPROACH_Y_IN, Math.toRadians(90), MAX_DRIVE_POWER);

        // Creep forward into the pollen with the intake on
        intake.setVelocity(INTAKE_SPEED);
        driveTo(GARDEN_X_IN, GARDEN_END_Y_IN, Math.toRadians(90), INTAKE_DRIVE_POWER);

        // Give the intake a moment to finish pulling the last one in
        sleep(500);
        intake.setVelocity(0);
    }

    // =============================================================================
    // Step 3: park
    // =============================================================================
    private void park() {
        driveTo(PARK_X_IN, PARK_Y_IN, PARK_HEADING_RAD, MAX_DRIVE_POWER);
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

        // Heading comes straight from the IMU (more accurate than wheels)
        heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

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
            double headingError = angleWrap(targetHeading - heading);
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

    private void stopMechanisms() {
        pollenShooter.setVelocity(0);
        nectarShooter.setVelocity(0);
        intake.setVelocity(0);
        transfer.setVelocity(0);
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