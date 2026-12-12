package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "Flower Park", group = "Auto")
public class FlAuto extends LinearOpMode {

    private static final double COUNTS_PER_MOTOR_REV = 288.0;
    private static final double DRIVE_GEAR_REDUCTION = 0.5;
    private static final double WHEEL_DIAMETER_INCHES = 4.0;
    private static final double COUNTS_PER_INCH =
            COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION
                    / (Math.PI * WHEEL_DIAMETER_INCHES);

    private static final double DRIVE_POWER = 0.85;
    private static final double DISTANCE_TOLERANCE_INCHES = 1.0;

    private static final double MAX_TURN_POWER = 0.35;
    private static final double MIN_TURN_POWER = 0.08;
    private static final double TURN_KP = 0.012;
    private static final double TURN_TOLERANCE_DEGREES = 2.0;

    private static final double HEADING_KP = 0.05;
    private static final double MAX_HEADING_CORRECTION = 0.25;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private DcMotor[] driveMotors;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        driveMotors = new DcMotor[] {
                frontLeft, frontRight, backLeft, backRight
        };

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotor motor : driveMotors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        IMU imu = hardwareMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot hubOrientation =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
                );

        imu.initialize(new IMU.Parameters(hubOrientation));

        telemetry.addLine("Flower Park ready");
        telemetry.addData("Counts per inch", "%.2f", COUNTS_PER_INCH);
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            stopDrive();
            return;
        }

        driveForwardInches(24, DRIVE_POWER, imu);

        if (opModeIsActive()) {
            turnLeftDegrees(-90.0, imu);
        }

        if (opModeIsActive()) {
            driveForwardInches(54, DRIVE_POWER, imu);
        }

        stopDrive();
    }

    private void driveForwardInches(
            double inches,
            double power,
            IMU imu) {

        int moveCounts = (int) (inches * COUNTS_PER_INCH);
        double targetHeading = getHeading(imu);

        for (DcMotor motor : driveMotors) {
            motor.setTargetPosition(motor.getCurrentPosition() + moveCounts);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        double basePower = Math.abs(power);
        ElapsedTime timer = new ElapsedTime();
        double timeoutSeconds = Math.max(5.0, Math.abs(inches) / 8.0 + 3.0);

        while (opModeIsActive()
                && anyDriveMotorOutsideDistanceTolerance()
                && timer.seconds() < timeoutSeconds) {

            double currentHeading = getHeading(imu);
            double headingError =
                    getHeadingError(targetHeading, currentHeading);

            double correction = HEADING_KP * headingError;
            correction = Math.max(
                    -MAX_HEADING_CORRECTION,
                    Math.min(MAX_HEADING_CORRECTION, correction)
            );

            double leftPower = clipPower(basePower - correction);
            double rightPower = clipPower(basePower + correction);

            frontLeft.setPower(leftPower);
            backLeft.setPower(leftPower);
            frontRight.setPower(rightPower);
            backRight.setPower(rightPower);

            telemetry.addData("Drive target", "%.1f inches", inches);
            telemetry.addData(
                    "Distance tolerance",
                    "%.1f inches",
                    DISTANCE_TOLERANCE_INCHES
            );
            telemetry.addData("Hold heading", "%.1f", targetHeading);
            telemetry.addData("Current heading", "%.1f", currentHeading);
            telemetry.addData("Heading error", "%.1f", headingError);
            telemetry.addData("Correction", "%.3f", correction);
            telemetry.update();

            idle();
        }

        stopDrive();

        for (DcMotor motor : driveMotors) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private void turnLeftDegrees(double degrees, IMU imu) {
        imu.resetYaw();
        double targetHeading = degrees;
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < 5.0) {
            double heading = getHeading(imu);
            double error = getHeadingError(targetHeading, heading);

            if (Math.abs(error) <= TURN_TOLERANCE_DEGREES) {
                break;
            }

            double turnMagnitude = Math.abs(error) * TURN_KP;
            turnMagnitude = Math.max(
                    MIN_TURN_POWER,
                    Math.min(MAX_TURN_POWER, turnMagnitude)
            );

            double turn = Math.copySign(turnMagnitude, error);

            frontLeft.setPower(-turn);
            frontRight.setPower(turn);
            backLeft.setPower(-turn);
            backRight.setPower(turn);

            telemetry.addData("Target heading", "%.1f", targetHeading);
            telemetry.addData("Current heading", "%.1f", heading);
            telemetry.addData("Heading error", "%.1f", error);
            telemetry.addData("Turn power", "%.3f", turnMagnitude);
            telemetry.update();

            idle();
        }

        stopDrive();

        for (DcMotor motor : driveMotors) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private boolean anyDriveMotorOutsideDistanceTolerance() {
        int toleranceCounts =
                (int) Math.ceil(
                        DISTANCE_TOLERANCE_INCHES * COUNTS_PER_INCH
                );

        for (DcMotor motor : driveMotors) {
            int remainingCounts =
                    Math.abs(
                            motor.getTargetPosition()
                                    - motor.getCurrentPosition()
                    );

            if (remainingCounts > toleranceCounts) {
                return true;
            }
        }

        return false;
    }

    private double getHeading(IMU imu) {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private double getHeadingError(double target, double current) {
        double error = target - current;

        while (error > 180.0) {
            error -= 360.0;
        }
        while (error < -180.0) {
            error += 360.0;
        }

        return error;
    }

    private double clipPower(double power) {
        return Math.max(0.0, Math.min(1.0, power));
    }

    private void stopDrive() {
        if (driveMotors == null) {
            return;
        }

        for (DcMotor motor : driveMotors) {
            motor.setPower(0.0);
        }
    }
}