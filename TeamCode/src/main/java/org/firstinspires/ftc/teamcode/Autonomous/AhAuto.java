package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Subsystems.PollenShooter;

@Autonomous(name = "Alt Blue Tip", group = "Auto")
public class AhAuto extends LinearOpMode {

    private static final double COUNTS_PER_MOTOR_REV = 288.0;

    // For a 2:1 speed increase: wheel turns twice per motor revolution.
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

        PollenShooter pollenShooter =
                new PollenShooter(hardwareMap, "Pollen");

        Servo pollenGate = hardwareMap.get(Servo.class, "Gate");
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        IMU imu = hardwareMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot hubOrientation =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
                );

        imu.initialize(new IMU.Parameters(hubOrientation));
        pollenGate.setPosition(0.55);

        telemetry.addLine("AhAuto ready");
        telemetry.addData("Counts per inch", "%.2f", COUNTS_PER_INCH);
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            pollenShooter.stop();
            return;
        }

        sleep(500);
        runPollenShot(pollenShooter, pollenGate, battery);

        if (opModeIsActive()) {
            sleep(3000);
        }

        boolean pathComplete = opModeIsActive();

        if (pathComplete) {
            pathComplete = driveForwardInches(24, DRIVE_POWER, imu);
        }
        if (pathComplete) {
            pathComplete = turnLeftDegrees(90.0, imu);
        }
        if (pathComplete) {
            pathComplete = driveForwardInches(24, DRIVE_POWER, imu);
        }
        if (pathComplete) {
            pathComplete = turnLeftDegrees(-102, imu);
        }
        if (pathComplete) {
            pathComplete = driveForwardInches(86, DRIVE_POWER, imu);
        }
        if (pathComplete) {
            pathComplete = turnLeftDegrees(90, imu);
        }
        if (pathComplete) {
            pathComplete = driveForwardInches(32, DRIVE_POWER, imu);
        }

        if (!pathComplete && opModeIsActive()) {
            telemetry.addLine("Path stopped: a move did not reach its target");
            telemetry.update();
        }

        stopDrive();
        pollenShooter.stop();
        pollenGate.setPosition(0.55);
    }

    private void runPollenShot(
            PollenShooter shooter,
            Servo gate,
            VoltageSensor battery) {

        ElapsedTime shotTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();

        shotTimer.reset();
        loopTimer.reset();

        while (opModeIsActive() && shotTimer.seconds() < 6.0) {
            double elapsed = shotTimer.seconds();

            gate.setPosition(elapsed >= 2.0 ? 0.45 : 0.55);

            double dt = loopTimer.seconds();
            loopTimer.reset();

            shooter.update(true, battery.getVoltage(), dt);

            telemetry.addData("Pollen target RPM", PollenShooter.TARGET_RPM);
            telemetry.addData("Pollen measured RPM", shooter.getMeasuredRPM());
            telemetry.addData("Gate", elapsed >= 2.0 ? "Open" : "Center");
            telemetry.addData("Shot time", "%.1f sec", elapsed);
            telemetry.update();

            idle();
        }

        shooter.stop();
        gate.setPosition(0.55);
    }

    private boolean driveForwardInches(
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
            telemetry.addData("Hold heading", "%.1f", targetHeading);
            telemetry.addData("Current heading", "%.1f", currentHeading);
            telemetry.addData("Heading error", "%.1f", headingError);
            telemetry.addData("Correction", "%.3f", correction);
            telemetry.update();

            idle();
        }

        boolean reachedTarget =
                opModeIsActive()
                        && !anyDriveMotorOutsideDistanceTolerance();

        stopDrive();
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        return reachedTarget;
    }

    private boolean turnLeftDegrees(double degrees, IMU imu) {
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

        double finalError =
                getHeadingError(targetHeading, getHeading(imu));
        boolean reachedTarget =
                opModeIsActive()
                        && Math.abs(finalError) <= TURN_TOLERANCE_DEGREES;

        stopDrive();
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        return reachedTarget;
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

    private void setDriveMode(DcMotor.RunMode mode) {
        for (DcMotor motor : driveMotors) {
            motor.setMode(mode);
        }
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