package org.firstinspires.ftc.teamcode.TestModes;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "EncoderIMUCorner", group = "TestAuto")
public class EncoderIMUCorner extends LinearOpMode {

    // Confirm these match your drivetrain.
    private static final double COUNTS_PER_MOTOR_REV = 288.0;
    private static final double DRIVE_GEAR_REDUCTION = 0.5;
    private static final double WHEEL_DIAMETER_INCHES = 4.0;
    private static final double COUNTS_PER_INCH =
            COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION
                    / (Math.PI * WHEEL_DIAMETER_INCHES);

    private static final double STRAFE_MULTIPLIER = 1.0;
    private static final double DRIVE_POWER = 0.65;

    private static final double TURN_KP = 0.012;
    private static final double TURN_TOLERANCE_DEGREES = 2.0;
    private static final double MIN_TURN_POWER = 0.10;
    private static final double TURN_TIMEOUT_SECONDS = 5.0;

    private DcMotor[] motors;
    private IMU imu;

    @Override
    public void runOpMode() {
        motors = new DcMotor[] {
                hardwareMap.get(DcMotor.class, "frontLeft"),
                hardwareMap.get(DcMotor.class, "frontRight"),
                hardwareMap.get(DcMotor.class, "backLeft"),
                hardwareMap.get(DcMotor.class, "backRight")
        };

        motors[0].setDirection(DcMotor.Direction.REVERSE);
        motors[3].setDirection(DcMotor.Direction.REVERSE);

        for (DcMotor motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        imu = hardwareMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot hubOrientation =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                );
        imu.initialize(new IMU.Parameters(hubOrientation));

        telemetry.addLine("EncoderCorner ready");
        telemetry.addData("Counts per inch", "%.2f", COUNTS_PER_INCH);
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            imu.resetYaw();

            // forward inches, strafe inches, power
            moveRobot(24, 0, DRIVE_POWER); // Forward 24 inches
            turnToHeading(90, 0.35);      // Turn left to 90 degrees

            // Add more commands here:
            // moveRobot(0, 12, 0.50);     // Strafe right 12 inches
            // moveRobot(-8, 0, DRIVE_POWER);
            // turnToHeading(0, 0.35);
        }

        stopMotors();
    }

    private void moveRobot(
            double forwardInches,
            double strafeInches,
            double power) {

        int forwardCounts =
                (int) (forwardInches * COUNTS_PER_INCH);
        int strafeCounts =
                (int) (strafeInches * COUNTS_PER_INCH
                        * STRAFE_MULTIPLIER);

        // Wheel order: front-left, front-right, back-left, back-right.
        int[] wheelDeltas = {
                forwardCounts + strafeCounts,
                forwardCounts - strafeCounts,
                forwardCounts - strafeCounts,
                forwardCounts + strafeCounts
        };

        for (int i = 0; i < motors.length; i++) {
            motors[i].setTargetPosition(
                    motors[i].getCurrentPosition() + wheelDeltas[i]
            );
            motors[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motors[i].setPower(Math.abs(power));
        }

        int largestMove = 0;
        for (int delta : wheelDeltas) {
            largestMove = Math.max(largestMove, Math.abs(delta));
        }

        double timeoutSeconds = Math.max(
                3.0,
                largestMove / COUNTS_PER_INCH / 4.0 + 2.0
        );
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()
                && anyMotorBusy()
                && timer.seconds() < timeoutSeconds) {
            telemetry.addData("Forward", "%.1f in", forwardInches);
            telemetry.addData("Strafe", "%.1f in", strafeInches);
            telemetry.addData("FL / FR",
                    "%d / %d",
                    motors[0].getCurrentPosition(),
                    motors[1].getCurrentPosition());
            telemetry.addData("BL / BR",
                    "%d / %d",
                    motors[2].getCurrentPosition(),
                    motors[3].getCurrentPosition());
            telemetry.update();
            idle();
        }

        stopMotors();

        for (DcMotor motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private void turnToHeading(double targetDegrees, double maxPower) {
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()
                && timer.seconds() < TURN_TIMEOUT_SECONDS) {
            double currentHeading = getHeading();
            double error = wrapDegrees(targetDegrees - currentHeading);

            telemetry.addData("Heading", "%.1f°", currentHeading);
            telemetry.addData("Target", "%.1f°", targetDegrees);
            telemetry.addData("Turn error", "%.1f°", error);
            telemetry.update();

            if (Math.abs(error) <= TURN_TOLERANCE_DEGREES) {
                break;
            }

            double turnPower = Math.min(
                    maxPower,
                    Math.max(MIN_TURN_POWER,
                            Math.abs(error) * TURN_KP)
            );
            double turn = Math.signum(error) * turnPower;

            // Positive heading error commands a left turn.
            motors[0].setPower(-turn); // front-left
            motors[1].setPower(turn);  // front-right
            motors[2].setPower(-turn); // back-left
            motors[3].setPower(turn);  // back-right

            idle();
        }

        stopMotors();
    }

    private double getHeading() {
        return imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.DEGREES);
    }

    private double wrapDegrees(double degrees) {
        while (degrees > 180.0) {
            degrees -= 360.0;
        }
        while (degrees <= -180.0) {
            degrees += 360.0;
        }
        return degrees;
    }

    private boolean anyMotorBusy() {
        for (DcMotor motor : motors) {
            if (motor.isBusy()) {
                return true;
            }
        }
        return false;
    }

    private void stopMotors() {
        for (DcMotor motor : motors) {
            motor.setPower(0.0);
        }
    }
}