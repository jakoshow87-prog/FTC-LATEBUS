package org.firstinspires.ftc.teamcode.TestModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "EncoderCorner", group = "TestAuto")
public class EncoderCorner extends LinearOpMode {

    // Verify these match your drive motors, gearing, and wheels.
    private static final double COUNTS_PER_MOTOR_REV = 288.0;
    private static final double DRIVE_GEAR_REDUCTION = 0.5;
    private static final double WHEEL_DIAMETER_INCHES = 4.0;
    private static final double COUNTS_PER_INCH =
            COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION
                    / (Math.PI * WHEEL_DIAMETER_INCHES);

    // Calibrate separately for your robot's mecanum wheels.
    private static final double STRAFE_MULTIPLIER = 1.0;

    private static final double DRIVE_POWER = 0.65;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private DcMotor[] motors;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        motors = new DcMotor[] {
                frontLeft, frontRight, backLeft, backRight
        };

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotor motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        telemetry.addLine("CornerPark ready");
        telemetry.addData("Counts per inch", "%.2f", COUNTS_PER_INCH);
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // Add, remove, or reorder these calls to build your route.
            driveDistance(24.0, DRIVE_POWER);  // Forward 24 inches

            // strafeDistance(12.0, 0.50);     // Strafe right 12 inches
            // driveDistance(-8.0, DRIVE_POWER); // Backward 8 inches
            // strafeDistance(-6.0, 0.50);     // Strafe left 6 inches
        }

        stopMotors();
    }

    /**
     * Positive inches drives forward; negative inches drives backward.
     */
    private void driveDistance(double inches, double power) {
        int counts = (int) (inches * COUNTS_PER_INCH);

        int[] wheelDeltas = {
                counts, counts, counts, counts
        };

        runToPosition(wheelDeltas, Math.abs(inches), power);
    }

    /**
     * Positive inches strafes right; negative inches strafes left.
     * Adjust STRAFE_MULTIPLIER if measured strafe distance is off.
     */
    private void strafeDistance(double inches, double power) {
        int counts = (int) (
                inches * COUNTS_PER_INCH * STRAFE_MULTIPLIER
        );

        // Mecanum strafe pattern: FL/BR one direction, FR/BL the other.
        int[] wheelDeltas = {
                counts, -counts, -counts, counts
        };

        runToPosition(wheelDeltas, Math.abs(inches), power);
    }

    private void runToPosition(
            int[] wheelDeltas,
            double distanceInches,
            double power) {

        for (int i = 0; i < motors.length; i++) {
            motors[i].setTargetPosition(
                    motors[i].getCurrentPosition() + wheelDeltas[i]
            );
            motors[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motors[i].setPower(Math.abs(power));
        }

        double timeoutSeconds = Math.max(
                3.0,
                distanceInches / 4.0 + 2.0
        );
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()
                && anyMotorBusy()
                && timer.seconds() < timeoutSeconds) {
            telemetry.addData("Move distance", "%.1f in", distanceInches);
            telemetry.addData("FL", frontLeft.getCurrentPosition());
            telemetry.addData("FR", frontRight.getCurrentPosition());
            telemetry.addData("BL", backLeft.getCurrentPosition());
            telemetry.addData("BR", backRight.getCurrentPosition());
            telemetry.update();
            idle();
        }

        stopMotors();

        for (DcMotor motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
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