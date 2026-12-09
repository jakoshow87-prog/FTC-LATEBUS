package org.firstinspires.ftc.teamcode.TestModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
// tahia and daisy telop
@TeleOp(name = "TDTelop", group = "TeleOp")
public class TDTelop extends LinearOpMode {
    private static final String FRONT_LEFT_NAME = "fl";
    private static final String FRONT_RIGHT_NAME = "fr";
    private static final String BACK_LEFT_NAME = "bl";
    private static final String BACK_RIGHT_NAME = "br";
    private static final String INTAKE_NAME = "intake";
    private static final String FLYWHEEL_NAME = "shooter";

    private static final double INTAKE_POWER = 0.90;
    private static final double FLYWHEEL_TARGET_RPM = 2200.0000;

    // HD Hex encoder and gearing: 4:1 reduction, 2 1/3:1 speed-up.
    private static final double MOTOR_TICKS_PER_REV = 28.0000;
    private static final double MOTOR_TO_FLYWHEEL_RATIO = 3.6100 / (7.0000 / 3.0000);
    private static final double TICKS_PER_FLYWHEEL_REV =
            MOTOR_TICKS_PER_REV * MOTOR_TO_FLYWHEEL_RATIO;

    // Custom PID gains; output is motor power and error is in RPM.
    // These are starting values and need tuning
    private static final double PID_P = 0.00065000;
    private static final double PID_I = 0.000000;
    private static final double PID_D = 0.00000;
    // Approximate feed-forward based on the HD Hex free speed and gear ratio.
    private static final double FLYWHEEL_KF = 0.0002800;
    private static final double MAX_INTEGRAL = 30000.000;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        DcMotor backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);
        DcMotor intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);

        flywheel.setDirection(DcMotor.Direction.REVERSE);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Custom PID sets power directly, does not enable the hub velocity loop.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setPower(0.0);

        telemetry.addLine("Left stick: forward/back and strafe; right stick: rotate.");
        telemetry.addLine("Right trigger: intake forward; left trigger: intake reverse.");
        telemetry.addLine("A toggles flywheel speed control; gamepad 1 Start turns it off.");
        telemetry.update();

        waitForStart();

        boolean flywheelEnabled = false;
        boolean previousA = false;
        boolean previousStart = false;
        double integral = 0.0;
        double previousError = 0.0;
        long previousTimeNanos = System.nanoTime();

        while (opModeIsActive()) {
            // drive inputs and math
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rotation = gamepad1.right_stick_x;

            double frontLeftPower = y + x + rotation;
            double frontRightPower = y - x - rotation;
            double backLeftPower = y - x + rotation;
            double backRightPower = y + x - rotation;
            double maxPower = Math.max(1.0, Math.max(
                    Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));

            frontLeft.setPower(frontLeftPower / maxPower);
            frontRight.setPower(frontRightPower / maxPower);
            backLeft.setPower(backLeftPower / maxPower);
            backRight.setPower(backRightPower / maxPower);

            // intake inputs
            double intakePower;
            if (gamepad1.left_trigger > 0.1) {
                intakePower = -INTAKE_POWER;
            } else if (gamepad1.right_trigger > 0.1) {
                intakePower = INTAKE_POWER;
            } else {
                intakePower = 0.0;
            }
            intake.setPower(intakePower);

            //flywheel inputs
            boolean a = gamepad1.a;
            boolean start = gamepad1.start;
            if (a && !previousA) {
                flywheelEnabled = !flywheelEnabled;
            }
            if (start && !previousStart) {
                flywheelEnabled = false;
            }
            previousA = a;
            previousStart = start;

            double targetRpm = flywheelEnabled ? FLYWHEEL_TARGET_RPM : 0.000;
            double measuredRpm = Math.abs(flywheel.getVelocity())
                    * 60.000 / TICKS_PER_FLYWHEEL_REV;

            long nowNanos = System.nanoTime();
            double dt = (nowNanos - previousTimeNanos) / 1_000_000_000.0;
            previousTimeNanos = nowNanos;
            dt = Math.max(0.001, Math.min(dt, 0.1));

            double flywheelPower;
            if (flywheelEnabled) {
                double error = targetRpm - measuredRpm;
                integral = Math.max(-MAX_INTEGRAL, Math.min(MAX_INTEGRAL,
                        integral + error * dt));
                double derivative = (error - previousError) / dt;

                flywheelPower = FLYWHEEL_KF * targetRpm
                        + PID_P * error
                        + PID_I * integral
                        + PID_D * derivative;
                flywheelPower = Math.max(0.0, Math.min(1.0, flywheelPower));
                previousError = error;
            } else {
                flywheelPower = 0.0;
                integral = 0.0;
                previousError = 0.0;
            }
            flywheel.setPower(flywheelPower);

            String intakeState = intakePower > 0.0 ? "Forward"
                    : intakePower < 0.0 ? "Reverse" : "Stopped";
            telemetry.addData("Intake", intakeState);
            telemetry.addData("Intake power", "%.0f%%", Math.abs(intakePower) * 100.0);
            telemetry.addData("Flywheel", flywheelEnabled ? "On" : "Off");
            telemetry.addData("Target RPM", "%.0f", targetRpm);
            telemetry.addData("Measured RPM", "%.0f", measuredRpm);
            telemetry.addData("Shooter power", "%.0f%%", flywheelPower * 100.0);
            telemetry.update();
            idle();
        }

        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
        intake.setPower(0.0);
        flywheel.setPower(0.0);
    }
}