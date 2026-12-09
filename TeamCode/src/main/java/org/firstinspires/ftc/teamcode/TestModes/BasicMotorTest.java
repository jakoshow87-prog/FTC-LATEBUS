package org.firstinspires.ftc.teamcode.TestModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "BasicMotorTest", group = "TEST")
public class BasicMotorTest extends LinearOpMode {
    private static final double INTAKE_POWER = 0.90;

    @Override
    public void runOpMode() {
        DcMotor motor = hardwareMap.get(DcMotor.class, "shooter");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");

        motor.setDirection(DcMotor.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Shooter: D-pad up/right/left/down selects power.");
        telemetry.addLine("Intake: right trigger forward; left trigger reverse.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.start) {
                motor.setPower(0.0);
            } else if (gamepad1.dpad_up) {
                motor.setPower(1.0);
            } else if (gamepad1.dpad_right) {
                motor.setPower(0.50);
            } else if (gamepad1.dpad_left) {
                motor.setPower(-1.0);
            } else if (gamepad1.dpad_down) {
                motor.setPower(-0.50);
            }

            double intakePower;
            if (gamepad1.left_trigger > 0.1) {
                intakePower = -INTAKE_POWER;
            } else if (gamepad1.right_trigger > 0.1) {
                intakePower = INTAKE_POWER;
            } else {
                intakePower = 0.0;
            }
            intake.setPower(intakePower);

            telemetry.addData("Motor Power", motor.getPower());
            telemetry.addData("Intake", intakePower > 0.0 ? "Forward"
                    : intakePower < 0.0 ? "Reverse" : "Stopped");
            telemetry.addData("Intake Power", "%.0f%%", Math.abs(intakePower) * 100.0);
            telemetry.update();
            idle();
        }

        motor.setPower(0.0);
        intake.setPower(0.0);
    }
}
