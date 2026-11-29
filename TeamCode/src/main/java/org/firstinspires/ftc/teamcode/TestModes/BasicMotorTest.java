package org.firstinspires.ftc.teamcode.TestModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

// Motor test
@TeleOp(name = "BasicMotorTest", group = "Test")
public class BasicMotorTest extends LinearOpMode {

    private DcMotor Motor;

    @Override
    public void runOpMode() {
        Motor = hardwareMap.get(DcMotor.class, "motor");
        Motor.setDirection(DcMotor.Direction.FORWARD);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.start) {
                Motor.setPower(0.0);
            } else if (gamepad1.dpad_up) {
                Motor.setPower(1);
            } else if (gamepad1.dpad_right) {
                Motor.setPower(0.50);
            } else if (gamepad1.dpad_left) {
                Motor.setPower(-1);
            } else if (gamepad1.dpad_down) {
                Motor.setPower(-.50);
            }

            telemetry.addData("Motor Power",Motor.getPower());
            telemetry.update();
        }
    }
}