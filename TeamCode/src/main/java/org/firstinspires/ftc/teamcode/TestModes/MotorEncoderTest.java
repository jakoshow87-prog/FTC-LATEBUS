
package org.firstinspires.ftc.teamcode.TestModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
// could be used with any encoder motor just replace the hardware name
@TeleOp(name = "MotorEncoderTest", group = "TEST")
public class MotorEncoderTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        DcMotorEx motor = hardwareMap.get(
                DcMotorEx.class, "Pollen"
        );

        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Ready");
        telemetry.addLine("Encoder updates when shaft rotates.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            telemetry.addData(
                    "Position",
                    motor.getCurrentPosition()
            );

            telemetry.addData(
                    "Velocity",
                    motor.getVelocity()
            );

            telemetry.update();
        }
    }
}
