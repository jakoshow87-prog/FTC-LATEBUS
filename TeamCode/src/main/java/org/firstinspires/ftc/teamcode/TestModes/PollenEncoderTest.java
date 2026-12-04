
package org.firstinspires.ftc.teamcode.TestModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Pollen Encoder Test", group = "TEST")
public class PollenEncoderTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        DcMotorEx pollen = hardwareMap.get(
                DcMotorEx.class, "Pollen"
        );

        pollen.setPower(0);
        pollen.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollen.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Ready");
        telemetry.addLine("Encoder will update when shaft rotates.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            telemetry.addData(
                    "Position",
                    pollen.getCurrentPosition()
            );

            telemetry.addData(
                    "Velocity",
                    pollen.getVelocity()
            );

            telemetry.update();
        }
    }
}
