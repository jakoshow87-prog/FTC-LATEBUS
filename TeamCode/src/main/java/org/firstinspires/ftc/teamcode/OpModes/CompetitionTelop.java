package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.NectarShooter;
import org.firstinspires.ftc.teamcode.Subsystems.PollenShooter;

@TeleOp(name = "CompetitionTelop", group = "MAINOPMODES")
public class CompetitionTelop extends LinearOpMode {

    private static final String INTAKE_MOTOR_NAME = "Intake";
    private static final String SHOOTER_NAME = "Nectar";
    private static final String POLLEN_SHOOTER_NAME = "Pollen";
    private static final String KICKER_SERVO_NAME = "kicker";
    private static final String POLLEN_GATE_SERVO_NAME = "Gate";

    private static final double POLLEN_GATE_CENTER = 0.55;
    private static final double POLLEN_GATE_RIGHT = 0.45;

    private static final double KICKER_REST_POSITION = 0.70;
    private static final double KICKER_ACTIVE_POSITION = 1.0;

    @Override
    public void runOpMode() {
        DcMotor frontLeftMotor =
                hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor frontRightMotor =
                hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor backLeftMotor =
                hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor backRightMotor =
                hardwareMap.get(DcMotor.class, "backRight");

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.REVERSE);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Intake intake = new Intake(hardwareMap, INTAKE_MOTOR_NAME);
        NectarShooter nectarShooter =
                new NectarShooter(hardwareMap, SHOOTER_NAME);
        PollenShooter pollenShooter =
                new PollenShooter(hardwareMap, POLLEN_SHOOTER_NAME);

        Servo kickerServo =
                hardwareMap.get(Servo.class, KICKER_SERVO_NAME);
        Servo pollenGate =
                hardwareMap.get(Servo.class, POLLEN_GATE_SERVO_NAME);

        VoltageSensor battery =
                hardwareMap.voltageSensor.iterator().next();

        kickerServo.setPosition(KICKER_REST_POSITION);
        pollenGate.setPosition(POLLEN_GATE_CENTER);

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        telemetry.addLine("COMP TELEOP READY");
        telemetry.addLine("A: Nectar shooter");
        telemetry.addLine("B: Toggle Pollen shooter");
        telemetry.addLine("LB: Toggle kicker");
        telemetry.addLine("RB: Toggle Pollen gate");
        telemetry.addLine("START: Stop shooters and kicker");
        telemetry.addLine("Pollen: CUSTOM PID + FF");
        telemetry.update();

        waitForStart();

        boolean nectarEnabled = false;
        boolean pollenEnabled = false;
        boolean kickerEnabled = false;
        boolean pollenGateRight = false;

        boolean previousA = false;
        boolean previousPollenButton = false;
        boolean previousLB = false;
        boolean previousRB = false;
        boolean previousStart = false;

        ElapsedTime pollenLoopTimer = new ElapsedTime();
        pollenLoopTimer.reset();

        while (opModeIsActive()) {
            // Drivetrain
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            double frontLeftPower = y + x + rx;
            double frontRightPower = y - x - rx;
            double backLeftPower = y - x + rx;
            double backRightPower = y + x - rx;

            double max = Math.max(
                    1.0,
                    Math.max(
                            Math.max(
                                    Math.abs(frontLeftPower),
                                    Math.abs(backLeftPower)
                            ),
                            Math.max(
                                    Math.abs(frontRightPower),
                                    Math.abs(backRightPower)
                            )
                    )
            );

            frontLeftMotor.setPower(frontLeftPower / max);
            frontRightMotor.setPower(frontRightPower / max);
            backLeftMotor.setPower(backLeftPower / max);
            backRightMotor.setPower(backRightPower / max);

            // Intake
            if (gamepad1.right_trigger > 0.1) {
                intake.run();
            } else if (gamepad1.left_trigger > 0.1) {
                intake.reverse();
            } else {
                intake.stop();
            }

            // Button inputs
            boolean a = gamepad1.a;
            boolean pollenButton = gamepad1.b;
            boolean lb = gamepad1.left_bumper;
            boolean rb = gamepad1.right_bumper;
            boolean start = gamepad1.start;

            if (a && !previousA && !nectarEnabled) {
                nectarEnabled = true;
            }

            if (pollenButton && !previousPollenButton) {
                pollenEnabled = !pollenEnabled;

                if (pollenEnabled) {
                    pollenShooter.reset();
                    pollenLoopTimer.reset();
                }
            }

            if (lb && !previousLB) {
                kickerEnabled = !kickerEnabled;
            }

            if (rb && !previousRB) {
                pollenGateRight = !pollenGateRight;
            }

            if (start && !previousStart) {
                nectarEnabled = false;
                pollenEnabled = false;
                kickerEnabled = false;
                pollenGateRight = false;
                pollenShooter.reset();
            }

            previousA = a;
            previousPollenButton = pollenButton;
            previousLB = lb;
            previousRB = rb;
            previousStart = start;

            // Shooter subsystem updates
            nectarShooter.update(nectarEnabled);

            double batteryVoltage = battery.getVoltage();
            double dt = pollenLoopTimer.seconds();
            pollenLoopTimer.reset();

            double pollenCommandedPower =
                    pollenShooter.update(
                            pollenEnabled,
                            batteryVoltage,
                            dt
                    );

            // Servos
            kickerServo.setPosition(
                    kickerEnabled
                            ? KICKER_ACTIVE_POSITION
                            : KICKER_REST_POSITION
            );

            pollenGate.setPosition(
                    pollenGateRight
                            ? POLLEN_GATE_RIGHT
                            : POLLEN_GATE_CENTER
            );

            // Nectar telemetry
            PIDFCoefficients nectarPIDF =
                    nectarShooter.getActivePIDF();

            telemetry.addLine("========== NECTAR ==========");
            telemetry.addData("Enabled", nectarEnabled);
            telemetry.addData("Target RPM", "%.0f",
                    nectarEnabled ? NectarShooter.TARGET_RPM : 0.0);
            telemetry.addData("Measured RPM", "%.0f",
                    nectarShooter.getMeasuredRPM());
            telemetry.addData("Motor Power", "%.3f",
                    nectarShooter.getMotorPower());
            telemetry.addData("Nectar PIDF",
                    "P %.6f | I %.6f | D %.6f | F %.6f",
                    nectarPIDF.p,
                    nectarPIDF.i,
                    nectarPIDF.d,
                    nectarPIDF.f);

            // Pollen telemetry
            boolean pollenVoltageSafe =
                    batteryVoltage >= PollenShooter.MIN_VOLTAGE;

            telemetry.addLine("========== POLLEN CUSTOM PID ==========");
            telemetry.addData("Enabled", pollenEnabled);
            telemetry.addData("Controller", "CUSTOM PID + FF");
            telemetry.addData("Target RPM", "%.0f",
                    pollenEnabled ? PollenShooter.TARGET_RPM : 0.0);
            telemetry.addData("Measured RPM", "%.0f",
                    pollenShooter.getMeasuredRPM());
            telemetry.addData("RPM Error", "%.1f",
                    PollenShooter.TARGET_RPM
                            - pollenShooter.getMeasuredRPM());
            telemetry.addData("Raw Encoder Velocity", "%.2f",
                    pollenShooter.getRawVelocity());
            telemetry.addData("Motor Power", "%.3f",
                    pollenShooter.getMotorPower());
            telemetry.addData("Commanded Power", "%.3f",
                    pollenCommandedPower);
            telemetry.addData("Pollen P", "%.7f",
                    PollenShooter.PID_P);
            telemetry.addData("Pollen I", "%.7f",
                    PollenShooter.PID_I);
            telemetry.addData("Pollen D", "%.7f",
                    PollenShooter.PID_D);
            telemetry.addData("Pollen FF Kv", "%.7f",
                    PollenShooter.FF_KV);
            telemetry.addData("P Output", "%.4f",
                    pollenShooter.getPOutput());
            telemetry.addData("I Output", "%.4f",
                    pollenShooter.getIOutput());
            telemetry.addData("D Output", "%.4f",
                    pollenShooter.getDOutput());
            telemetry.addData("Feedforward Output", "%.4f",
                    pollenShooter.getFeedforwardOutput());
            telemetry.addData("Voltage Compensation", "%.4f",
                    pollenShooter.getVoltageScale());
            telemetry.addData("Voltage Status",
                    pollenVoltageSafe ? "OK" : "LOW - STOPPED");

            // Other telemetry
            telemetry.addLine("========== OTHER ==========");
            telemetry.addData("Pollen Gate",
                    pollenGateRight ? "Right" : "Center");
            telemetry.addData("Gate Position", "%.2f",
                    pollenGateRight
                            ? POLLEN_GATE_RIGHT
                            : POLLEN_GATE_CENTER);
            telemetry.addData("Kicker",
                    kickerEnabled ? "Active" : "Rest");
            telemetry.addData("Kicker Position", "%.2f",
                    kickerEnabled
                            ? KICKER_ACTIVE_POSITION
                            : KICKER_REST_POSITION);
            telemetry.addData("Intake",
                    gamepad1.right_trigger > 0.1
                            ? "Forward"
                            : gamepad1.left_trigger > 0.1
                              ? "Reverse"
                              : "Stopped");
            telemetry.addData("Battery Voltage", "%.2f V",
                    batteryVoltage);

            telemetry.update();
            idle();
        }

        // Stop everything
        intake.stop();
        nectarShooter.stop();
        pollenShooter.stop();
        kickerServo.setPosition(KICKER_REST_POSITION);
        pollenGate.setPosition(POLLEN_GATE_CENTER);

        frontLeftMotor.setPower(0.0);
        frontRightMotor.setPower(0.0);
        backLeftMotor.setPower(0.0);
        backRightMotor.setPower(0.0);
    }
}