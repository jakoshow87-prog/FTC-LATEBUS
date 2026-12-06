package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Subsystems.Intake;
// not in use anymore
@Config
@TeleOp(name = " old CompTelop", group = "MAINOPMODES")
public class OLDCompTelop extends LinearOpMode {
    // theses pid values are wrong unfortunately
    private static final String INTAKE_MOTOR_NAME = "Intake";
    private static final String SHOOTER_NAME = "Nectar";
    private static final String POLLEN_SHOOTER_NAME = "Pollen";
    private static final String KICKER_SERVO_NAME = "kicker";
    private static final String POLLEN_GATE_SERVO_NAME = "Gate";

    // Gate positions
    private static final double POLLEN_GATE_CENTER = 0.55;
    private static final double POLLEN_GATE_RIGHT = 0.45;

    // Kicker positions
    private static final double KICKER_REST_POSITION = 0.70;
    private static final double KICKER_ACTIVE_POSITION = 1.0;

    // Shooter targets
    private static final double WALL_SHOT = 2200.0;
    private static final double TICKS_PER_FLYWHEEL_REV =
            28.0 * (3.0 / 4.0);
    private static final double POLLEN_TARGET_RPM = 2600.0;
    private static final double POLLEN_TICKS_PER_FLYWHEEL_REV = 28.0;

    // Editable live in FTC Dashboard
    public static double NECTAR_PID_P = 0.0022;
    public static double NECTAR_PID_I = 0.0;
    public static double NECTAR_PID_D = 0.0002;
    public static double NECTAR_PID_F = 42.56;

    public static double POLLEN_PID_P = 0.0016;
    public static double POLLEN_PID_I = 0.0;
    public static double POLLEN_PID_D = 0.2;
    public static double POLLEN_PID_F = 14.7;

    @Override
    public void runOpMode() {
        // initialization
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

        DcMotorEx shooter =
                hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        DcMotorEx pollenShooter =
                hardwareMap.get(DcMotorEx.class, POLLEN_SHOOTER_NAME);

        Servo kickerServo =
                hardwareMap.get(Servo.class, KICKER_SERVO_NAME);
        Servo pollenGate =
                hardwareMap.get(Servo.class, POLLEN_GATE_SERVO_NAME);

        VoltageSensor battery =
                hardwareMap.voltageSensor.iterator().next();

        // Nectar shooter initialization
        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocity(0.0);

        // Pollen shooter initialization
        pollenShooter.setDirection(DcMotor.Direction.REVERSE);
        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooter.setVelocity(0.0);

        kickerServo.setPosition(KICKER_REST_POSITION);
        pollenGate.setPosition(POLLEN_GATE_CENTER);

        // Send telemetry to both the Driver Station and FTC Dashboard.
        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        telemetry.addLine("A: Nectar shooter");
        telemetry.addLine("B: Toggle Pollen shooter");
        telemetry.addLine("LB: Toggle kicker between rest and active");
        telemetry.addLine("RB: Toggle gate between center and right");
        telemetry.addLine("START: Stop shooters/kicker; return servos to rest");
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

        // Last PIDF values sent to the motor controllers.
        double appliedNectarP = Double.NaN;
        double appliedNectarI = Double.NaN;
        double appliedNectarD = Double.NaN;
        double appliedNectarF = Double.NaN;

        double appliedPollenP = Double.NaN;
        double appliedPollenI = Double.NaN;
        double appliedPollenD = Double.NaN;
        double appliedPollenF = Double.NaN;

        while (opModeIsActive()) {
            // Apply Dashboard PIDF edits when a value changes.
            if (Double.compare(NECTAR_PID_P, appliedNectarP) != 0
                    || Double.compare(NECTAR_PID_I, appliedNectarI) != 0
                    || Double.compare(NECTAR_PID_D, appliedNectarD) != 0
                    || Double.compare(NECTAR_PID_F, appliedNectarF) != 0) {
                shooter.setVelocityPIDFCoefficients(
                        NECTAR_PID_P,
                        NECTAR_PID_I,
                        NECTAR_PID_D,
                        NECTAR_PID_F
                );

                appliedNectarP = NECTAR_PID_P;
                appliedNectarI = NECTAR_PID_I;
                appliedNectarD = NECTAR_PID_D;
                appliedNectarF = NECTAR_PID_F;
            }

            if (Double.compare(POLLEN_PID_P, appliedPollenP) != 0
                    || Double.compare(POLLEN_PID_I, appliedPollenI) != 0
                    || Double.compare(POLLEN_PID_D, appliedPollenD) != 0
                    || Double.compare(POLLEN_PID_F, appliedPollenF) != 0) {
                pollenShooter.setVelocityPIDFCoefficients(
                        POLLEN_PID_P,
                        POLLEN_PID_I,
                        POLLEN_PID_D,
                        POLLEN_PID_F
                );

                appliedPollenP = POLLEN_PID_P;
                appliedPollenI = POLLEN_PID_I;
                appliedPollenD = POLLEN_PID_D;
                appliedPollenF = POLLEN_PID_F;
            }

            // drivetrain inputs
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            double frontLeftPower = y + x + rx;
            double frontRightPower = y - x - rx;
            double backLeftPower = y - x + rx;
            double backRightPower = y + x - rx;

            double max = Math.max(1.0, Math.max(
                    Math.max(Math.abs(frontLeftPower),
                            Math.abs(backLeftPower)),
                    Math.max(Math.abs(frontRightPower),
                            Math.abs(backRightPower))
            ));

            frontLeftMotor.setPower(frontLeftPower / max);
            frontRightMotor.setPower(frontRightPower / max);
            backLeftMotor.setPower(backLeftPower / max);
            backRightMotor.setPower(backRightPower / max);

            // intake inputs
            if (gamepad1.right_trigger > 0.1) {
                intake.run();
            } else if (gamepad1.left_trigger > 0.1) {
                intake.reverse();
            } else {
                intake.stop();
            }

            // button inputs nectar, pollen, and gates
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
            }

            if (lb && !previousLB) {
                kickerEnabled = !kickerEnabled;
            }

            if (rb && !previousRB) {
                pollenGateRight = !pollenGateRight;
                pollenGate.setPosition(
                        pollenGateRight
                                ? POLLEN_GATE_RIGHT
                                : POLLEN_GATE_CENTER
                );
            }

            if (start && !previousStart) {
                nectarEnabled = false;
                pollenEnabled = false;
                kickerEnabled = false;
                pollenGateRight = false;
                pollenGate.setPosition(POLLEN_GATE_CENTER);
            }

            previousA = a;
            previousPollenButton = pollenButton;
            previousLB = lb;
            previousRB = rb;
            previousStart = start;

            // Shooter target velocities
            double nectarTicksPerSecond =
                    WALL_SHOT * TICKS_PER_FLYWHEEL_REV / 60.0;
            double pollenTicksPerSecond =
                    POLLEN_TARGET_RPM
                            * POLLEN_TICKS_PER_FLYWHEEL_REV / 60.0;

            shooter.setVelocity(
                    nectarEnabled ? nectarTicksPerSecond : 0.0
            );
            pollenShooter.setVelocity(
                    pollenEnabled ? pollenTicksPerSecond : 0.0
            );

            // Positional nectar servo
            kickerServo.setPosition(
                    kickerEnabled
                            ? KICKER_ACTIVE_POSITION
                            : KICKER_REST_POSITION
            );

            // shooter telemetry
            double nectarRawVelocity = shooter.getVelocity();
            double pollenRawVelocity = pollenShooter.getVelocity();

            double nectarMeasuredRpm =
                    nectarRawVelocity * 60.0 / TICKS_PER_FLYWHEEL_REV;
            double pollenMeasuredRpm =
                    pollenRawVelocity * 60.0
                            / POLLEN_TICKS_PER_FLYWHEEL_REV;

            PIDFCoefficients nectarPIDF =
                    shooter.getPIDFCoefficients(
                            DcMotor.RunMode.RUN_USING_ENCODER
                    );
            PIDFCoefficients pollenPIDF =
                    pollenShooter.getPIDFCoefficients(
                            DcMotor.RunMode.RUN_USING_ENCODER
                    );

            telemetry.addLine("========== NECTAR ==========");
            telemetry.addData("Enabled", nectarEnabled);
            telemetry.addData("Target RPM", "%.0f",
                    nectarEnabled ? WALL_SHOT : 0.0);
            telemetry.addData("Measured RPM", "%.0f", nectarMeasuredRpm);
            telemetry.addData("Motor Power", "%.3f", shooter.getPower());
            telemetry.addData("Nectar PIDF", "P %.6f | I %.6f | D %.6f | F %.6f",
                    nectarPIDF.p, nectarPIDF.i,
                    nectarPIDF.d, nectarPIDF.f);

            telemetry.addLine("========== POLLEN ==========");
            telemetry.addData("Enabled", pollenEnabled);
            telemetry.addData("Target RPM", "%.0f",
                    pollenEnabled ? POLLEN_TARGET_RPM : 0.0);
            telemetry.addData("Measured RPM", "%.0f", pollenMeasuredRpm);
            telemetry.addData("Motor Power", "%.3f",
                    pollenShooter.getPower());
            telemetry.addData("Pollen PIDF", "P %.6f | I %.6f | D %.6f | F %.6f",
                    pollenPIDF.p, pollenPIDF.i,
                    pollenPIDF.d, pollenPIDF.f);

            telemetry.addLine("========== OTHER ==========");
            telemetry.addData("Pollen Gate",
                    pollenGateRight ? "Right" : "Center");
            telemetry.addData("Gate position", "%.2f",
                    pollenGateRight
                            ? POLLEN_GATE_RIGHT
                            : POLLEN_GATE_CENTER);
            telemetry.addData("Kicker",
                    kickerEnabled ? "Active" : "Rest");
            telemetry.addData("Kicker position", "%.2f",
                    kickerEnabled
                            ? KICKER_ACTIVE_POSITION
                            : KICKER_REST_POSITION);
            telemetry.addData("Intake",
                    gamepad1.right_trigger > 0.1 ? "Forward"
                            : gamepad1.left_trigger > 0.1
                              ? "Reverse" : "Stopped");
            telemetry.addData("Battery Voltage", "%.2f V",
                    battery.getVoltage());

            telemetry.update();
            idle();
        }

        // stop everything and return positional servos to rest.
        intake.stop();
        shooter.setVelocity(0.0);
        pollenShooter.setVelocity(0.0);
        kickerServo.setPosition(KICKER_REST_POSITION);
        pollenGate.setPosition(POLLEN_GATE_CENTER);
        frontLeftMotor.setPower(0.0);
        frontRightMotor.setPower(0.0);
        backLeftMotor.setPower(0.0);
        backRightMotor.setPower(0.0);
    }
}