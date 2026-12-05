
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
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Subsystems.Intake;

@Config
@TeleOp(name = "CompetitionTelop", group = "MAINOPMODES")

public class CompetitionTelop extends LinearOpMode {

    // HARDWARE NAMES
    private static final String INTAKE_MOTOR_NAME = "Intake";
    private static final String SHOOTER_NAME = "Nectar";
    private static final String POLLEN_SHOOTER_NAME = "Pollen";
    private static final String KICKER_SERVO_NAME = "kicker";
    private static final String POLLEN_GATE_SERVO_NAME = "Gate";

    // GATE SETTINGS
    private static final double POLLEN_GATE_CENTER = 0.55;
    private static final double POLLEN_GATE_RIGHT = 0.45;

    // KICKER SETTINGS
    private static final double KICKER_REST_POSITION = 0.70;
    private static final double KICKER_ACTIVE_POSITION = 1.0;

    // SHOOTER TARGETS
    private static final double WALL_SHOT = 2200.0;
    private static final double TICKS_PER_FLYWHEEL_REV =
            28.0 * (3.0 / 4.0);

    public static double POLLEN_TARGET_RPM = 2600.0;
    private static final double POLLEN_TICKS_PER_FLYWHEEL_REV = 28.0;

    // ==========================================
    // NECTAR: BUILT-IN REV VELOCITY PIDF
    // ==========================================

    public static double NECTAR_PID_P = 0.0022;
    public static double NECTAR_PID_I = 0.0;
    public static double NECTAR_PID_D = 0.0002;
    public static double NECTAR_PID_F = 42.56;

    // ==========================================
    // POLLEN: CUSTOM PID + FEEDFORWARD
    // ==========================================

    // These gains use RPM-based units.
    // They are NOT interchangeable with REV Hub PIDF gains.

    public static double POLLEN_PID_P = 0.00045;
    public static double POLLEN_PID_I = 0.0;
    public static double POLLEN_PID_D = 0.000015;

    // Feedforward power per RPM.
    // Initial estimate based on previous telemetry:
    // 0.510 motor power / 2400 RPM = 0.0002125

    public static double POLLEN_FF_KV = 0.0002125;

    // Voltage at which the feedforward estimate is referenced.
    public static double POLLEN_REFERENCE_VOLTAGE = 13.40;

    // Output limits
    public static double POLLEN_MAX_POWER = 0.85;

    // Stop Pollen if the measured battery voltage
    // drops below this diagnostic safety threshold.s;
    public static double POLLEN_MIN_VOLTAGE = 11.0;

    // ==========================================
    // CUSTOM POLLEN CONTROLLER
    // ==========================================

    private static class PollenController {

        private double integral = 0.0;
        private double previousMeasuredRPM = 0.0;
        private boolean initialized = false;

        private double pOutput = 0.0;
        private double iOutput = 0.0;
        private double dOutput = 0.0;
        private double feedforwardOutput = 0.0;
        private double voltageScale = 1.0;
        private double finalOutput = 0.0;

        public double update(
                double targetRPM,
                double measuredRPM,
                double batteryVoltage,
                double dt,
                double kP,
                double kI,
                double kD,
                double kV,
                double referenceVoltage,
                double maximumPower
        ) {

            if (targetRPM <= 0.0) {
                reset();
                return 0.0;
            }

            // Protect against invalid loop timing.
            if (dt <= 0.0 || dt > 0.1) {
                dt = 0.02;
            }

            double error = targetRPM - measuredRPM;

            // PROPORTIONAL
            pOutput = kP * error;

            // DERIVATIVE ON MEASUREMENT
            // This avoids a large derivative kick when
            // the target RPM changes.

            double derivative = 0.0;

            if (initialized) {
                derivative =
                        -(measuredRPM - previousMeasuredRPM) / dt;
            }

            dOutput = kD * derivative;

            // FEEDFORWARD VOLTAGE COMPENSATION

            double safeVoltage = Math.max(
                    batteryVoltage,
                    POLLEN_MIN_VOLTAGE
            );

            voltageScale = referenceVoltage / safeVoltage;

            // Prevent extreme compensation.
            voltageScale = clamp(voltageScale, 0.85, 1.20);

            feedforwardOutput =
                    kV * targetRPM * voltageScale;

            // INTEGRAL WITH ANTI-WINDUP

            double proposedIntegral = clamp(
                    integral + error * dt,
                    -4000.0,
                    4000.0
            );

            double proposedIOutput = kI * proposedIntegral;

            double proposedOutput =
                    feedforwardOutput
                            + pOutput
                            + proposedIOutput
                            + dOutput;

            // Only integrate when the output is not saturated,
            // or when the error helps move it out of saturation.

            boolean canIntegrate =
                    (proposedOutput >= 0.0
                            && proposedOutput <= maximumPower)
                            || (proposedOutput > maximumPower && error < 0.0)
                            || (proposedOutput < 0.0 && error > 0.0);

            if (canIntegrate) {
                integral = proposedIntegral;
            }

            iOutput = kI * integral;

            // FINAL MOTOR POWER

            double output =
                    feedforwardOutput
                            + pOutput
                            + iOutput
                            + dOutput;

            finalOutput = clamp(
                    output,
                    0.0,
                    maximumPower
            );

            previousMeasuredRPM = measuredRPM;
            initialized = true;

            return finalOutput;
        }

        public void reset() {

            integral = 0.0;
            previousMeasuredRPM = 0.0;
            initialized = false;

            pOutput = 0.0;
            iOutput = 0.0;
            dOutput = 0.0;
            feedforwardOutput = 0.0;
            voltageScale = 1.0;
            finalOutput = 0.0;
        }

        public double getPOutput() {
            return pOutput;
        }

        public double getIOutput() {
            return iOutput;
        }

        public double getDOutput() {
            return dOutput;
        }

        public double getFeedforwardOutput() {
            return feedforwardOutput;
        }

        public double getVoltageScale() {
            return voltageScale;
        }

        public double getFinalOutput() {
            return finalOutput;
        }

        private static double clamp(
                double value,
                double minimum,
                double maximum
        ) {
            return Math.max(minimum, Math.min(maximum, value));
        }
    }

    private static double clamp(
            double value,
            double minimum,
            double maximum
    ) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    @Override
    public void runOpMode() {

        // ==========================================
        // DRIVETRAIN
        // ==========================================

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

        // ==========================================
        // SUBSYSTEMS
        // ==========================================

        Intake intake =
                new Intake(hardwareMap, INTAKE_MOTOR_NAME);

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

        PollenController pollenController =
                new PollenController();

        ElapsedTime pollenLoopTimer =
                new ElapsedTime();

        // ==========================================
        // NECTAR INITIALIZATION
        // ==========================================

        shooter.setDirection(DcMotor.Direction.FORWARD);

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setVelocity(0.0);

        // ==========================================
        // POLLEN INITIALIZATION
        // ==========================================

        pollenShooter.setDirection(DcMotor.Direction.REVERSE);

        pollenShooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        // CUSTOM CONTROLLER USES OPEN-LOOP MOTOR POWER.
        // Encoder readings are still available through DcMotorEx.

        pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pollenShooter.setPower(0.0);

        // ==========================================
        // SERVO INITIALIZATION
        // ==========================================

        kickerServo.setPosition(KICKER_REST_POSITION);

        pollenGate.setPosition(POLLEN_GATE_CENTER);

        // ==========================================
        // FTC DASHBOARD
        // ==========================================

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

        // ==========================================
        // BUTTON STATES
        // ==========================================

        boolean nectarEnabled = false;
        boolean pollenEnabled = false;

        boolean kickerEnabled = false;
        boolean pollenGateRight = false;

        boolean previousA = false;
        boolean previousPollenButton = false;
        boolean previousLB = false;
        boolean previousRB = false;
        boolean previousStart = false;

        pollenLoopTimer.reset();

        // ==========================================
        // MAIN LOOP
        // ==========================================

        while (opModeIsActive()) {

            // ======================================
            // DRIVETRAIN
            // ======================================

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

            // ======================================
            // INTAKE
            // ======================================

            if (gamepad1.right_trigger > 0.1) {
                intake.run();

            } else if (gamepad1.left_trigger > 0.1) {
                intake.reverse();

            } else {
                intake.stop();
            }

            // ======================================
            // BUTTON INPUTS
            // ======================================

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
                    pollenController.reset();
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

                pollenController.reset();
            }

            previousA = a;
            previousPollenButton = pollenButton;
            previousLB = lb;
            previousRB = rb;
            previousStart = start;

            // ======================================
            // NECTAR BUILT-IN VELOCITY CONTROL
            // ======================================

            double nectarTicksPerSecond =
                    WALL_SHOT * TICKS_PER_FLYWHEEL_REV / 60.0;

            shooter.setVelocity(
                    nectarEnabled ? nectarTicksPerSecond : 0.0
            );

            // ======================================
            // POLLEN CUSTOM CONTROLLER
            // ======================================

            double dt = pollenLoopTimer.seconds();
            pollenLoopTimer.reset();

            if (dt <= 0.0 || dt > 0.1) {
                dt = 0.02;
            }

            double pollenRawVelocity =
                    pollenShooter.getVelocity();

            // Direction is intentionally REVERSE.
            // Use velocity magnitude for RPM calculations.

            double pollenMeasuredRPM =
                    Math.abs(pollenRawVelocity)
                            * 60.0
                            / POLLEN_TICKS_PER_FLYWHEEL_REV;

            double batteryVoltage = battery.getVoltage();

            double pollenCommandedPower = 0.0;

            boolean pollenVoltageSafe =
                    batteryVoltage >= POLLEN_MIN_VOLTAGE;

            if (pollenEnabled && pollenVoltageSafe) {

                pollenCommandedPower =
                        pollenController.update(
                                POLLEN_TARGET_RPM,
                                pollenMeasuredRPM,
                                batteryVoltage,
                                dt,
                                POLLEN_PID_P,
                                POLLEN_PID_I,
                                POLLEN_PID_D,
                                POLLEN_FF_KV,
                                POLLEN_REFERENCE_VOLTAGE,
                                POLLEN_MAX_POWER
                        );

                pollenShooter.setPower(pollenCommandedPower);

            } else {

                pollenShooter.setPower(0.0);

                pollenController.reset();
            }

            // ======================================
            // SERVOS
            // ======================================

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

            // ======================================
            // NECTAR TELEMETRY
            // ======================================

            double nectarRawVelocity =
                    shooter.getVelocity();

            double nectarMeasuredRPM =
                    nectarRawVelocity
                            * 60.0
                            / TICKS_PER_FLYWHEEL_REV;

            PIDFCoefficients nectarPIDF =
                    shooter.getPIDFCoefficients(
                            DcMotor.RunMode.RUN_USING_ENCODER
                    );

            telemetry.addLine("========== NECTAR ==========");

            telemetry.addData("Enabled", nectarEnabled);

            telemetry.addData(
                    "Target RPM",
                    "%.0f",
                    nectarEnabled ? WALL_SHOT : 0.0
            );

            telemetry.addData(
                    "Measured RPM",
                    "%.0f",
                    nectarMeasuredRPM
            );

            telemetry.addData(
                    "Motor Power",
                    "%.3f",
                    shooter.getPower()
            );

            telemetry.addData(
                    "Nectar PIDF",
                    "P %.6f | I %.6f | D %.6f | F %.6f",
                    nectarPIDF.p,
                    nectarPIDF.i,
                    nectarPIDF.d,
                    nectarPIDF.f
            );

            // ======================================
            // POLLEN TELEMETRY
            // ======================================

            telemetry.addLine("========== POLLEN CUSTOM PID ==========");

            telemetry.addData("Enabled", pollenEnabled);

            telemetry.addData(
                    "Controller",
                    "CUSTOM PID + FF"
            );

            telemetry.addData(
                    "Target RPM",
                    "%.0f",
                    pollenEnabled ? POLLEN_TARGET_RPM : 0.0
            );

            telemetry.addData(
                    "Measured RPM",
                    "%.0f",
                    pollenMeasuredRPM
            );

            telemetry.addData(
                    "RPM Error",
                    "%.1f",
                    POLLEN_TARGET_RPM - pollenMeasuredRPM
            );

            telemetry.addData(
                    "Raw Encoder Velocity",
                    "%.2f",
                    pollenRawVelocity
            );

            telemetry.addData(
                    "Motor Power",
                    "%.3f",
                    pollenShooter.getPower()
            );

            telemetry.addData(
                    "Commanded Power",
                    "%.3f",
                    pollenCommandedPower
            );

            telemetry.addData(
                    "Pollen P",
                    "%.7f",
                    POLLEN_PID_P
            );

            telemetry.addData(
                    "Pollen I",
                    "%.7f",
                    POLLEN_PID_I
            );

            telemetry.addData(
                    "Pollen D",
                    "%.7f",
                    POLLEN_PID_D
            );

            telemetry.addData(
                    "Pollen FF Kv",
                    "%.7f",
                    POLLEN_FF_KV
            );

            telemetry.addData(
                    "P Output",
                    "%.4f",
                    pollenController.getPOutput()
            );

            telemetry.addData(
                    "I Output",
                    "%.4f",
                    pollenController.getIOutput()
            );

            telemetry.addData(
                    "D Output",
                    "%.4f",
                    pollenController.getDOutput()
            );

            telemetry.addData(
                    "Feedforward Output",
                    "%.4f",
                    pollenController.getFeedforwardOutput()
            );

            telemetry.addData(
                    "Voltage Compensation",
                    "%.4f",
                    pollenController.getVoltageScale()
            );

            telemetry.addData(
                    "Voltage Status",
                    pollenVoltageSafe ? "OK" : "LOW - STOPPED"
            );

            // ======================================
            // OTHER TELEMETRY
            // ======================================

            telemetry.addLine("========== OTHER ==========");

            telemetry.addData(
                    "Pollen Gate",
                    pollenGateRight ? "Right" : "Center"
            );

            telemetry.addData(
                    "Gate Position",
                    "%.2f",
                    pollenGateRight
                            ? POLLEN_GATE_RIGHT
                            : POLLEN_GATE_CENTER
            );

            telemetry.addData(
                    "Kicker",
                    kickerEnabled ? "Active" : "Rest"
            );

            telemetry.addData(
                    "Kicker Position",
                    "%.2f",
                    kickerEnabled
                            ? KICKER_ACTIVE_POSITION
                            : KICKER_REST_POSITION
            );

            telemetry.addData(
                    "Intake",
                    gamepad1.right_trigger > 0.1
                            ? "Forward"
                            : gamepad1.left_trigger > 0.1
                              ? "Reverse"
                              : "Stopped"
            );

            telemetry.addData(
                    "Battery Voltage",
                    "%.2f V",
                    batteryVoltage
            );

            telemetry.update();

            idle();
        }

        // ==========================================
        // STOP EVERYTHING
        // ==========================================

        intake.stop();

        shooter.setVelocity(0.0);
        pollenShooter.setPower(0.0);

        pollenController.reset();

        kickerServo.setPosition(KICKER_REST_POSITION);
        pollenGate.setPosition(POLLEN_GATE_CENTER);

        frontLeftMotor.setPower(0.0);
        frontRightMotor.setPower(0.0);
        backLeftMotor.setPower(0.0);
        backRightMotor.setPower(0.0);
    }
}