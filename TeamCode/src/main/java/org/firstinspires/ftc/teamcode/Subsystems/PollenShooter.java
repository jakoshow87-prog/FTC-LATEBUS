package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class PollenShooter {

    // Editable in FTC Dashboard
    public static double TARGET_RPM = 2600.0;

    public static double PID_P = 0.00045;
    public static double PID_I = 0.0;
    public static double PID_D = 0.000015;

    public static double FF_KV = 0.0002125;
    public static double REFERENCE_VOLTAGE = 13.40;
    public static double MAX_POWER = 0.85;
    public static double MIN_VOLTAGE = 11.0;

    private static final double TICKS_PER_FLYWHEEL_REV = 28.0;

    private final DcMotorEx motor;

    private double integral = 0.0;
    private double previousMeasuredRPM = 0.0;
    private boolean initialized = false;

    private double pOutput = 0.0;
    private double iOutput = 0.0;
    private double dOutput = 0.0;
    private double feedforwardOutput = 0.0;
    private double voltageScale = 1.0;
    private double finalOutput = 0.0;

    public PollenShooter(HardwareMap hardwareMap, String motorName) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);

        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Custom controller sets motor power directly.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
    }

    public double update(
            boolean enabled,
            double batteryVoltage,
            double dt) {

        if (!enabled || batteryVoltage < MIN_VOLTAGE || TARGET_RPM <= 0.0) {
            motor.setPower(0.0);
            reset();
            return 0.0;
        }

        if (dt <= 0.0 || dt > 0.1) {
            dt = 0.02;
        }

        double measuredRPM = getMeasuredRPM();
        double error = TARGET_RPM - measuredRPM;

        // Proportional
        pOutput = PID_P * error;

        // Derivative on measurement
        double derivative = 0.0;
        if (initialized) {
            derivative =
                    -(measuredRPM - previousMeasuredRPM) / dt;
        }
        dOutput = PID_D * derivative;

        // Feedforward with battery-voltage compensation
        double safeVoltage = Math.max(batteryVoltage, MIN_VOLTAGE);
        voltageScale = REFERENCE_VOLTAGE / safeVoltage;
        voltageScale = clamp(voltageScale, 0.85, 1.20);

        feedforwardOutput =
                FF_KV * TARGET_RPM * voltageScale;

        // Integral with anti-windup
        double proposedIntegral = clamp(
                integral + error * dt,
                -4000.0,
                4000.0
        );

        double proposedIOutput = PID_I * proposedIntegral;
        double proposedOutput =
                feedforwardOutput
                        + pOutput
                        + proposedIOutput
                        + dOutput;

        boolean canIntegrate =
                (proposedOutput >= 0.0 && proposedOutput <= MAX_POWER)
                        || (proposedOutput > MAX_POWER && error < 0.0)
                        || (proposedOutput < 0.0 && error > 0.0);

        if (canIntegrate) {
            integral = proposedIntegral;
        }

        iOutput = PID_I * integral;

        double output =
                feedforwardOutput
                        + pOutput
                        + iOutput
                        + dOutput;

        finalOutput = clamp(output, 0.0, MAX_POWER);
        motor.setPower(finalOutput);

        previousMeasuredRPM = measuredRPM;
        initialized = true;

        return finalOutput;
    }

    public double getRawVelocity() {
        return motor.getVelocity();
    }

    public double getMeasuredRPM() {
        return Math.abs(motor.getVelocity())
                * 60.0
                / TICKS_PER_FLYWHEEL_REV;
    }

    public double getMotorPower() {
        return motor.getPower();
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

    public void stop() {
        motor.setPower(0.0);
        reset();
    }

    private static double clamp(
            double value,
            double minimum,
            double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}