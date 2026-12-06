
package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class NectarShooter {

    public static double TARGET_RPM = 2200.0;

    private static final double MOTOR_TICKS_PER_REV = 28.0;
    private static final double MOTOR_REVS_PER_FLYWHEEL_REV = 3.0 / 4.0;
    private static final double TICKS_PER_FLYWHEEL_REV =
            MOTOR_TICKS_PER_REV * MOTOR_REVS_PER_FLYWHEEL_REV; // 21

    // Custom RPM PID + feedforward gains
    public static double PID_P = 0.00025;
    public static double PID_I = 0.0;
    public static double PID_D = 0.0;

    public static double FF_KV = 0.000218;
    public static double REFERENCE_VOLTAGE = 13.0;

    public static double MAX_POWER = 0.85;
    public static double MAX_INTEGRAL_OUTPUT = 0.15;

    private final DcMotorEx motor;

    private double integral = 0.0;
    private double previousMeasuredRPM = 0.0;

    private double commandedPower = 0.0;
    private double pOutput = 0.0;
    private double iOutput = 0.0;
    private double dOutput = 0.0;
    private double feedforwardOutput = 0.0;
    private double voltageScale = 1.0;
    private double rpmError = 0.0;

    private boolean wasEnabled = false;

    public NectarShooter(HardwareMap hardwareMap, String motorName) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);

        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
    }

    /**
     * Updates the custom RPM controller.
     *
     * @param enabled Whether the shooter should run.
     * @param batteryVoltage Current battery voltage.
     * @param dt Time since the previous update, in seconds.
     * @return Final commanded motor power.
     */
    public double update(
            boolean enabled,
            double batteryVoltage,
            double dt
    ) {
        if (!enabled) {
            resetController();
            motor.setPower(0.0);
            return 0.0;
        }

        if (dt <= 0.0 || dt > 0.1) {
            dt = 0.02;
        }

        double measuredRPM = getMeasuredRPM();
        double targetRPM = Math.max(0.0, TARGET_RPM);

        rpmError = targetRPM - measuredRPM;

        // Proportional output
        pOutput = PID_P * rpmError;

        // Derivative on measurement
        if (wasEnabled) {
            double rpmChange = measuredRPM - previousMeasuredRPM;
            dOutput = -PID_D * (rpmChange / dt);
        } else {
            dOutput = 0.0;
        }

        // Voltage compensation
        if (batteryVoltage > 0.0 && REFERENCE_VOLTAGE > 0.0) {
            voltageScale = REFERENCE_VOLTAGE / batteryVoltage;
            voltageScale = Math.max(0.85, Math.min(1.20, voltageScale));
        } else {
            voltageScale = 1.0;
        }

        // Feedforward based on target RPM
        feedforwardOutput = FF_KV * targetRPM * voltageScale;

        // Candidate integral
        double candidateIntegral = integral;

        if (PID_I != 0.0) {
            candidateIntegral += rpmError * dt;

            // Limit the integral contribution
            double maxIntegralMagnitude =
                    MAX_INTEGRAL_OUTPUT / Math.abs(PID_I);

            candidateIntegral = Math.max(
                    -maxIntegralMagnitude,
                    Math.min(maxIntegralMagnitude, candidateIntegral)
            );
        } else {
            integral = 0.0;
            candidateIntegral = 0.0;
        }

        double candidateIOutput = PID_I * candidateIntegral;

        double candidateOutput =
                feedforwardOutput
                        + pOutput
                        + candidateIOutput
                        + dOutput;

        // Anti-windup
        if ((candidateOutput <= MAX_POWER && candidateOutput >= 0.0)
                || (candidateOutput > MAX_POWER && rpmError < 0.0)
                || (candidateOutput < 0.0 && rpmError > 0.0)) {

            integral = candidateIntegral;
        }

        iOutput = PID_I * integral;
        iOutput = Math.max(
                -MAX_INTEGRAL_OUTPUT,
                Math.min(MAX_INTEGRAL_OUTPUT, iOutput)
        );

        double totalOutput =
                feedforwardOutput
                        + pOutput
                        + iOutput
                        + dOutput;

        commandedPower = Math.max(
                0.0,
                Math.min(MAX_POWER, totalOutput)
        );

        motor.setPower(commandedPower);

        previousMeasuredRPM = measuredRPM;
        wasEnabled = true;

        return commandedPower;
    }

    private void resetController() {
        integral = 0.0;
        previousMeasuredRPM = 0.0;

        commandedPower = 0.0;
        pOutput = 0.0;
        iOutput = 0.0;
        dOutput = 0.0;
        feedforwardOutput = 0.0;
        voltageScale = 1.0;
        rpmError = 0.0;

        wasEnabled = false;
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

    public double getCommandedPower() {
        return commandedPower;
    }

    public double getRPMError() {
        return rpmError;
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

    public void stop() {
        resetController();
        motor.setPower(0.0);
    }
}
