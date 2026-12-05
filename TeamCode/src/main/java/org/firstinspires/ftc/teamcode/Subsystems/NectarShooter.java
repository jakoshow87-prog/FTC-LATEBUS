package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Config
public class NectarShooter {

    public static double TARGET_RPM = 2200.0;

    private static final double MOTOR_TICKS_PER_REV = 28.0;
    private static final double MOTOR_REVS_PER_FLYWHEEL_REV = 3.0 / 4.0;
    private static final double TICKS_PER_FLYWHEEL_REV =
            MOTOR_TICKS_PER_REV * MOTOR_REVS_PER_FLYWHEEL_REV;

    // Editable in FTC Dashboard
    public static double PID_P = 0.0022;
    public static double PID_I = 0.0;
    public static double PID_D = 0.0002;
    public static double PID_F = 42.56;

    private final DcMotorEx motor;

    private double appliedP = Double.NaN;
    private double appliedI = Double.NaN;
    private double appliedD = Double.NaN;
    private double appliedF = Double.NaN;

    public NectarShooter(HardwareMap hardwareMap, String motorName) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);

        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(0.0);
    }

    public void update(boolean enabled) {
        applyPidfIfChanged();

        double targetTicksPerSecond =
                TARGET_RPM * TICKS_PER_FLYWHEEL_REV / 60.0;

        motor.setVelocity(
                enabled ? targetTicksPerSecond : 0.0
        );
    }

    private void applyPidfIfChanged() {
        if (Double.compare(PID_P, appliedP) != 0
                || Double.compare(PID_I, appliedI) != 0
                || Double.compare(PID_D, appliedD) != 0
                || Double.compare(PID_F, appliedF) != 0) {

            motor.setVelocityPIDFCoefficients(
                    PID_P, PID_I, PID_D, PID_F
            );

            appliedP = PID_P;
            appliedI = PID_I;
            appliedD = PID_D;
            appliedF = PID_F;
        }
    }

    public double getRawVelocity() {
        return motor.getVelocity();
    }

    public double getMeasuredRPM() {
        return motor.getVelocity()
                * 60.0
                / TICKS_PER_FLYWHEEL_REV;
    }

    public double getMotorPower() {
        return motor.getPower();
    }

    public PIDFCoefficients getActivePIDF() {
        return motor.getPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
    }

    public void stop() {
        motor.setVelocity(0.0);
    }
}