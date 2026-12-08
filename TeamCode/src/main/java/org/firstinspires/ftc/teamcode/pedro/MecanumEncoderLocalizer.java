package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Velocity;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class MecanumEncoderLocalizer implements Localizer {

    // 1. CALIBRATION CONSTANTS (Adjust these using the AutoTune Localization / Odometry Test)
    // Example: 96mm (3.7795 in) wheel / 537.7 ticks per rev = 0.02208 in/tick
    public static double FORWARD_INCHES_PER_TICK = 0.10472;
    // Multiplier to compensate for mecanum roller slip during strafing
    public static double STRAFE_MULTIPLIER = 1.02;

    // 2. CONTROL HUB ORIENTATION (Update to match how your Control Hub is mounted)
    public static RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD;

    private final DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private final IMU imu;

    private int lastFL, lastFR, lastBL, lastBR;
    private double lastImuHeadingRad;
    private double headingOffsetRad = 0.0;

    private Pose currentPose = Pose.zero();
    private Velocity currentVelocity = Velocity.zero();
    private long lastUpdateTimeNs;

    public MecanumEncoderLocalizer(HardwareMap h) {
        frontLeft = h.get(DcMotorEx.class, "frontLeft");
        frontRight = h.get(DcMotorEx.class, "frontRight");
        backLeft = h.get(DcMotorEx.class, "backLeft");
        backRight = h.get(DcMotorEx.class, "backRight");

        // Match directions from your Constants.drivetrainConfig
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // Ensure encoders are readable without resetting mid-run
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        imu = h.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR)));

        resetEncodersAndTimer();
    }

    private void resetEncodersAndTimer() {
        lastFL = frontLeft.getCurrentPosition();
        lastFR = frontRight.getCurrentPosition();
        lastBL = backLeft.getCurrentPosition();
        lastBR = backRight.getCurrentPosition();
        lastImuHeadingRad = getRawImuYawRad();
        lastUpdateTimeNs = System.nanoTime();
    }

    private double getRawImuYawRad() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    @Override
    public void update() {
        long now = System.nanoTime();
        double dt = (now - lastUpdateTimeNs) / 1e9;
        lastUpdateTimeNs = now;

        int currFL = frontLeft.getCurrentPosition();
        int currFR = frontRight.getCurrentPosition();
        int currBL = backLeft.getCurrentPosition();
        int currBR = backRight.getCurrentPosition();

        double dFL = (currFL - lastFL) * FORWARD_INCHES_PER_TICK;
        double dFR = (currFR - lastFR) * FORWARD_INCHES_PER_TICK;
        double dBL = (currBL - lastBL) * FORWARD_INCHES_PER_TICK;
        double dBR = (currBR - lastBR) * FORWARD_INCHES_PER_TICK;

        lastFL = currFL;
        lastFR = currFR;
        lastBL = currBL;
        lastBR = currBR;

        // Mecanum forward (+X) and left strafe (+Y) kinematics
        double robotDeltaX = (dFL + dFR + dBL + dBR) / 4.0;
        double robotDeltaY = ((-dFL + dFR + dBL - dBR) / 4.0) * STRAFE_MULTIPLIER;

        // Read heading directly from the Control Hub IMU
        double rawYaw = getRawImuYawRad();
        double dHeading = angleWrap(rawYaw - lastImuHeadingRad);
        lastImuHeadingRad = rawYaw;

        double newHeading = angleWrap(rawYaw + headingOffsetRad);
        double midHeading = angleWrap(newHeading - dHeading / 2.0);

        double cos = Math.cos(midHeading);
        double sin = Math.sin(midHeading);

        double fieldDeltaX = robotDeltaX * cos - robotDeltaY * sin;
        double fieldDeltaY = robotDeltaX * sin + robotDeltaY * cos;

        currentPose = new Pose(
                currentPose.x() + fieldDeltaX,
                currentPose.y() + fieldDeltaY,
                newHeading
        );

        if (dt > 1e-6) {
            currentVelocity = new Velocity(
                    fieldDeltaX / dt,
                    fieldDeltaY / dt,
                    dHeading / dt
            );
        }
    }

    @Override
    public MotionState state() {
        return MotionState.ofVelocity(currentPose, currentVelocity);
    }

    @Override
    public void setPose(Pose setPose) {
        resetEncodersAndTimer();
        headingOffsetRad = angleWrap(setPose.heading() - getRawImuYawRad());
        currentPose = setPose;
        currentVelocity = Velocity.zero();
    }

    @Override
    public void reset() {
        imu.resetYaw();
        resetEncodersAndTimer();
        headingOffsetRad = 0.0;
        currentPose = Pose.zero();
        currentVelocity = Velocity.zero();
    }

    private static double angleWrap(double radians) {
        while (radians > Math.PI) radians -= 2.0 * Math.PI;
        while (radians < -Math.PI) radians += 2.0 * Math.PI;
        return radians;
    }
}
