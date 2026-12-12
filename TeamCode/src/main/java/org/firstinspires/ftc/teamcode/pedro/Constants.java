package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    // Replace this block with the generated ForesightConfig after running ForesightTuner
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.65);
                Controller secondaryTranslationalForward = Controller.proportional(0.0);
                Controller primaryTranslationalLateral = Controller.proportional(1.1);
                Controller secondaryTranslationalLateral = Controller.proportional(0.35);

                // Keep the 0.5 in forward deadband so braking stays quiet, while tightening lateral to 0.15 in to stop drift
                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(0.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(0.15, primaryTranslationalLateral));

                // Keep smooth cruise feedforward, but set active reverse braking to 0.0 so gears don't chatter
                c.coast.set(Controller.proportionalFeedforward(0.019047783989371833));
                c.brake.set(Controller.proportionalFeedforward(0.0));

                // Slightly firmer heading hold keeps the nose locked at 0° during straight runs
                c.headingFeedback.set(Controller.proportional(2.6));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.10581275685046432, -0.01075179704491671));

                // Cuts throttle slightly earlier so the robot glides right onto the 48-inch mark
                c.linearBrakeCoefficients.set(Matrix.diag(0.32, 0.20));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0, 0.0));

                c.maxAchievableForwardVelocity.set(54.203836325584064);
                c.maxAchievableStrafeVelocity.set(35.48694133425908);
                c.naturalForwardDeceleration.set(105.0);
                c.naturalStrafeDeceleration.set(125.0);
            }
    );









    public static Follower create(HardwareMap h) {
        return new Follower(
                new MecanumEncoderLocalizer(h),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
