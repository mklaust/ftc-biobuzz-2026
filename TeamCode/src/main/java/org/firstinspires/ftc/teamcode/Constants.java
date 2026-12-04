package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-6.222775076317975);
        c.yPodOffset.set(-0.4318124665988712);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });


    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("back_right");
        c.frontRightName.set("back_left");
        c.backLeftName.set("front_right");
        c.backRightName.set("front_left");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });


    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3071701476671872);
                Controller secondaryTranslationalForward = Controller.proportional(0.11349116182551593);
                Controller primaryTranslationalLateral = Controller.proportional(0.8998535971713008);
                Controller secondaryTranslationalLateral = Controller.proportional(0.33247185962384473);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.020095505695762277));
                c.brake.set(Controller.proportionalFeedforward(0.017081179841397936));

                c.headingFeedback.set(Controller.proportional(7.406453158451553));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05643864070177974, 0.004253267335903672));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09728939707938883, 0.07234613656702209));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0011095026254349957, 0.001207375924409143));

                c.maxAchievableForwardVelocity.set(59.46916292020181);
                c.maxAchievableStrafeVelocity.set(50.95745550822023);
                c.naturalForwardDeceleration.set(45.39621303621904);
                c.naturalStrafeDeceleration.set(69.97800920769528);
            }
    );


    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}