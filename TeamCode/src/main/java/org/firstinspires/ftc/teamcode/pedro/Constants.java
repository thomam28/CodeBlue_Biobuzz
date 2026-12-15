package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FLW");
        c.frontRightName.set("FRW");
        c.backLeftName.set("BLW");
        c.backRightName.set("BRW");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpointOdometry");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(5.503322571281373);
        c.yPodOffset.set(-1.5661705197311764);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.215664636450297);
                Controller secondaryTranslationalForward = Controller.proportional(0.07968232050316626);
                Controller primaryTranslationalLateral = Controller.proportional(0.2712385785125219);
                Controller secondaryTranslationalLateral = Controller.proportional(0.10021540713207752);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015583248225837718));
                c.brake.set(Controller.proportionalFeedforward(0.01324576099196206));

                c.headingFeedback.set(Controller.proportional(3.355069616004712));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04823140105388168, 0.00485992415811399));

                c.linearBrakeCoefficients.set(Matrix.diag(0.04530182342615343, 0.03192881159729806));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018676981744937295, 0.0017084635561908875));

                c.maxAchievableForwardVelocity.set(66.65327420919678);
                c.maxAchievableStrafeVelocity.set(58.50123708308581);
                c.naturalForwardDeceleration.set(35.97718216934169);
                c.naturalStrafeDeceleration.set(55.209959059921);
            }
    );
}