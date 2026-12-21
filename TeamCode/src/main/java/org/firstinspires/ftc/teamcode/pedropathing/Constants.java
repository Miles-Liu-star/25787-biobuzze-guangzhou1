package org.firstinspires.ftc.teamcode.pedropathing;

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
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.Config;

import java.util.OptionalDouble;

/** Pedro-Pathing/Quickstart 的广州 1 硬件入口。Pedro 路径使用英寸、弧度。 */
public final class Constants {
    private Constants() {}
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("0");
        c.frontRightName.set("2");
        c.backLeftName.set("1");
        c.backRightName.set("3");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-4.287136620255192);
        c.yPodOffset.set(-7.56282776540343);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3146113490252368);
                Controller secondaryTranslationalForward = Controller.proportional(0.11624048689475301);
                Controller primaryTranslationalLateral = Controller.proportional(2.9726807728021116);
                Controller secondaryTranslationalLateral = Controller.proportional(1.0983261140572202);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01271530900013323));
                c.brake.set(Controller.proportionalFeedforward(0.010808012650113245));

                c.headingFeedback.set(Controller.proportional(1.9955967874099223));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05796948867919897, 0.0051926004457374265));

                c.linearBrakeCoefficients.set(Matrix.diag(0.17740750292527038, 0.050048528361941444));
                c.quadraticBrakeCoefficients.set(Matrix.diag(6.848259810146118E-4, 0.0));

                c.maxAchievableForwardVelocity.set(79.12380205157649);
                c.maxAchievableStrafeVelocity.set(57.23341248707084);
                c.naturalForwardDeceleration.set(41.11194638538443);
                c.naturalStrafeDeceleration.set(389.59421137086065);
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