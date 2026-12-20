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

    // DRIVETRAIN

    public static MecanumConfig drivetrainConfig =
            new MecanumConfig(c -> {

                c.frontLeftName.set("leftFront");
                c.frontRightName.set("rightFront");
                c.backLeftName.set("leftBack");
                c.backRightName.set("rightBack");

                c.frontLeftDirection.set(
                        DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(
                        DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(
                        DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(
                        DcMotorSimple.Direction.FORWARD);
            });

    // PINPOINT

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.106201960780727);
        c.yPodOffset.set(-6.681254800898323);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // FORESIGHT
    // Temporary values until AutoTune is completed.

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.34878125614846633);
                Controller secondaryTranslationalForward = Controller.proportional(0.12886535454005238);
                Controller primaryTranslationalLateral = Controller.proportional(0.5550030572443132);
                Controller secondaryTranslationalLateral = Controller.proportional(0.20505879969695698);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013528585657592155));
                c.brake.set(Controller.proportionalFeedforward(0.011499297808953332));

                c.headingFeedback.set(Controller.proportional(2.475493490561727));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.059903705787504966, 0.004279281763973019));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11969340695023899, 0.094866345141795));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013248579835357993, 0.001449825977593856));

                c.maxAchievableForwardVelocity.set(73.04064798868721);
                c.maxAchievableStrafeVelocity.set(57.405553208335995);
                c.naturalForwardDeceleration.set(33.0421093967721);
                c.naturalStrafeDeceleration.set(70.27847526286722);
            }
    );
    public static Follower create(HardwareMap hardwareMap) {

        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

}