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

    // ==========================================
    // DRIVETRAIN CONFIGURATION
    // ==========================================

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {

        c.frontLeftName.set("leftFront");
        c.backLeftName.set("leftBack");
        c.frontRightName.set("rightFront");
        c.backRightName.set("rightBack");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

    });

    // ==========================================
    // PINPOINT LOCALIZER CONFIGURATION
    // ==========================================

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {

        c.name.set("pinpoint");

        c.podType.set(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        c.offsetUnits.set(DistanceUnit.INCH);
        c.globalDistanceUnit.set(DistanceUnit.INCH);

        // Forward pod - previously forwardPodY
        c.xPodOffset.set(-4.27314645669);
        c.xPodDirection.set(
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );

        // Strafe pod - previously strafePodX
        c.yPodOffset.set(-7.5339448819);
        c.yPodDirection.set(
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

    });

    // ==========================================
    // FORESIGHT CONFIGURATION
    // ==========================================
    // UNTUNED
    // Expected robot mass approximately 13 kg.
    // Replace this entire block with AutoTune
    // results after completing robot assembly.
    // ==========================================

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {

        // Temporary translational controllers

        c.forwardTranslational.set(
                Controller.piecewise(Controller.proportional(0.1))
                        .put(2.5, Controller.proportional(0.3))
        );

        c.strafeTranslational.set(
                Controller.piecewise(Controller.proportional(0.1))
                        .put(2.5, Controller.proportional(0.3))
        );

        // Temporary heading controller

        c.headingFeedback.set(
                Controller.proportional(5.26)
        );

        // Temporary coast and brake controllers

        c.coast.set(
                Controller.proportionalFeedforward(0.01098)
        );

        c.brake.set(
                Controller.proportionalFeedforward(0.00873)
        );

        // Temporary heading braking coefficients

        c.headingBrakeCoefficients.set(
                Vector2D.cartesian(0.05642, 0.00638)
        );

        // Temporary linear braking coefficients

        c.linearBrakeCoefficients.set(
                Matrix.diag(0.10606, 0.08719)
        );

        // Temporary quadratic braking coefficients

        c.quadraticBrakeCoefficients.set(
                Matrix.diag(0.001466, 0.001384)
        );

        // Old robot velocities - temporary
        // Units are inches per second

        c.maxAchievableForwardVelocity.set(73.80162421);
        c.maxAchievableStrafeVelocity.set(54.0536534194);

        // Old robot deceleration - temporary
        // Pedro 3 requires positive values
        // Units are inches per second squared

        c.naturalForwardDeceleration.set(55.09376904);
        c.naturalStrafeDeceleration.set(69.73325289);

    });

    // ==========================================
    // CREATE FOLLOWER
    // ==========================================

    public static Follower create(HardwareMap hardwareMap) {

        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );

    }

    // Compatibility with existing OpModes

    public static Follower createFollower(HardwareMap hardwareMap) {
        return create(hardwareMap);
    }
}