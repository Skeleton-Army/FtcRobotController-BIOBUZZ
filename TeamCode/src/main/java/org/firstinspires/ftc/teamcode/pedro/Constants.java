package org.firstinspires.ftc.teamcode.pedro;

import androidx.annotation.NonNull;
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
import org.firstinspires.ftc.teamcode.consts.Bots;

public class Constants {
    private static final MecanumConfig primaryDrivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    private static final PinpointConfig primaryLocalizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(6.420101035115524);
        c.yPodOffset.set(1.9679079823398964);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    private static final ForesightConfig primaryForesightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.40488023385255834);
        Controller secondaryTranslationalForward = Controller.proportional(0.14959242780942278);
        Controller primaryTranslationalLateral = Controller.proportional(0.7883712971927858);
        Controller secondaryTranslationalLateral = Controller.proportional(0.2912821286437014);

        c.forwardTranslational.set(
                Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(
                Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.01280846618179506));
        c.brake.set(Controller.proportionalFeedforward(0.0108871962545258));

        c.headingFeedback.set(Controller.proportional(3.4370188714877297));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06047774821133876, 0.005733902043925287));

        c.linearBrakeCoefficients.set(Matrix.diag(0.07098829371825878, 0.07758774143439338));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.002410173765079661, 0.0017551404282260537));

        c.maxAchievableForwardVelocity.set(70.44914267681189);
        c.maxAchievableStrafeVelocity.set(51.210540478029614);
        c.naturalForwardDeceleration.set(38.3806034696496);
        c.naturalStrafeDeceleration.set(69.41922000871357);
    });

    private static final MecanumConfig secondaryDrivetrainConfig = primaryDrivetrainConfig;

    private static final PinpointConfig secondaryLocalizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-6.335682305764026);
        c.yPodOffset.set(0.775466077909695);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    private static final ForesightConfig secondaryForesightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.3297522378086208);
        Controller secondaryTranslationalForward = Controller.proportional(0.121834640728214);
        Controller primaryTranslationalLateral = Controller.proportional(0.5922734795486303);
        Controller secondaryTranslationalLateral = Controller.proportional(0.21882922485437675);

        c.forwardTranslational.set(
                Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(
                Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.018305172587183352));
        c.brake.set(Controller.proportionalFeedforward(0.01555939669910585));

        c.headingFeedback.set(Controller.proportional(5.419311110933405));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04016036204296919, 0.010194438403142173));

        c.linearBrakeCoefficients.set(Matrix.diag(0.033870787843549605, 0.054950699392407557));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0037526025874617132, 0.0028020313919663964));

        c.maxAchievableForwardVelocity.set(56.063148862282524);
        c.maxAchievableStrafeVelocity.set(42.3314184194404);
        c.naturalForwardDeceleration.set(36.73582384251759);
        c.naturalStrafeDeceleration.set(65.9358118747678);
    });

    @NonNull
    public static Follower create(HardwareMap h, PinpointLocalizer.ResetMode resetMode) {
        if (Bots.ACTIVE == Bots.SECONDARY) {
            return createSecondary(h, resetMode);
        }
        return createPrimary(h, resetMode);
    }

    public static Follower createPrimary(HardwareMap h, PinpointLocalizer.ResetMode resetMode) {
        primaryLocalizerConfig.resetMode.set(resetMode);

        return new Follower(
                new PinpointLocalizer(h, primaryLocalizerConfig),
                new Mecanum(h, primaryDrivetrainConfig),
                new Foresight(primaryForesightConfig));
    }

    public static Follower createSecondary(HardwareMap h, PinpointLocalizer.ResetMode resetMode) {
        secondaryLocalizerConfig.resetMode.set(resetMode);

        return new Follower(
                new PinpointLocalizer(h, secondaryLocalizerConfig),
                new Mecanum(h, secondaryDrivetrainConfig),
                new Foresight(secondaryForesightConfig));
    }

    /**
     * Default follower creation method.
     */
    @NonNull
    public static Follower create(HardwareMap h) {
        return create(h, PinpointLocalizer.ResetMode.RECALIBRATE_IMU);
    }

    /**
     * Creates a follower that doesn't reset the pinpoint pose at the start.
     * This is useful for TeleOp when the robot continues off where the autonomous ended.
     */
    @NonNull
    public static Follower createWithoutReset(HardwareMap h) {
        return create(h, PinpointLocalizer.ResetMode.NONE);
    }

    public static MecanumConfig getMecanumConfig() {
        if (Bots.ACTIVE == Bots.SECONDARY) {
            return secondaryDrivetrainConfig;
        }
        return primaryDrivetrainConfig;
    }

    public static PinpointConfig getPinpointConfig() {
        if (Bots.ACTIVE == Bots.SECONDARY) {
            return secondaryLocalizerConfig;
        }
        return primaryLocalizerConfig;
    }

    public static ForesightConfig getForesightConfig() {
        if (Bots.ACTIVE == Bots.SECONDARY) {
            return secondaryForesightConfig;
        }

        return primaryForesightConfig;
    }
}
