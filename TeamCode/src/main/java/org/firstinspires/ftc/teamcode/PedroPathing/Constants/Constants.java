package org.firstinspires.ftc.teamcode.PedroPathing.Constants;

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
                new Foresight(foresightConfig));
    }
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpointComputer");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.344573073499785); // from Pinpoint Tuner offsets step (was 1.75)
        c.yPodOffset.set(-6.732264841635397); // from Pinpoint Tuner offsets step (was -7.1)
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig( c -> {
        // Old tuner values (far too high; saturated power so the robot never drove): forward 0.9667 / 0.3572, strafe 9.7767 / 3.6122
        Controller primaryTranslationalForward = Controller.proportional(0.08);
        Controller secondaryTranslationalForward = Controller.proportional(0.08);
        Controller primaryTranslationalLateral = Controller.proportional(0.10);
        Controller secondaryTranslationalLateral = Controller.proportional(0.10);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.014132467431112251));
        c.brake.set(Controller.proportionalFeedforward(0.012012597316445413));

        c.headingFeedback.set(Controller.proportional(0.7));
        // Old tuner value: Vector2D.cartesian(0.12479269054675902, -0.003634363092116352). Zeroed to test pure-P heading (spin prediction caused oscillation).
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0, 0.0));

        c.linearBrakeCoefficients.set(Matrix.diag(0.2059907729659052, 0.022843345042004116));
        c.quadraticBrakeCoefficients.set(Matrix.diag(-0.001237229386147395, -1.1363222325912401E-4));

        c.maxAchievableForwardVelocity.set(63.0);
        c.maxAchievableStrafeVelocity.set(61.0);
        c.naturalForwardDeceleration.set(57.5);
        c.naturalStrafeDeceleration.set(580.0);
        // Fraction of max velocity, not motor power. Cruise power = coast gain * maxPathSpeed * max velocity,
        // so 0.9 gives about 0.8 power (0.014132 * 0.9 * 63). 0.8 here was only about 0.71 power.
        // The rest is headroom for heading/translational correction (full drive power left none).
        c.maxPathSpeed.set(0.9);
            }
    );
}