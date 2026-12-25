package org.firstinspires.ftc.teamcode.PedroPathing.Constants;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;import com.pedropathing.revhub.localizers.PinpointLocalizer;import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants.Procedures.DecelerationOnlyTuner;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants.Procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants.Procedures.HeadingOnlyTuner;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants.Procedures.MecanumTuner;import org.firstinspires.ftc.teamcode.PedroPathing.Constants.Procedures.PinpointTuner;import org.firstinspires.ftc.teamcode.PedroPathing.Constants.Procedures.Tests;

public class Tuning {
    // Tuners go here
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner((hardwareMap) -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig), (hardwareMap) -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }
    @Tuner
    public static Procedure headingOnlyTuner() {
        return new HeadingOnlyTuner((hardwareMap) -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig), (hardwareMap) -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }
    @Tuner
    public static Procedure decelerationOnlyTuner() {
        return new DecelerationOnlyTuner((hardwareMap) -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig), (hardwareMap) -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }
    @Tuner
    public static Procedure tests() {
        return new Tests(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig), (hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig)), () -> new Foresight(Constants.foresightConfig));
    }
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }
}
