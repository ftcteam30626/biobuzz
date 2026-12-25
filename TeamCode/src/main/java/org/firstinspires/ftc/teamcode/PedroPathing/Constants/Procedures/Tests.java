package org.firstinspires.ftc.teamcode.PedroPathing.Constants.Procedures;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Function;
import java.util.function.Supplier;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

public class Tests extends Procedure {
    enum Test {
        @DisplayName("Hold Test")
        HOLD,
        @DisplayName("Line Test")
        LINE,
        @DisplayName("Curve Test")
        CURVED,
        @DisplayName("Interpolation Test")
        INTERPOLATION_CURVED,
        @DisplayName("Localization Test")
        LOCALIZATION,
        @DisplayName("Odometry Test")
        ODOMETRY,
        @DisplayName("Driving Test")
        DRIVING,
        @DisplayName("Pose Test")
        POSE
    }
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    Function<HardwareMap, Localizer> localizerFunction;
    Supplier<Algorithm> algorithmSupplier;
    Function<HardwareMap, Follower> followerFunction;

    public Tests(Function<HardwareMap, Drivetrain> drivetrainFunction, Function<HardwareMap, Localizer> localizerFunction, Supplier<Algorithm> algorithmSupplier) {
        super("Tests", "A procedure for testing the Follower.");
        this.drivetrainFunction = drivetrainFunction;
        this.localizerFunction = localizerFunction;
        this.algorithmSupplier = algorithmSupplier;
    }

    @Override
    public void run() throws InterruptedException {
        boolean completed = false;
        boolean algorithm = true, localizer = true, drivetrain = true;

        if (algorithmSupplier == null)
            algorithm = false;

        if (localizerFunction == null)
            localizer = false;

        if (drivetrainFunction == null)
            drivetrain = false;

        if (algorithm && localizer && drivetrain)
            followerFunction = (hardwareMap) -> new Follower(localizerFunction.apply(hardwareMap), drivetrainFunction.apply(hardwareMap), algorithmSupplier.get());

        Inputs inputs = inputs("Select", "Select");
        Inputs.Field<Test> selectedTest = inputs.e("Test", Test.class).withDefault(Test.LINE);
        Inputs.Field<Double> distance = inputs.d("Distance").withDefault(48.0);

        awaitInputs(inputs);

        switch (selectedTest.get()) {
            case HOLD:
                if (!algorithm)
                    throw new IllegalArgumentException("Algorithm is required for Hold Test.");
                completed = runOpMode(new TestsHold(followerFunction));
                break;
            case LINE:
                if (!algorithm)
                    throw new IllegalArgumentException("Algorithm is required for Hold Test.");
                completed = runOpMode(new TestsLine(followerFunction, distance.get()));
                break;
            case CURVED:
                if (!algorithm)
                    throw new IllegalArgumentException("Algorithm is required for Hold Test.");
                completed = runOpMode(new TestsCurve(followerFunction, distance.get()));
                break;
            case INTERPOLATION_CURVED:
                if (!algorithm)
                    throw new IllegalArgumentException("Algorithm is required for Hold Test.");
                completed = runOpMode(new TestsInterpolation(followerFunction, distance.get()));
                break;
            case LOCALIZATION:
                if (!drivetrain)
                    throw new IllegalArgumentException("Drivetrain is required for Localization Test.");
                if (!localizer)
                    throw new IllegalArgumentException("Localizer is required for Localization Test.");
                completed = runOpMode(new TestsLocalization(drivetrainFunction, localizerFunction));
                break;
            case ODOMETRY:
                if (!drivetrain)
                    throw new IllegalArgumentException("Drivetrain is required for Odometry Test.");
                if (!localizer)
                    throw new IllegalArgumentException("Localizer is required for Odometry Test.");
                completed = runOpMode(new TestsOdometry(drivetrainFunction, localizerFunction));
                if (!completed)
                    abort("Failed odometry test. Please check your odometry pods and ensure they are functioning correctly.");
                break;
            case POSE:
                if (!localizer)
                    throw new IllegalArgumentException("Localizer is required for Pose Test.");
                completed = runOpMode(new TestsPose(localizerFunction));
                break;
            case DRIVING:
                if (!drivetrain)
                    throw new IllegalArgumentException("Drivetrain is required for Driving Test.");
                completed = runOpMode(new TestsDriving(drivetrainFunction));
                break;
        }

        if (selectedTest.get() == Test.LINE || selectedTest.get() == Test.CURVED)
            result("Follower log", FollowerLogger.text());
        result("Completed", completed);
    }
}

class TestsHold extends TuningOpMode<Boolean> {
    Function<HardwareMap, Follower> followerFunction;

    public TestsHold(Function<HardwareMap, Follower> followerFunction) {
        super("Hold Test", "Tests the Follower's ability to hold a position.", true);
        this.followerFunction = followerFunction;
    }

    @Override
    public Boolean runTuningOpMode() throws InterruptedException {
        Follower follower = followerFunction.apply(hardwareMap);
        follower.setPose(Pose.zero());
        Thread.sleep(1000);
        waitForStart();
        follower.setPose(Pose.zero());
        follower.update();
        follower.hold(Pose.zero());
        while (opModeIsActive()) {
            follower.update();
        }
        return true;
    }
}

class TestsLine extends TuningOpMode<Boolean> {
    Function<HardwareMap, Follower> followerFunction;
    double distance;

    public TestsLine(Function<HardwareMap, Follower> followerFunction, double distance) {
        super("Line Test", "Tests the Follower's ability to follow a line.", true);
        this.followerFunction = followerFunction;
        this.distance = distance;
    }

    @Override
    public Boolean runTuningOpMode() throws InterruptedException {
        Follower follower = followerFunction.apply(hardwareMap);
        follower.setPose(Pose.zero());

        boolean forward = true;

        Path path1 = line(Pose.zero(), new Pose(distance,0, 0)).constant(0);
        Path path2 = line(new Pose(distance,0, 0), Pose.zero()).constant(0);

        Thread.sleep(1000);
        waitForStart();
        follower.setPose(Pose.zero());
        follower.update();
        follower.follow(path1);
        FollowerLogger.reset();

        while (opModeIsActive()) {
            follower.update();
            FollowerLogger.sample(follower);
            if (follower.atParametricEnd()) {
                if (forward) {
                    follower.follow(path2);
                } else {
                    follower.follow(path1);
                }
                forward = !forward;
            }
        }
        return true;
    }
}

/**
 * Records a few seconds of follower internals so they can be copied from the web page
 * after the test is stopped. Diagnostic only; it does not change how the robot drives.
 */
final class FollowerLogger {
    private static final double INTERVAL = 0.15;
    private static final int MAX_LINES = 130;
    private static final StringBuilder lines = new StringBuilder();
    private static long startNano;
    private static double lastSample;
    private static int count;
    private static String text = "";

    static void reset() {
        lines.setLength(0);
        startNano = System.nanoTime();
        lastSample = -1;
        loops = 0;
        lastRateTime = 0;
        count = 0;
        text = "";
    }

    static String text() {
        return text;
    }

    private static int loops;
    private static double lastRateTime;

    static void sample(Follower follower) {
        double t = (System.nanoTime() - startNano) / 1e9;
        loops++;
        if (count >= MAX_LINES || t - lastSample < INTERVAL) return;
        double hz = loops / Math.max(1e-6, t - lastRateTime);
        loops = 0;
        lastRateTime = t;
        lastSample = t;
        count++;
        try {
            java.util.Map<String, Object> a = follower.debug().algorithm();
            java.util.Map<String, Object> f = follower.debug().followState();
            java.util.Map<String, Object> d = follower.debug().drivetrain();
            lines.append(String.format(java.util.Locale.US, "t=%.1f loopHz=%.0f mode=%s", t, hz, f == null ? "?" : f.get("mode")));
            if (d != null) {
                lines.append(String.format(java.util.Locale.US, " wheels(FL,FR,BL,BR)=(%s,%s,%s,%s)",
                        d.get("leftFrontWheelPower"), d.get("rightFrontWheelPower"),
                        d.get("leftBackWheelPower"), d.get("rightBackWheelPower")));
            }
            if (a == null) {
                lines.append(" (no algorithm data)\n");
            } else {
                for (String key : new String[]{"pose", "twist", "closestT", "remainingDistance", "tangentialSpeed",
                        "translationalError", "headingError", "headingPower", "headingFeedforward",
                        "driveVector", "translationalVector"}) {
                    lines.append(' ').append(key).append('=').append(a.get(key));
                }
                lines.append('\n');
            }
        } catch (RuntimeException e) {
            lines.append("t=").append(t).append(" log error: ").append(e).append('\n');
        }
        text = lines.toString();
    }
}

class TestsCurve extends TuningOpMode<Boolean> {
    Function<HardwareMap, Follower> followerFunction;
    double distance;

    public TestsCurve(Function<HardwareMap, Follower> followerFunction, double distance) {
        super("Curve Test", "Tests the Follower's ability to follow a curve.", true);
        this.followerFunction = followerFunction;
        this.distance = distance;
    }

    @Override
    public Boolean runTuningOpMode() throws InterruptedException {
        Follower follower = followerFunction.apply(hardwareMap);
        follower.setPose(Pose.zero());

        boolean forward = true;

        Path path1 = curve(Pose.zero(), new Pose(distance + 0,0), new Pose(distance,distance)).tangent();
        Path path2 = curve(new Pose(distance,distance), new Pose(distance,0), Pose.zero()).tangent();

        Thread.sleep(1000);
        waitForStart();
        follower.setPose(Pose.zero());
        follower.update();
        follower.follow(path1);
        FollowerLogger.reset();

        while (opModeIsActive()) {
            follower.update();
            FollowerLogger.sample(follower);
            if (follower.atParametricEnd()) {
                if (forward) {
                    follower.follow(path2);
                } else {
                    follower.follow(path1);
                }
                forward = !forward;
            }
        }
        return true;
    }
}

class TestsInterpolation extends TuningOpMode<Boolean> {
    Function<HardwareMap, Follower> followerFunction;
    double distance;

    public TestsInterpolation(Function<HardwareMap, Follower> followerFunction, double distance) {
        super("Interpolation Curve Test", "Tests the Follower's ability to follow a curve with several interpolations.", true);
        this.followerFunction = followerFunction;
        this.distance = distance;
    }

    @Override
    public Boolean runTuningOpMode() throws InterruptedException {
        Follower follower = followerFunction.apply(hardwareMap);
        follower.setPose(Pose.zero());

        boolean forward = true;

        Path path1 = curve(Pose.zero(), new Pose(distance + 0,0), new Pose(distance,distance)).heading((curve, t) -> Math.PI);
        Path path2 = curve(new Pose(distance,distance), new Pose(distance,0), Pose.zero()).heading(Interpolator.piecewise().until(0.5, Interpolator.tangent).until(1.0, Interpolator.constant(0)));

        Thread.sleep(1000);
        waitForStart();
        follower.setPose(Pose.zero());
        follower.update();
        follower.follow(path1);

        while (opModeIsActive()) {
            follower.update();
            if (follower.atParametricEnd()) {
                if (forward) {
                    follower.follow(path2);
                } else {
                    follower.follow(path1);
                }
                forward = !forward;
            }
        }
        return true;
    }
}

class TestsLocalization extends TuningOpMode<Boolean> {
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    Function<HardwareMap, Localizer> localizerFunction;
    private final com.bylazar.telemetry.TelemetryManager panels =
            com.bylazar.telemetry.PanelsTelemetry.INSTANCE.getTelemetry();

    public TestsLocalization(Function<HardwareMap, Drivetrain> drivetrainFunction, Function<HardwareMap, Localizer> localizerFunction) {
        super("Localization Test", "Verifies localization and manual control.", true);
        this.drivetrainFunction = drivetrainFunction;
        this.localizerFunction = localizerFunction;
    }

    @Override
    public Boolean runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        localizer.setPose(Pose.zero());

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        initHubImu();

        while (opModeIsActive()) {
            drivetrain.drive(new DrivePowers(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x), true);
            localizer.update();
            telemetry.addData("Pose", localizer.pose());
            panels.addData("Pose", localizer.pose());
            try {
                com.qualcomm.hardware.gobilda.GoBildaPinpointDriver pp =
                        hardwareMap.get(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.class, "pinpointComputer");
                telemetry.addData("Pinpoint offsets in use (in)", String.format(java.util.Locale.US, "x=%.3f y=%.3f",
                        pp.getXOffset(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH),
                        pp.getYOffset(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH)));
                panels.addData("Pinpoint offsets in use (in)", String.format(java.util.Locale.US, "x=%.3f y=%.3f",
                        pp.getXOffset(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH),
                        pp.getYOffset(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH)));
            } catch (RuntimeException e) {
                telemetry.addData("Pinpoint offsets", "unavailable: " + e);
                panels.addData("Pinpoint offsets", "unavailable: " + e);
            }
            // Diagnostic: Control Hub IMU angles, to compare against the Pinpoint heading while pushing the robot.
            if (hubImu != null) {
                try {
                    com.qualcomm.robotcore.hardware.IMU imu = hubImu;
                    org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
                    telemetry.addData("Hub IMU yaw/pitch/roll (deg)", String.format(java.util.Locale.US, "%.1f / %.1f / %.1f",
                            a.getYaw(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES),
                            a.getPitch(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES),
                            a.getRoll(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES)));
                    panels.addData("Hub IMU yaw/pitch/roll (deg)", String.format(java.util.Locale.US, "%.1f / %.1f / %.1f",
                            a.getYaw(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES),
                            a.getPitch(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES),
                            a.getRoll(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES)));
                } catch (RuntimeException e) {
                    telemetry.addData("Hub IMU", "error: " + e);
                    panels.addData("Hub IMU", "error: " + e);
                }
            } else {
                telemetry.addData("Hub IMU", "unavailable");
                panels.addData("Hub IMU", "unavailable");
            }
            telemetry.addData("Pinpoint heading (deg)", String.format(java.util.Locale.US, "%.1f", Math.toDegrees(localizer.pose().heading())));
            panels.addData("Pinpoint heading (deg)", String.format(java.util.Locale.US, "%.1f", Math.toDegrees(localizer.pose().heading())));
            panels.update(telemetry); // Sends to Panels and the Driver Station.
        }
        return true;
    }

    private com.qualcomm.robotcore.hardware.IMU hubImu;

    private void initHubImu() {
        try {
            hubImu = hardwareMap.get(com.qualcomm.robotcore.hardware.IMU.class, "imu");
            hubImu.initialize(new com.qualcomm.robotcore.hardware.IMU.Parameters(
                    new com.qualcomm.hardware.rev.RevHubOrientationOnRobot(
                            com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection.UP,
                            com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            hubImu.resetYaw();
        } catch (RuntimeException e) {
            hubImu = null;
        }
    }
}

class TestsOdometry extends TuningOpMode<Boolean> {
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    Function<HardwareMap, Localizer> localizerFunction;

    public enum Test {
        FORWARD,
        LEFT,
        TURN,
        IDLE
    }

    private Test test = Test.FORWARD;
    public static double POWER = 0.5;

    double totalHeading;
    double prevHeading;

    private final ElapsedTime timer = new ElapsedTime();

    private boolean passedX = false;
    private boolean passedY = false;
    private boolean passedHeading = false;

    public TestsOdometry(Function<HardwareMap, Drivetrain> drivetrainFunction, Function<HardwareMap, Localizer> localizerFunction) {
        super("Localization Test", "Verifies localization and manual control.", true);
        this.drivetrainFunction = drivetrainFunction;
        this.localizerFunction = localizerFunction;
    }

    @Override
    public Boolean runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        localizer.setPose(Pose.zero());

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());

        timer.reset();

        while (opModeIsActive()) {
            localizer.update();

            if (localizer.pose().x() != Pose.zero().x() || localizer.pose().y() != Pose.zero().y() || localizer.pose().heading() != Pose.zero().heading()) {
                double currentHeading = localizer.pose().heading();
                totalHeading += Angle.normalizeSigned(currentHeading - prevHeading);
                prevHeading = currentHeading;
            }

            switch (test) {
                case FORWARD:
                    drivetrain.drive(new DrivePowers(POWER, 0, 0), false);

                    if (timer.seconds() > 1) {
                        test = Test.LEFT;
                        timer.reset();
                    }
                    break;
                case LEFT:
                    drivetrain.drive(new DrivePowers(0, POWER, 0), false);

                    if (timer.seconds() > 1) {
                        test = Test.TURN;
                        timer.reset();

                        prevHeading = localizer.pose().heading();
                        totalHeading = 0;
                    }
                    break;
                case TURN:
                    drivetrain.drive(new DrivePowers(0, 0, POWER), false);

                    if (timer.seconds() > 1) {
                        test = Test.IDLE;
                        timer.reset();
                    }
                    break;
                case IDLE:
                    drivetrain.drive(new DrivePowers(0, 0, 0), true);

                    telemetry.addData("Test", "Completed");

                    Pose pose = localizer.pose();

                    if (pose.x() < 0)
                        telemetry.addData("xPod Direction", "Flipped");
                    else if (pose.x() < 2)
                        telemetry.addData("xPod Resolution", "Too high");
                    else if (pose.x() > 144)
                        telemetry.addData("xPod Resolution", "Too low");
                    else {
                        telemetry.addData("xPod", "Good");
                        passedX = true;
                    }

                    if (pose.y() < 0)
                        telemetry.addData("yPod Direction", "Flipped");
                    else if (pose.y() < 2)
                        telemetry.addData("yPod Resolution", "Too high");
                    else if (pose.y() > 144)
                        telemetry.addData("yPod Resolution", "Too low");
                    else {
                        telemetry.addData("yPod", "Good");
                        passedY = true;
                    }

                    if (totalHeading < 0)
                        telemetry.addData("Heading Direction", "Flipped");
                    else if (totalHeading < 0.02)
                        telemetry.addData("Heading Resolution", "Too high");
                    else if (totalHeading > 2 * Math.PI)
                        telemetry.addData("Heading Resolution", "Too low");
                    else {
                        telemetry.addData("Heading", "Good");
                        passedHeading = true;
                    }

                    break;
            }

            telemetry.addData("Pose", localizer.pose());
            telemetry.update();
        }
        return passedX && passedY && passedHeading;
    }
}

class TestsDriving extends TuningOpMode<Boolean> {
    Function<HardwareMap, Drivetrain> drivetrainFunction;

    public TestsDriving(Function<HardwareMap, Drivetrain> drivetrainFunction) {
        super("Driving Test", "Tests raw drivetrain control without localization.", true);
        this.drivetrainFunction = drivetrainFunction;
    }

    @Override
    public Boolean runTuningOpMode() throws InterruptedException {
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);
        waitForStart();
        while (opModeIsActive()) {
            drivetrain.drive(new DrivePowers(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x), true);
        }
        return true;
    }
}

class TestsPose extends TuningOpMode<Boolean> {
    Function<HardwareMap, Localizer> localizerFunction;

    public TestsPose(Function<HardwareMap, Localizer> localizerFunction) {
        super("Pose Test", "Verifies localizer output without a drivetrain.", true);
        this.localizerFunction = localizerFunction;
    }

    @Override
    public Boolean runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        while (opModeIsActive()) {
            localizer.update();
            telemetry.addData("Pose", localizer.pose());
            telemetry.update();
        }
        return true;
    }
}


