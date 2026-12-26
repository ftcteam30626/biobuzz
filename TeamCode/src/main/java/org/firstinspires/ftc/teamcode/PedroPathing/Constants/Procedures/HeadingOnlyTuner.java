package org.firstinspires.ftc.teamcode.PedroPathing.Constants.Procedures;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.Function;

/**
 * Runs only the heading steps of the Foresight tuner, so they can be repeated without running the
 * whole tuner. First it spins the robot once and compares the Pinpoint's turn-speed output with the
 * turn speed worked out from its heading, to show whether that signal is usable. Then it runs the
 * Heading Tuner and the Heading Braking steps. If the Heading Tuner fails, the signal-check result is
 * still shown.
 */
public class HeadingOnlyTuner extends Procedure {
    private final Function<HardwareMap, Localizer> localizerFunction;
    private final Function<HardwareMap, Drivetrain> drivetrainFunction;

    public HeadingOnlyTuner(Function<HardwareMap, Localizer> localizerFunction,
                            Function<HardwareMap, Drivetrain> drivetrainFunction) {
        super("Heading Only Tuner", "Runs only the heading steps of the Foresight tuner, after a check of the Pinpoint's turn-speed signal.");
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
    }

    @Override
    public void run() throws InterruptedException {
        String signal = runOpMode(new HeadingSignalCheck(localizerFunction, drivetrainFunction));
        RobotLog.ii("HeadingOnlyTuner", signal.replace("\n", " | "));
        confirmation("Heading signal check", signal + "\nPress confirm to continue.");
        result("Heading signal check", signal);

        HeadingTuner headingTuner = new HeadingTuner(localizerFunction, drivetrainFunction);
        double headingKp;
        try {
            headingKp = runOpMode(headingTuner);
        } catch (RuntimeException e) {
            RobotLog.ee("HeadingOnlyTuner", "Heading Tuner failed: " + e.getMessage());
            result("Heading Tuner", "failed: " + e.getMessage());
            return;
        }

        double k = headingTuner.measuredK();
        double tau = headingTuner.measuredTau();
        double peak = headingTuner.measuredPeakTurnPerPower();

        String summary = String.format(Locale.US,
                "heading kP = %.3f\nK (turn speed per unit power, rad/s) = %.4f\ntau (s) = %.4f\npeak turn speed per unit power = %.4f\nalpha = %.2f",
                headingKp, k, tau, peak, HeadingTuner.ALPHA);
        RobotLog.ii("HeadingOnlyTuner", summary.replace("\n", " | "));
        confirmation("Heading Tuner result", summary + "\nPress confirm to continue.");

        List<Double> headingBraking = runOpMode(new HeadingBraking(localizerFunction, drivetrainFunction));
        double headingLinear = headingBraking.get(0);
        double headingQuadratic = headingBraking.get(1);
        RobotLog.ii("HeadingOnlyTuner", "heading braking linear = %.6f quadratic = %.6f", headingLinear, headingQuadratic);

        result("heading kP", headingKp);
        result("K (turn speed per unit power)", k);
        result("tau (s)", tau);
        result("peak turn speed per unit power", peak);
        result("headingBrakingLinearCoefficient", headingLinear);
        result("headingBrakingQuadraticCoefficient", headingQuadratic);
    }
}

/**
 * Spins the robot in place at the Heading Tuner's power for 1.2 s and compares the Pinpoint's
 * turn-speed output (omega) with the turn speed worked out from how its heading changed.
 */
class HeadingSignalCheck extends TuningOpMode<String> {
    private static final double POWER = 0.4;
    private static final double RUNTIME = 1.2;
    private static final double RATE_WINDOW = 0.3;

    private final Function<HardwareMap, Localizer> localizerFunction;
    private final Function<HardwareMap, Drivetrain> drivetrainFunction;

    HeadingSignalCheck(Function<HardwareMap, Localizer> localizerFunction,
                       Function<HardwareMap, Drivetrain> drivetrainFunction) {
        super("Heading Signal Check", "Spins the robot in place for about 1.2 seconds and compares the Pinpoint's turn-speed output with the turn speed worked out from its heading.", false);
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
    }

    @Override
    protected String runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        localizer.setPose(Pose.zero());
        localizer.update();

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();

        List<Double> times = new ArrayList<>();
        List<Double> omegas = new ArrayList<>();
        List<Double> cumulativeHeading = new ArrayList<>();

        ElapsedTime timer = new ElapsedTime();
        double previousHeading = localizer.pose().heading();
        double total = 0;

        while (timer.seconds() < RUNTIME && !isStopRequested()) {
            localizer.update();
            double heading = localizer.pose().heading();
            total += Angle.normalizeSigned(heading - previousHeading);
            previousHeading = heading;

            times.add(timer.seconds());
            omegas.add(Math.abs(localizer.velocity().omega));
            cumulativeHeading.add(total);

            drivetrain.drive(new DrivePowers(0.0, 0.0, POWER), false);
        }
        drivetrain.stop();

        int n = times.size();
        if (n < 10) {
            throw new IllegalStateException("Heading signal check only got " + n + " samples.");
        }

        double elapsed = times.get(n - 1);
        double peakOmega = 0;
        double lastSum = 0;
        int lastCount = Math.min(15, n);
        for (int i = 0; i < n; i++) {
            peakOmega = Math.max(peakOmega, omegas.get(i));
            if (i >= n - lastCount) lastSum += omegas.get(i);
        }
        double omegaEnd = lastSum / lastCount;

        // Turn speed from heading over the last RATE_WINDOW seconds.
        int from = n - 1;
        while (from > 0 && times.get(n - 1) - times.get(from) < RATE_WINDOW) from--;
        double span = times.get(n - 1) - times.get(from);
        double headingRateEnd = span > 0
                ? Math.abs(cumulativeHeading.get(n - 1) - cumulativeHeading.get(from)) / span
                : 0;

        int drops = 0;
        for (int i = 1; i < n; i++) {
            if (omegas.get(i) < omegas.get(i - 1)) drops++;
        }

        return String.format(Locale.US,
                "samples = %d over %.2f s (%.0f per second)\n"
                        + "total heading turned = %.2f rad\n"
                        + "omega at the end (average of last %d) = %.3f rad/s\n"
                        + "turn speed worked out from heading over last %.1f s = %.3f rad/s\n"
                        + "peak omega = %.3f rad/s\n"
                        + "omega went down between %d of %d samples",
                n, elapsed, n / elapsed,
                Math.abs(total),
                lastCount, omegaEnd,
                RATE_WINDOW, headingRateEnd,
                peakOmega,
                drops, n - 1);
    }
}
