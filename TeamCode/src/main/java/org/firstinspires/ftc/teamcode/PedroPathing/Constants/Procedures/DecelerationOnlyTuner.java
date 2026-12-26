package org.firstinspires.ftc.teamcode.PedroPathing.Constants.Procedures;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.function.Function;

/**
 * Runs only the Forward Deceleration and Strafe Deceleration steps of the Foresight tuner, several
 * times each, and reports every value and the median. The value of each run is shown as soon as it
 * ends, so the runs can be compared.
 */
public class DecelerationOnlyTuner extends Procedure {
    private final Function<HardwareMap, Localizer> localizerFunction;
    private final Function<HardwareMap, Drivetrain> drivetrainFunction;

    public DecelerationOnlyTuner(Function<HardwareMap, Localizer> localizerFunction,
                                 Function<HardwareMap, Drivetrain> drivetrainFunction) {
        super("Deceleration Only Tuner", "Runs only the forward and strafe deceleration steps, several times each, and shows every value and the median.");
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
    }

    @Override
    public void run() throws InterruptedException {
        Inputs inputs = inputs("Deceleration",
                "The speed to reach before cutting power, in inches per second (about 75% of your max speed works well), and how many times to repeat each step.");
        Inputs.Field<Double> velocity = inputs.d("Velocity").withDefault(45.0);
        Inputs.Field<Double> repeats = inputs.d("Repeats").withDefault(3.0);
        awaitInputs(inputs);

        int count = Math.max(1, (int) Math.round(repeats.get()));
        List<Double> forward = new ArrayList<>();
        List<Double> strafe = new ArrayList<>();

        for (int i = 1; i <= count; i++) {
            double value = step(new ForwardDeceleration(localizerFunction, drivetrainFunction, velocity.get()));
            forward.add(value);
            show(String.format(Locale.US, "Forward Deceleration run %d of %d", i, count), value);
        }
        for (int i = 1; i <= count; i++) {
            double value = step(new StrafeDeceleration(localizerFunction, drivetrainFunction, velocity.get()));
            strafe.add(value);
            show(String.format(Locale.US, "Strafe Deceleration run %d of %d", i, count), value);
        }

        result("Forward Deceleration runs (in/s^2)", join(forward));
        result("Forward Deceleration median (in/s^2)", median(forward));
        result("Strafe Deceleration runs (in/s^2)", join(strafe));
        result("Strafe Deceleration median (in/s^2)", median(strafe));
    }

    private <T> T step(TuningOpMode<T> opMode) throws InterruptedException {
        try {
            return runOpMode(opMode);
        } catch (RuntimeException e) {
            abort(opMode.name + " failed: " + e.getMessage());
            throw e; // not reached: abort() throws
        }
    }

    private void show(String title, double value) throws InterruptedException {
        RobotLog.ii("DecelerationOnlyTuner", "%s = %.3f", title, value);
        confirmation(title, String.format(Locale.US, "Measured value: %.3f in/s^2. Press confirm to continue.", value));
    }

    private static String join(List<Double> values) {
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < values.size(); i++) {
            if (i > 0) text.append(", ");
            text.append(String.format(Locale.US, "%.3f", values.get(i)));
        }
        return text.toString();
    }

    private static double median(List<Double> values) {
        List<Double> sorted = new ArrayList<>(values);
        Collections.sort(sorted);
        int n = sorted.size();
        return n % 2 == 1 ? sorted.get(n / 2) : (sorted.get(n / 2 - 1) + sorted.get(n / 2)) / 2;
    }
}
