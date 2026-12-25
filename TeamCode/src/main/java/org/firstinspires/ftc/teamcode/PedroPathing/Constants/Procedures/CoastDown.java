package org.firstinspires.ftc.teamcode.PedroPathing.Constants.Procedures;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;

import java.util.function.BooleanSupplier;

/**
 * Measures how fast the robot slows down once power is cut.
 * <p>
 * The stock deceleration steps averaged the change in speed between consecutive loop passes. On a stop
 * that lasts only a few tenths of a second, a few passes with a tiny time gap produce huge values, and
 * the result varied from 3 to 631 in/s^2 between runs on the same robot. This uses one number for the
 * whole stop instead: the speed lost divided by the time it took.
 */
final class CoastDown {
    /** The robot counts as stopped once its speed stays at or below this (in/s) for {@link #STOPPED_SAMPLES} readings. */
    private static final double STOPPED_SPEED = 2.0;
    private static final int STOPPED_SAMPLES = 3;
    private static final double MAX_SECONDS = 6.0;

    private CoastDown() {}

    /**
     * @param forward true to measure along the robot's forward axis, false for its sideways axis
     * @param startSpeed the speed (in/s, positive) at the moment power was cut
     * @param startNano {@code System.nanoTime()} at the moment power was cut
     * @return the average deceleration in in/s^2, always positive
     */
    static double measure(Localizer localizer, Drivetrain drivetrain, boolean forward,
                          double startSpeed, long startNano, BooleanSupplier stopRequested) throws InterruptedException {
        int stoppedCount = 0;
        long firstStoppedNano = 0;
        double stoppedSum = 0;

        while (true) {
            if (stopRequested.getAsBoolean()) {
                throw new InterruptedException("Stopped before the robot came to rest.");
            }

            drivetrain.stop(false);
            localizer.update();
            double velocity = forward ? localizer.twist().toVector2D().x() : localizer.twist().toVector2D().y();
            double speed = Math.abs(velocity);
            long now = System.nanoTime();

            if ((now - startNano) / 1e9 > MAX_SECONDS) {
                throw new IllegalStateException("The robot did not slow down to rest within " + MAX_SECONDS + " seconds.");
            }

            if (speed <= STOPPED_SPEED) {
                if (stoppedCount == 0) firstStoppedNano = now;
                stoppedCount++;
                stoppedSum += speed;
                if (stoppedCount >= STOPPED_SAMPLES) {
                    double seconds = (firstStoppedNano - startNano) / 1e9;
                    if (seconds <= 0) {
                        throw new IllegalStateException("The robot was already at rest when power was cut.");
                    }
                    double endSpeed = stoppedSum / stoppedCount;
                    return Math.abs(startSpeed - endSpeed) / seconds;
                }
            } else {
                stoppedCount = 0;
                stoppedSum = 0;
            }
        }
    }
}
