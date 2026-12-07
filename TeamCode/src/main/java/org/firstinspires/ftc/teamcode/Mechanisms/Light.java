package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;    // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;   // The Panels object this mechanism adds its readout to.

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import java.util.function.DoubleSupplier;

import dev.nextftc.hardware.actuators.NextRGBIndicator; // NextFTC's goBILDA RGB indicator light.
import dev.nextftc.robot.Mechanism;                      // Marks this class as one part of the robot.

/*
 * LIGHT MECHANISM (goBILDA PWM RGB indicator light)
 *
 * HARDWARE (name must match the robot configuration on the Driver Station):
 *   light = goBILDA RGB indicator light, plugged into a servo port
 *
 * HOW IT WORKS:
 *   - indicate(amps) is a command that calls update(amps) every loop with the intake motor's current.
 *   - The intake current is ignored for the first START_DELAY_MS after PLAY (start-up spike).
 *   - When the size of the current (positive or negative) goes above AMP_THRESHOLD the light
 *     turns green and stays green, even if the current drops again, until clear()
 *     (run at the end of a shot) turns it off. Otherwise it is off.
 *   - blinkNoTag() blinks the light red NO_TAG_BLINK_COUNT (2) short times; stopNoTagBlink() ends it early.
 *   - startTimer() starts the match timer (MATCH_MS). When ENDGAME_MS is left, the light
 *     blinks blue ENDGAME_BLINK_COUNT times. The blue blink wins over everything else while
 *     it runs, then the green/off logic carries on.
 *   - Colors are servo positions from the goBILDA data sheet (NextRGBIndicator.Color): off 0.0,
 *     red 0.277, green 0.5, blue 0.611. The light turns itself off for any signal below 1100 us.
 *     We do NOT change the servo's PWM range; the data sheet positions are for the default range.
 *   - periodic() publishes the light state and time left to Panels.
 */
public class Light implements Mechanism {

    // ---- Settings ----
    private static final double AMP_THRESHOLD = 3.75; // Light is green when the intake current, positive or negative, is above this size.
    private static final long START_DELAY_MS = 1000;   // Intake current is ignored for this long after PLAY (start-up spike).
    private static final long MATCH_MS = 120_000;     // TeleOp length: 2 minutes.
    private static final long ENDGAME_MS = 10_000;     // The blue blink starts when this much time is left.
    private static final int ENDGAME_BLINK_COUNT = 5;          // How many blue blinks.
    private static final long ENDGAME_BLINK_ON_MS = 80;        // How long each blink stays blue.
    private static final long ENDGAME_BLINK_OFF_MS = 80;       // How long the light is off between blinks.

    private static final int NO_TAG_BLINK_COUNT = 2;  // How many short red blinks the "no tag" warning does.
    private static final long NO_TAG_ON_MS = 100;     // How long each no-tag blink stays red.
    private static final long NO_TAG_OFF_MS = 100;    // How long the light is off between no-tag blinks.
    // The whole no-tag blink: 2 blinks of 100 ms red + 100 ms off = 400 ms.
    private static final long NO_TAG_BLINK_MS = NO_TAG_BLINK_COUNT * (NO_TAG_ON_MS + NO_TAG_OFF_MS);

    // What the light is showing right now, so a command is only sent when it changes.
    private enum Shown { NONE, OFF, RED, GREEN, BLUE }

    // ---- Hardware ----
    private final NextRGBIndicator light = new NextRGBIndicator("light");

    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    private Shown shown = Shown.NONE;
    private long noTagBlinkStartMs = 0;    // When the last blinkNoTag() started; 0 = never.
    private boolean greenLatched = false;  // True from the moment the current crosses the threshold until clear().
    private boolean greenHeldOff = false;  // True after clear(), until the current drops below the threshold.
    private boolean timerRunning = false;
    private long matchStartMs;

    /** Starts the match timer. Schedule once when PLAY starts. */
    public Command startTimer() {
        return Commands.instant(() -> {
            matchStartMs = System.currentTimeMillis();
            timerRunning = true;
        });
    }

    /**
     * Keeps the light up to date until cancelled: green (and staying green until clear()) once the size of the intake current goes above
     * AMP_THRESHOLD, off otherwise, with the blue end-of-match blink on top. Schedule once when PLAY starts.
     */
    public Command indicate(DoubleSupplier intakeAmps) {
        return infinite(() -> update(intakeAmps.getAsDouble()));
    }

    /** Seconds left in the match, or NaN if the timer has not been started. Never below 0. */
    public double secondsLeft() {
        if (!timerRunning) return Double.NaN;
        long left = MATCH_MS - (System.currentTimeMillis() - matchStartMs);
        return Math.max(0, left) / 1000.0;
    }

    /**
     * Sets the light. indicate() calls this every loop.
     *
     * Green is "latched": the moment the size of the intake current goes above AMP_THRESHOLD the
     * light turns green and STAYS green, even if the current drops again, until clear() is run
     * at the end of a shot. The two blinks take over the light while they run (blue end-of-match
     * blink first, then the red "no tag" blink), and afterwards the light goes back to green if it
     * was green before.
     */
    public void update(double intakeAmps) {
        // Absolute value: the current can be negative or positive depending on the direction.
        // The first START_DELAY_MS after PLAY are ignored: the intake motor spikes in current when it
        // starts up, and that is not a ball.
        boolean settled = timerRunning && System.currentTimeMillis() - matchStartMs >= START_DELAY_MS;
        boolean high = settled && Math.abs(intakeAmps) > AMP_THRESHOLD;
        if (!high) greenHeldOff = false;              // Current dropped, so a new rise can turn the light green again.
        if (high && !greenHeldOff) greenLatched = true;

        if (endgameBlinkStep()) return;
        if (noTagBlinkStep()) return;
        show(greenLatched ? Shown.GREEN : Shown.OFF);
    }

    /**
     * Turns the green light off. Used at the end of a shot. The light stays off until the intake
     * current drops below the threshold and rises above it again (otherwise it would turn
     * straight back on if the current is still high).
     */
    public Command clear() {
        return Commands.instant(() -> {
            greenLatched = false;
            greenHeldOff = true;
        });
    }

    /**
     * Blinks red twice, quickly, to tell the driver a shot could not start because the
     * Limelight sees no hive tag. It takes over from the solid red/off logic while it runs;
     * the end-of-match blue blink still wins over it.
     */
    public Command blinkNoTag() {
        return Commands.instant(() -> noTagBlinkStartMs = System.currentTimeMillis());
    }

    /** Stops the red "no tag" blink early. Does nothing if it isn't blinking. */
    public Command stopNoTagBlink() {
        return Commands.instant(() -> noTagBlinkStartMs = 0);
    }

    /** True while the red "no tag" blink is running. */
    public boolean isNoTagBlinking() {
        return noTagBlinkStartMs != 0 && System.currentTimeMillis() - noTagBlinkStartMs < NO_TAG_BLINK_MS;
    }

    // Runs the red "no tag" blink if one is active. Returns true while it is blinking.
    private boolean noTagBlinkStep() {
        if (!isNoTagBlinking()) return false;
        long msIn = System.currentTimeMillis() - noTagBlinkStartMs;
        show(msIn % (NO_TAG_ON_MS + NO_TAG_OFF_MS) < NO_TAG_ON_MS ? Shown.RED : Shown.OFF);
        return true;
    }

    // Runs the blue blink if the match is in its last ENDGAME_MS. Returns true while it is blinking.
    private boolean endgameBlinkStep() {
        if (!timerRunning) return false;
        long blinkMs = System.currentTimeMillis() - (matchStartMs + MATCH_MS - ENDGAME_MS);
        long cycleMs = ENDGAME_BLINK_ON_MS + ENDGAME_BLINK_OFF_MS;
        if (blinkMs < 0 || blinkMs >= ENDGAME_BLINK_COUNT * cycleMs) return false;
        show(blinkMs % cycleMs < ENDGAME_BLINK_ON_MS ? Shown.BLUE : Shown.OFF);
        return true;
    }

    // Sends a color to the light, only if it is not already showing it.
    private void show(Shown color) {
        if (color == shown) return;
        shown = color;
        switch (color) {
            case RED:
                light.setColor(NextRGBIndicator.Color.RED);
                break;
            case GREEN:
                light.setColor(NextRGBIndicator.Color.GREEN);
                break;
            case BLUE:
                light.setColor(NextRGBIndicator.Color.BLUE);
                break;
            default:
                light.off();
                break;
        }
    }

    /** Turns the light off right now and stops the timer. Use this in an OpMode's end(). */
    public void stopNow() {
        timerRunning = false;
        greenLatched = false;
        greenHeldOff = false;
        noTagBlinkStartMs = 0;
        shown = Shown.OFF;
        light.off();
    }

    // Runs every loop automatically (FearOfBot lists this mechanism).
    @Override
    public void periodic() {
        panels.addData("Light", shown.name());
        panels.addData("Light no-tag blink", isNoTagBlinking());
        panels.addData("Light PWM range (us)", light.getPwmRange().usPulseLower + " - " + light.getPwmRange().usPulseUpper);
        panels.addData("Time left (s)", secondsLeft());
    }
}
