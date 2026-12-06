package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;    // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;   // The Panels object this mechanism adds its readout to.

import dev.nextftc.hardware.actuators.NextRGBIndicator; // NextFTC's goBILDA RGB indicator light.
import dev.nextftc.robot.Mechanism;                      // Marks this class as one part of the robot.

/*
 * LIGHT MECHANISM (goBILDA PWM RGB indicator light)
 *
 * HARDWARE (name must match the robot configuration on the Driver Station):
 *   light = goBILDA RGB indicator light, plugged into a servo port
 *
 * HOW IT WORKS:
 *   - update(amps) is called every loop with the intake motor's current.
 *   - Above AMP_THRESHOLD the light turns red (RED_US). Otherwise it is off.
 *   - startTimer() starts the match timer (MATCH_MS). When WARNING_MS is left, the light
 *     blinks blue (BLUE_US) BLINK_COUNT times. The blink takes over from the red/off
 *     logic while it runs, then the red/off logic carries on.
 *   - The light takes a servo PWM signal of 500-2500 microseconds. A servo position
 *     is 0..1 across that range, so position = (microseconds - 500) / 2000.
 *   - periodic() publishes the amps, light state and time left to Panels.
 */
public class Light implements Mechanism {

    // ---- Settings ----
    public static double AMP_THRESHOLD = -11.5; // Light is red when the intake current is above this.
    public static double RED_US = 1100;         // Red pulse width, microseconds.
    public static double BLUE_US = 1620;        // Blue pulse width, microseconds.

    public static long MATCH_MS = 150_000;      // Match length: 2.5 minutes.
    public static long WARNING_MS = 10_000;     // The blue blink starts when this much time is left.
    public static int BLINK_COUNT = 5;          // How many blue blinks.
    public static long BLINK_ON_MS = 80;        // How long each blink stays blue.
    public static long BLINK_OFF_MS = 80;       // How long the light is off between blinks.

    private static final double PWM_MIN_US = 500;   // Pulse width at servo position 0.
    private static final double PWM_MAX_US = 2500;  // Pulse width at servo position 1.

    // What the light is showing right now, so a command is only sent when it changes.
    private enum Shown { NONE, OFF, RED, BLUE }

    // ---- Hardware ----
    private final NextRGBIndicator light = new NextRGBIndicator("light");
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    private double lastAmps = 0.0;
    private Shown shown = Shown.NONE;
    private boolean timerRunning = false;
    private long matchStartMs;

    /** Starts the match timer. Call once when PLAY starts. A plain method, not a Command. */
    public void startTimer() {
        matchStartMs = System.currentTimeMillis();
        timerRunning = true;
    }

    /** Seconds left in the match, or NaN if the timer has not been started. Never below 0. */
    public double secondsLeft() {
        if (!timerRunning) return Double.NaN;
        long left = MATCH_MS - (System.currentTimeMillis() - matchStartMs);
        return Math.max(0, left) / 1000.0;
    }

    /**
     * Sets the light. The blue blink at the end of the match wins; otherwise it is red when the
     * intake current is above AMP_THRESHOLD and off when it is not. A plain method, not a Command.
     */
    public void update(double intakeAmps) {
        lastAmps = intakeAmps;
        if (blinkStep()) return;
        show(intakeAmps > AMP_THRESHOLD ? Shown.RED : Shown.OFF);
    }

    // Runs the blue blink if the match is in its last WARNING_MS. Returns true while it is blinking.
    private boolean blinkStep() {
        if (!timerRunning) return false;
        long blinkMs = System.currentTimeMillis() - (matchStartMs + MATCH_MS - WARNING_MS);
        long cycleMs = BLINK_ON_MS + BLINK_OFF_MS;
        if (blinkMs < 0 || blinkMs >= BLINK_COUNT * cycleMs) return false;
        show(blinkMs % cycleMs < BLINK_ON_MS ? Shown.BLUE : Shown.OFF);
        return true;
    }

    // Sends a color to the light, only if it is not already showing it.
    private void show(Shown color) {
        if (color == shown) return;
        shown = color;
        switch (color) {
            case RED:
                light.setColor(usToPosition(RED_US));
                break;
            case BLUE:
                light.setColor(usToPosition(BLUE_US));
                break;
            default:
                light.off();
                break;
        }
    }

    // Servo position (0..1) for a pulse width in microseconds.
    private static double usToPosition(double us) {
        return (us - PWM_MIN_US) / (PWM_MAX_US - PWM_MIN_US);
    }

    /** Turns the light off right now and stops the timer. Use this in an OpMode's end(). */
    public void stopNow() {
        timerRunning = false;
        shown = Shown.OFF;
        light.off();
    }

    // Runs every loop automatically (FearOfBot lists this mechanism).
    @Override
    public void periodic() {
        panels.addData("Intake amps", lastAmps);
        panels.addData("Light", shown.name());
        panels.addData("Time left (s)", secondsLeft());
    }
}
