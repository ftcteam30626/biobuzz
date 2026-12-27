package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;    // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;   // The Panels object this mechanism adds its readout to.
import com.pedropathing.ivy.Command;              // A small action the robot can run (e.g. "turn on").
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor; // Reads the battery voltage.

import dev.nextftc.hardware.actuators.NextMotor;  // NextFTC's motor.
import dev.nextftc.hardware.actuators.NextServo;  // NextFTC's servo.
import dev.nextftc.robot.Mechanism;               // Marks this class as one part of the robot.
import dev.nextftc.units.Units;                   // Unit names (amps) for the current readout.

/*
 * INTAKE MECHANISM
 *
 * HARDWARE (name must match the robot configuration on the Driver Station):
 *   IntakeMotor     = motor that spins the intake
 *   intakeGateServo = servo that opens/closes the intake gate
 *
 * HOW IT WORKS:
 *   - turnOn() starts it. Starts reversed.
 *   - flipDirection() flips the direction, also while running.
 *   - flush() runs it opposite to normal and opens the intake gate while the command runs
 *     (bind with whileTrue). When it ends the gate closes again.
 *   - gateOpen() / gateClose() move the intake gate to INTAKE_GATE_OPEN / INTAKE_GATE_CLOSED.
 *   - stopNow() stops it. Use it in an OpMode's end(), because commands don't run after STOP.
 *   - periodic() reads the motor current once per loop (the light uses that same number) and publishes the amps and voltage to Panels.
 */
public class Intake implements Mechanism {

    // ---- Settings ----
    public static double INTAKE_GATE_CLOSED = 0.48; // Intake gate position when closed.
    public static double INTAKE_GATE_OPEN = 0.9;    // Intake gate position when open.

    public static double POLLEN_AMPS = 3.75;  // Above this motor current the intake is holding POLLEN (same level the light uses).
    public static long POLLEN_HELD_MS = 500;   // waitForPollen(): how long the current must stay that high.

    // ---- Hardware ----
    private final NextMotor intakeMotor = new NextMotor("IntakeMotor");
    // -1 turns off NextFTC's "skip if same position" caching, so the gate is always re-sent its position.
    private final NextServo intakeGateServo = new NextServo("intakeGateServo", -1.0);
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private VoltageSensor batteryVoltage; // Set by init(); null until then.

    // Stands in for the gate servo when a command claims it, so gate commands and motor commands
    // (which claim `this`) can run at the same time.
    private final Object gateLock = new Object();

    private double currentAmps = 0.0;    // Latest motor current, set in periodic().
    private boolean on = false;
    private boolean reversed = true;     // Starts reversed.
    private boolean flushing = false;    // True while flushing: runs opposite to normal, even if not on.

    /** Finds the battery sensor for the voltage readout. Call once from the OpMode constructor. */
    public void init(HardwareMap hardwareMap) {
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();
    }

    /** True if the intake is set to reverse. */
    public boolean isReversed() { return reversed; }

    /**
     * Current the intake motor is drawing, in amps (can be negative). It is read once per loop in
     * periodic(), so the light and the telemetry always see the very same number.
     */
    public double currentAmps() {
        return currentAmps;
    }

    /**
     * Finishes once the motor current has stayed above POLLEN_AMPS for POLLEN_HELD_MS, meaning the
     * intake is holding POLLEN. It can't count how many. It does not start the intake, and it never
     * finishes if nothing is picked up, so give it a time limit.
     */
    public Command waitForPollen() {
        final long[] highSinceMs = new long[1]; // 0 = the current is not high right now.
        return Commands.waitUntil(() -> {
            if (Math.abs(currentAmps) <= POLLEN_AMPS) {
                highSinceMs[0] = 0;
                return false;
            }
            if (highSinceMs[0] == 0) highSinceMs[0] = System.currentTimeMillis();
            return System.currentTimeMillis() - highSinceMs[0] >= POLLEN_HELD_MS;
        }).setStart(() -> highSinceMs[0] = 0);
    }

    private void setFlushing(boolean flushing) {
        this.flushing = flushing;
        applyPower();
    }

    /** Starts the intake at full speed in its current direction. */
    public Command turnOn() {
        return instant(() -> {
            reversed = true; // Every run starts reversed, even if Y changed it in an earlier run.
            on = true;
            applyPower();
        });
    }

    /**
     * Runs the intake opposite to normal and opens the intake gate for as long as this command
     * runs, then goes back to what it was doing and closes the gate. Bind it with whileTrue().
     * It requires nothing, so it never cancels turnOn().
     */
    public Command flush() {
        return Commands.infinite(() -> {})
                .setStart(() -> {
                    setFlushing(true);
                    intakeGateServo.setPosition(INTAKE_GATE_OPEN); // Open the gate so balls can leave.
                })
                .setEnd(condition -> {
                    setFlushing(false);
                    intakeGateServo.setPosition(INTAKE_GATE_CLOSED);
                });
    }

    /** Flips the intake between reverse and forward. Works while it is running. */
    public Command flipDirection() {
        return Commands.instant(() -> {
            reversed = !reversed;
            applyPower();
        });
    }

    /** Moves the intake gate to INTAKE_GATE_OPEN. Gate commands don't interrupt the motor commands. */
    public Command gateOpen() {
        return Commands.instant(() -> intakeGateServo.setPosition(INTAKE_GATE_OPEN)).requiring(gateLock);
    }

    /** Moves the intake gate to INTAKE_GATE_CLOSED. */
    public Command gateClose() {
        return Commands.instant(() -> intakeGateServo.setPosition(INTAKE_GATE_CLOSED)).requiring(gateLock);
    }

    /** Stops the intake right now. Use this in an OpMode's end(), because commands don't run after STOP. */
    public void stopNow() {
        on = false;
        flushing = false;
        applyPower();
        intakeMotor.update();
    }

    // Full forward, full reverse, or off. Flushing runs the opposite way from normal.
    private void applyPower() {
        double normal = reversed ? -1.0 : 1.0;
        if (flushing) {
            intakeMotor.setThrottle(-normal);
        } else {
            intakeMotor.setThrottle(on ? normal : 0.0);
        }
    }

    // Runs every loop automatically (FearOfBot lists this mechanism).
    @Override
    public void periodic() {
        currentAmps = intakeMotor.getCurrent().into(Units.Amperes); // The one reading the light also uses.
        panels.addData("Intake amps", currentAmps);
    }
}
