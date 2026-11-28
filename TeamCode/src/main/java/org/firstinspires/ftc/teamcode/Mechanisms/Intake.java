package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;    // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;   // The Panels object this mechanism adds its readouts to.
import com.pedropathing.ivy.Command;              // A small action the robot can run (e.g. "turn on").
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor; // Reads the battery voltage.

import dev.nextftc.hardware.actuators.NextMotor;  // NextFTC's motor. Also gives power and current readings.
import dev.nextftc.robot.Mechanism;               // Marks this class as one part of the robot.

/*
 * INTAKE MECHANISM
 *
 * HARDWARE (name must match the robot configuration on the Driver Station):
 *   IntakeMotor = motor that spins the intake
 *
 * HOW IT WORKS:
 *   - The motor runs at full speed when PLAY is pressed (not during INIT).
 *   - Reverse is just negative power: +1 = forward, -1 = reverse.
 *   - toggleReverse() flips the direction, also while the intake is running.
 *   - periodic() publishes this mechanism's readouts to Panels every loop.
 */
public class Intake implements Mechanism {

    // ---- Hardware ----
    // NextMotor doesn't touch the hardwareMap until it's first used, so it's safe to create it here.
    private final NextMotor intakeMotor = new NextMotor("IntakeMotor");
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private VoltageSensor batteryVoltage; // Set by init(); null until then.

    private boolean on = false;      // true while the intake is running.
    private boolean reversed = true; // true = spin backwards. Starts reversed.

    /** Flips the intake between reverse and forward. A plain method, not a Command. */
    public void toggleReverse() {
        setReversed(!reversed);
    }

    /** True if the intake is currently set to reverse. */
    public boolean isReversed() { return reversed; }

    /** Sets the direction (true = reverse). Works while the intake is running. */
    public void setReversed(boolean reverse) {
        reversed = reverse;
        applyPower();
    }

    /** Finds the battery sensor for the voltage readout. Call once from the OpMode constructor. */
    public void init(HardwareMap hardwareMap) {
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();
    }

    // ---- Commands ----
    // instant(...) makes a Command that runs the code inside it once, right away.

    /**
     * Starts the intake at full speed in reverse. Every OpMode calls this in start(), so every run
     * begins the same way, no matter what Y did in an earlier run.
     */
    public Command turnOn() {
        return instant(() -> {
            reversed = true;
            on = true;
            applyPower();
        });
    }

    /**
     * Stops the motor right now (not as a command). Use this in an OpMode's end(),
     * because commands don't get a chance to run after STOP is pressed.
     */
    public void stopNow() {
        on = false;
        applyPower();
        intakeMotor.update(); // Send the 0 power to the motor immediately.
    }

    // Sends the power for the current state: full forward, full reverse, or off.
    private void applyPower() {
        if (!on) {
            intakeMotor.setThrottle(0.0);
        } else {
            intakeMotor.setThrottle(reversed ? -1.0 : 1.0);
        }
    }

    // Runs every loop automatically (FearOfBot lists this mechanism).
    @Override
    public void periodic() {
        addTelemetry(panels);
    }

    /** Intake readouts (ON/OFF, power, estimated voltage, current) for Panels. */
    private void addTelemetry(TelemetryManager panels) {
        double power = intakeMotor.getThrottle();
        panels.addData("Intake", on ? "ON" : "OFF");
        panels.addData("Intake power", power);
        if (batteryVoltage != null) {
            panels.addData("Intake voltage (V, est.)", power * batteryVoltage.getVoltage()); // Motor sees roughly power x battery.
        }
        panels.addData("Intake current (A)", intakeMotor.getCurrent().getMagnitude());
    }
}
