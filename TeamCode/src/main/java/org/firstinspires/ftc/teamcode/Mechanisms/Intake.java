package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;    // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;   // The Panels object this mechanism adds its readout to.
import com.pedropathing.ivy.Command;              // A small action the robot can run (e.g. "turn on").
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor; // Reads the battery voltage.

import dev.nextftc.hardware.actuators.NextMotor;  // NextFTC's motor.
import dev.nextftc.robot.Mechanism;               // Marks this class as one part of the robot.

/*
 * INTAKE MECHANISM
 *
 * HARDWARE (name must match the robot configuration on the Driver Station):
 *   IntakeMotor = motor that spins the intake
 *
 * HOW IT WORKS:
 *   - turnOn() / stopNow() start and stop it. Starts reversed.
 *   - toggleReverse() flips the direction, also while running.
 *   - periodic() publishes the intake voltage to Panels.
 */
public class Intake implements Mechanism {

    // ---- Hardware ----
    private final NextMotor intakeMotor = new NextMotor("IntakeMotor");
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private VoltageSensor batteryVoltage; // Set by init(); null until then.

    private boolean on = false;
    private boolean reversed = true;     // Starts reversed.
    private boolean flushing = false;    // True while flushing: runs opposite to normal, even if not on.

    /** Finds the battery sensor for the voltage readout. Call once from the OpMode constructor. */
    public void init(HardwareMap hardwareMap) {
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();
    }

    /** Hold true to flush (run opposite to normal). Set false to go back to normal. A plain method, not a Command. */
    public void setFlushing(boolean flushing) {
        this.flushing = flushing;
        applyPower();
    }

    /** Flips the intake between reverse and forward. A plain method, not a Command. */
    public void toggleReverse() {
        reversed = !reversed;
        applyPower();
    }

    /** True if the intake is set to reverse. */
    public boolean isReversed() { return reversed; }

    /** Starts the intake at full speed in its current direction. */
    public Command turnOn() {
        return instant(() -> {
            reversed = true; // Every run starts reversed, even if Y changed it in an earlier run.
            on = true;
            applyPower();
        });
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
        if (batteryVoltage == null) return;
        panels.addData("Intake voltage", intakeMotor.getThrottle() * batteryVoltage.getVoltage());
    }
}
