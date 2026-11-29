package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;     // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;    // The Panels object this mechanism adds its readouts to.

import dev.nextftc.hardware.actuators.NextMotor;  // NextFTC's motor. Also gives power and current readings.
import dev.nextftc.robot.Mechanism;

/*
 * TRANSFER MECHANISM
 *
 * HARDWARE (name must match the robot configuration on the Driver Station):
 *   TransferMotor = motor that moves balls from the intake to the shooter
 *
 * HOW IT WORKS:
 *   - Turned on and off by setOn(). Intake.toggleWith(transfer) calls it together with the intake.
 *   - periodic() publishes this mechanism's readouts to Panels every loop.
 */
public class Transfer implements Mechanism {

    // ---- Settings ----
    public static double TRANSFER_POWER = 0.75; // 1.0 = full speed.

    // ---- Hardware ----
    public final NextMotor transferMotor = new NextMotor("TransferMotor");
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    private boolean reversed;

    public Transfer() {
        setReversed(false); // Starts forward.
    }

    /** Flips the transfer motor between FORWARD and REVERSE. A plain method, not a Command. */
    public void toggleReverse() {
        setReversed(!reversed);
    }

    private void setReversed(boolean reverse) {
        reversed = reverse;
        transferMotor.setDirection(reverse ? NextMotor.Direction.REVERSE : NextMotor.Direction.FORWARD);
        // The motor only uses the new direction when power is sent again (see Intake.setReversed).
        if (running) {
            transferMotor.setThrottle(0.0);
            transferMotor.update();
            transferMotor.setThrottle(TRANSFER_POWER);
            transferMotor.update();
        }
    }

    /** Turns the transfer on at TRANSFER_POWER, or off. A plain method, not a Command. */
    public void setOn(boolean on) {
        if (on) setReversed(false); // Every run starts the transfer FORWARD, even if B changed it in an earlier run.
        running = on;
        transferMotor.setThrottle(on ? TRANSFER_POWER : 0.0);
    }

    private boolean running = false; // true while the transfer is on.

    /** Stops the motor right now. Use this in an OpMode's end(). */
    public void stopNow() {
        transferMotor.setThrottle(0.0);
        transferMotor.update();
    }

    // Runs every loop automatically (FearOfBot lists this mechanism).
    @Override
    public void periodic() {
        addTelemetry(panels);
    }

    /** Transfer readouts (power and current) for Panels. */
    private void addTelemetry(TelemetryManager panels) {
        panels.addData("Transfer power", transferMotor.getThrottle());
        panels.addData("Transfer current (A)", transferMotor.getCurrent().getMagnitude());
    }
}
