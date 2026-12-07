package org.firstinspires.ftc.teamcode.Mechanisms;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import dev.nextftc.hardware.actuators.NextMotor;  // NextFTC's motor.
import dev.nextftc.robot.Mechanism;

/*
 * TRANSFER MECHANISM
 *
 * HARDWARE (name must match the robot configuration on the Driver Station):
 *   TransferMotor = motor that moves balls from the intake to the shooter
 *
 * HOW IT WORKS:
 *   - turnOn() runs it forward.
 *   - flush() runs it backward for as long as the command runs (bind with whileTrue), then it goes
 *     back to what it was doing. It requires nothing, so it never cancels turnOn().
 *   - stopNow() stops it. Use it in an OpMode's end(), because commands don't run after STOP.
 */
public class Transfer implements Mechanism {

    // ---- Settings ----
    public static double TRANSFER_POWER = 0.75; // 1.0 = full speed.

    // ---- Hardware ----
    public final NextMotor transferMotor = new NextMotor("TransferMotor");

    private boolean on = false;
    private boolean flushing = false;   // True while flushing: runs backward, even if not on.

    /** Runs the transfer forward. */
    public Command turnOn() {
        return instant(() -> setOn(true));
    }

    /** Runs the transfer backward for as long as this command runs. Bind it with whileTrue(). */
    public Command flush() {
        return Commands.infinite(() -> {})
                .setStart(() -> setFlushing(true))
                .setEnd(condition -> setFlushing(false));
    }

    /** Stops the transfer right now. Use this in an OpMode's end(), because commands don't run after STOP. */
    public void stopNow() {
        on = false;
        flushing = false;
        applyPower();
        transferMotor.update();
    }

    private void setOn(boolean on) {
        this.on = on;
        applyPower();
    }

    private void setFlushing(boolean flushing) {
        this.flushing = flushing;
        applyPower();
    }

    // Forward, backward (flushing), or off.
    private void applyPower() {
        if (flushing) {
            transferMotor.setThrottle(-TRANSFER_POWER);
        } else {
            transferMotor.setThrottle(on ? TRANSFER_POWER : 0.0);
        }
    }

    @Override
    public void periodic() {}
}
