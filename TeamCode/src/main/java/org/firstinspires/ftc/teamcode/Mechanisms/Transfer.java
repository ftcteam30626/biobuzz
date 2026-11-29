package org.firstinspires.ftc.teamcode.Mechanisms;

import dev.nextftc.hardware.actuators.NextMotor;  // NextFTC's motor.
import dev.nextftc.robot.Mechanism;

/*
 * TRANSFER MECHANISM
 *
 * HARDWARE (name must match the robot configuration on the Driver Station):
 *   TransferMotor = motor that moves balls from the intake to the shooter
 *
 * HOW IT WORKS:
 *   - setOn(true) / stopNow() start and stop it. Starts forward.
 *   - toggleReverse() flips the direction, also while running (same as Intake).
 */
public class Transfer implements Mechanism {

    // ---- Settings ----
    public static double TRANSFER_POWER = 0.75; // 1.0 = full speed.

    // ---- Hardware ----
    public final NextMotor transferMotor = new NextMotor("TransferMotor");

    private boolean on = false;
    private boolean reversed = false;   // Starts forward.

    /** Turns the transfer on or off. A plain method, not a Command. */
    public void setOn(boolean on) {
        if (on) reversed = false; // Every run starts forward, even if B changed it in an earlier run.
        this.on = on;
        applyPower();
    }

    /** Flips the transfer between reverse and forward. A plain method, not a Command. */
    public void toggleReverse() {
        reversed = !reversed;
        applyPower();
    }

    /** True if the transfer is set to reverse. */
    public boolean isReversed() { return reversed; }

    /** Stops the transfer right now. Use this in an OpMode's end(), because commands don't run after STOP. */
    public void stopNow() {
        on = false;
        applyPower();
        transferMotor.update();
    }

    // Full forward, full reverse, or off.
    private void applyPower() {
        double power = on ? TRANSFER_POWER : 0.0;
        transferMotor.setThrottle(reversed ? -power : power);
    }

    @Override
    public void periodic() {}
}
