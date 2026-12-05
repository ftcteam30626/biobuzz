package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;    // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;   // The Panels object this mechanism adds its readouts to.
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.util.Range;        // Keeps the shooter speed between 0 and MAX_RPM.

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;

/*
 * OUTTAKE MECHANISM
 *
 * HARDWARE (names must match the robot configuration on the Driver Station):
 *   ShooterMotor = shooter motor (spins at targetRpm)
 *   GateServo    = servo that blocks/unblocks the balls
 *
 * HOW IT WORKS:
 *   - begin() puts the gate at GATE_START and spins the motor to TARGET_RPM.
 *   - changeTargetRpm() speeds the shooter up or down while it runs (used by the tester OpModes).
 *   - shoot() is the only Command: gate -> GATE_SHOOT, wait GATE_OPEN_MS, gate -> GATE_START.
 *   - periodic() publishes this mechanism's readouts (target and actual RPM) to Panels every loop.
 */
public class Outtake implements Mechanism {

    // ---- Settings ----
    public static double TARGET_RPM = 2000;   // Speed the shooter starts at (begin() resets to this).
    public static double MAX_RPM = 6000;      // Highest speed changeTargetRpm() allows. Bare motor top speed.
    public static double GATE_START = 0.6;    // Gate position at rest.
    public static double GATE_SHOOT = 0.45;    // Gate position while shooting.
    public static long GATE_OPEN_MS = 1500;   // How long the gate stays at GATE_SHOOT.
    public static double RPM_TOLERANCE = 20;  // requestShot() opens the gate only when the shooter is within this many RPM of target.
    public static long SHOT_WAIT_MS = 1500;   // If the shooter hasn't reached tolerance by then, requestShot() fires anyway.

    // ---- PIDF gains (copied from the Shooter tuning; retune if needed) ----
    public static double kP = 0.007;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 0.00025;

    // Assumes goBILDA bare motors (28 encoder ticks per turn). Change if the motors differ.
    private static final double TICKS_PER_REV = 28.0;

    // ---- Hardware ----
    public final NextMotor shooterMotor =
            new NextMotor("ShooterMotor", Units.getRotations(1.0 / TICKS_PER_REV));
    // -1 turns off NextFTC's "skip if same position" caching, so the gate is always re-sent its position.
    private final NextServo gateServo = new NextServo("GateServo", -1.0);

    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    // The speed the shooter is commanded to hold right now. Not final: changeTargetRpm() moves it.
    private double targetRpm = TARGET_RPM;

    // The gains periodic() sends to the motor. Start at the defaults above; setGains() changes them at runtime.
    private double gainP = kP;
    private double gainI = kI;
    private double gainD = kD;
    private double gainF = kF;

    /** Sets the PIDF gains used from now on, without changing the defaults. Tuner OpModes use this. */
    public void setGains(double p, double i, double d, double f) {
        gainP = p;
        gainI = i;
        gainD = d;
        gainF = f;
    }

    // ---- Distance -> RPM table (measured: distance in cm, RPM that worked) ----
    private static final double[] TABLE_CM  = {131, 140, 160, 170, 175, 180, 183, 190, 200, 210}; // Sorted by distance.
    private static final double[] TABLE_RPM = {1950, 1980, 1920, 1940, 2050, 2145, 2110, 2120, 2135, 2220};

    /**
     * RPM that worked at this distance (cm). Between two table rows it is interpolated;
     * outside the table it uses the nearest end row.
     */
    public double rpmForDistance(double distanceCm) {
        int last = TABLE_CM.length - 1;
        if (distanceCm <= TABLE_CM[0]) return TABLE_RPM[0];
        if (distanceCm >= TABLE_CM[last]) return TABLE_RPM[last];
        for (int i = 0; i < last; i++) {
            if (distanceCm <= TABLE_CM[i + 1]) {
                double t = (distanceCm - TABLE_CM[i]) / (TABLE_CM[i + 1] - TABLE_CM[i]);
                return TABLE_RPM[i] + t * (TABLE_RPM[i + 1] - TABLE_RPM[i]);
            }
        }
        return TABLE_RPM[last];
    }

    /** Sets the shooter to an exact RPM, clipped to 0 MAX_RPM, and sends it to the motor. */
    public void setTargetRpm(double rpm) {
        targetRpm = Range.clip(rpm, 0, MAX_RPM);
        shooterMotor.setVelocitySetpoint(Units.getRpm(targetRpm));
    }

    /**
     * Sets the gate to GATE_START and spins the shooter motor to TARGET_RPM.
     * Call once when PLAY starts. This is a plain method, not a Command.
     */
    public void begin() {
        gateServo.setPosition(GATE_START);
        targetRpm = TARGET_RPM;
        shooterMotor.setVelocitySetpoint(Units.getRpm(targetRpm));
    }

    /** Adds 'change' RPM (negative to slow down) to the shooter speed, keeps it in 0..MAX_RPM, and sends it to the motor. */
    public void changeTargetRpm(double change) {
        targetRpm = Range.clip(targetRpm + change, 0, MAX_RPM);
        shooterMotor.setVelocitySetpoint(Units.getRpm(targetRpm));
    }

    /** The shooter speed currently commanded, in RPM. */
    public double targetRpm() { return targetRpm; }

    /** True when the shooter is within RPM_TOLERANCE of the commanded speed. */
    public boolean atTargetRpm() {
        return Math.abs(actualRpm() - targetRpm) <= RPM_TOLERANCE;
    }

    // ---- Shot sequence for requestShot(): the gate only opens once the shooter is at speed ----
    private enum ShotPhase { IDLE, SPINNING_UP, FIRING }
    private ShotPhase shotPhase = ShotPhase.IDLE;
    private long shotPhaseStartMs;

    /**
     * Sets the shooter to the table RPM for this distance (cm), then opens the gate
     * once the shooter is at that speed, and closes it after GATE_OPEN_MS.
     * Ignored while a shot is already running. This is a plain method, not a Command.
     */
    public void requestShot(double distanceCm) {
        if (shotPhase != ShotPhase.IDLE) return;
        setTargetRpm(rpmForDistance(distanceCm));
        shotPhase = ShotPhase.SPINNING_UP;
        shotPhaseStartMs = System.currentTimeMillis();
    }

    // Moves the shot forward each loop. Opens the gate once the shooter is at speed, or after
    // SHOT_WAIT_MS from the request, whichever comes first. Closes it after GATE_OPEN_MS.
    private void updateShot() {
        long now = System.currentTimeMillis();
        boolean atSpeedOrTimedOut = atTargetRpm() || now - shotPhaseStartMs >= SHOT_WAIT_MS;
        if (shotPhase == ShotPhase.SPINNING_UP && atSpeedOrTimedOut) {
            gateServo.setPosition(GATE_SHOOT);
            shotPhase = ShotPhase.FIRING;
            shotPhaseStartMs = now;
        } else if (shotPhase == ShotPhase.FIRING && now - shotPhaseStartMs >= GATE_OPEN_MS) {
            gateServo.setPosition(GATE_START);
            shotPhase = ShotPhase.IDLE;
        }
    }

    /** Gate to GATE_SHOOT, wait GATE_OPEN_MS, then gate back to GATE_START. */
    public Command shoot() {
        return instant(() -> gateServo.setPosition(GATE_SHOOT))
                .then(Commands.waitMs(GATE_OPEN_MS))
                .then(instant(() -> gateServo.setPosition(GATE_START)));
    }

    /** Stops the shooter motor right now. Use this in an OpMode's end(). */
    public void stopNow() {
        shotPhase = ShotPhase.IDLE;
        shooterMotor.setThrottle(0.0);
        shooterMotor.update();
    }

    /** The shooter speed the encoder reports right now, in RPM. */
    public double actualRpm() {
        return shooterMotor.getEncoderVelocity().into(Units.RotationsPerMinute);
    }

    // Runs every loop automatically (FearOfBot lists this mechanism).
    @Override
    public void periodic() {
        shooterMotor.getVelocityConstants().setKP(gainP);
        shooterMotor.getVelocityConstants().setKI(gainI);
        shooterMotor.getVelocityConstants().setKD(gainD);
        shooterMotor.getVelocityConstants().setKV(gainF); // NextFTC calls F "kV".
        updateShot();
        addTelemetry(panels);
    }

    /** Shooter readouts (target and actual RPM) for Panels. */
    private void addTelemetry(TelemetryManager panels) {
        panels.addData("Shooter RPM", actualRpm());
        panels.addData("Target RPM", targetRpm());
    }
}
