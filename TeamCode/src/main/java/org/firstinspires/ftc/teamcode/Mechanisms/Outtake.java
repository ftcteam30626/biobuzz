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
 *   shooterGateServo = servo that blocks/unblocks the balls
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
    public static double RPM_TOLERANCE = 10;  // requestShot() opens the gate only when the shooter is within this many RPM of target.
    public static long SHOT_WAIT_MS = 1500;   // If the shooter hasn't reached tolerance by then, requestShot() fires anyway.
    public static long ALIGN_WAIT_MS = 2000; // How long requestShot() keeps the robot aligning before the shooter gate opens.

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
    private final NextServo shooterGateServo = new NextServo("shooterGateServo", -1.0);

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

    /** One row of the distance table: a distance range (cm) and the RPM and PIDF gains to use in it. */
    public static final class ShooterTableEntry {
        public final double minCm;  // Row applies from this distance (inclusive)...
        public final double maxCm;  // ...up to this distance (exclusive).
        public final double rpm;
        public final double kP, kI, kD, kF;

        public ShooterTableEntry(double minCm, double maxCm, double rpm,
                                 double kP, double kI, double kD, double kF) {
            this.minCm = minCm;
            this.maxCm = maxCm;
            this.rpm = rpm;
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
        }
    }

    // ---- Distance -> RPM table (measured RPMs; each row's range runs halfway to the neighbouring measurements) ----
    // Every row carries its own PIDF. They all start at the default gains above; tune a row to change it.
    // Sorted by distance. The measured distances were 131, 140, 160, 170, 175, 180, 183, 190, 200, 210 cm.
    public static final ShooterTableEntry[] DistanceToVelocityReferenceTable = {
            new ShooterTableEntry(0,     135.5,                   1950, kP, kI, kD, kF),
            new ShooterTableEntry(135.5, 150,                     1980, kP, kI, kD, kF),
            new ShooterTableEntry(150,   165,                     1920, kP, kI, kD, kF),
            new ShooterTableEntry(165,   172.5,                   1940, kP, kI, kD, kF),
            new ShooterTableEntry(172.5, 177.5,                   2050, kP, kI, kD, kF),
            new ShooterTableEntry(177.5, 181.5,                   2145, kP, kI, kD, kF),
            new ShooterTableEntry(181.5, 186.5,                   2110, kP, kI, kD, kF),
            new ShooterTableEntry(186.5, 195,                     2120, kP, kI, kD, kF),
            new ShooterTableEntry(195,   205,                     2135, kP, kI, kD, kF),
            new ShooterTableEntry(205,   Double.POSITIVE_INFINITY, 2220, kP, kI, kD, kF)
    };

    /** The table row for this distance (cm). Outside every range it uses the nearest end row. */
    public static ShooterTableEntry entryForDistance(double distanceCm) {
        for (ShooterTableEntry entry : DistanceToVelocityReferenceTable) {
            if (distanceCm >= entry.minCm && distanceCm < entry.maxCm) return entry;
        }
        return distanceCm < DistanceToVelocityReferenceTable[0].minCm
                ? DistanceToVelocityReferenceTable[0]
                : DistanceToVelocityReferenceTable[DistanceToVelocityReferenceTable.length - 1];
    }

    /** RPM from the table for this distance (cm). */
    public double rpmForDistance(double distanceCm) {
        return entryForDistance(distanceCm).rpm;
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
        shooterGateServo.setPosition(GATE_START);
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
    private enum ShotPhase { IDLE, ALIGNING, SPINNING_UP, FIRING, FIRING_DONE }
    private ShotPhase shotPhase = ShotPhase.IDLE;
    private long shotPhaseStartMs;

    /**
     * Starts a shot at the table RPM for this distance (cm). Order of events:
     *   1. ALIGNING: the robot aligns for ALIGN_WAIT_MS
     *   2. SPINNING_UP: the shooter gate opens once the shooter is at speed (or after SHOT_WAIT_MS)
     *   3. the shooter gate stays open for GATE_OPEN_MS, then it waits (FIRING_DONE) until
     *      the OpMode calls endShot(), which closes it. The OpMode closes the intake first, so
     *      the shooter gate always closes with or after the intake gate.
     * isShotActive() stays true until endShot() is called.
     * Ignored while a shot is already running. This is a plain method, not a Command.
     */
    public void requestShot(double distanceCm) {
        if (shotPhase != ShotPhase.IDLE) return;
        ShooterTableEntry entry = entryForDistance(distanceCm);
        setGains(entry.kP, entry.kI, entry.kD, entry.kF); // This row's PIDF.
        setTargetRpm(entry.rpm);
        shotPhase = ShotPhase.ALIGNING;
        shotPhaseStartMs = System.currentTimeMillis();
    }

    // Moves the shot forward each loop through ALIGNING -> SPINNING_UP -> FIRING -> FIRING_DONE.
    private void updateShot() {
        long now = System.currentTimeMillis();
        if (shotPhase == ShotPhase.ALIGNING && now - shotPhaseStartMs >= ALIGN_WAIT_MS) {
            shotPhase = ShotPhase.SPINNING_UP;
            shotPhaseStartMs = now;
        } else if (shotPhase == ShotPhase.SPINNING_UP
                && (atTargetRpm() || now - shotPhaseStartMs >= SHOT_WAIT_MS)) {
            shooterGateServo.setPosition(GATE_SHOOT);
            shotPhase = ShotPhase.FIRING;
            shotPhaseStartMs = now;
        } else if (shotPhase == ShotPhase.FIRING && now - shotPhaseStartMs >= GATE_OPEN_MS) {
            shotPhase = ShotPhase.FIRING_DONE; // Gate stays open until endShot().
        }
    }

    /** True during the ALIGN_WAIT_MS align part of a shot (the robot should keep aligning). */
    public boolean isAligning() {
        return shotPhase == ShotPhase.ALIGNING;
    }

    /** True once the shot's open time is over and the shooter gate is still open, waiting for endShot(). */
    public boolean isFiringDone() {
        return shotPhase == ShotPhase.FIRING_DONE;
    }

    /** Closes the shooter gate and ends the shot. Call after the intake gate has been closed. */
    public void endShot() {
        shooterGateServo.setPosition(GATE_START);
        shotPhase = ShotPhase.IDLE;
    }

    /** Gate to GATE_SHOOT, wait GATE_OPEN_MS, then gate back to GATE_START. */
    public Command shoot() {
        return instant(() -> shooterGateServo.setPosition(GATE_SHOOT))
                .then(Commands.waitMs(GATE_OPEN_MS))
                .then(instant(() -> shooterGateServo.setPosition(GATE_START)));
    }

    /** True from requestShot() until the shooter gate has closed again. */
    public boolean isShotActive() {
        return shotPhase != ShotPhase.IDLE;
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
