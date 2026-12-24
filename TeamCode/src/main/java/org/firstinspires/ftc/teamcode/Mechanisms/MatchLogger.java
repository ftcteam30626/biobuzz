package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;    // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;   // Where this mechanism shows its few readouts.
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.PedroPathing.constants.Constants;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;

import dev.nextftc.robot.Mechanism;

/*
 * MATCH LOGGER
 *
 * Records what the driver and shooter do during a TeleOp so it can be reviewed afterwards.
 * It writes TWO CSV files per PLAY to /sdcard/FIRST/MatchLogs/ (copy them off with adb or USB):
 *
 *   <ALLIANCE>_<date_time>_samples.csv   one row about every SAMPLE_PERIOD_MS (default 20 Hz)
 *       t_ms, x_in, y_in, heading_deg, stick_fwd, stick_strafe, stick_turn, target_rpm, actual_rpm,
 *       shot_id, gate_open, hive_dist_cm, bearing_deg, intake_amps, battery_v, loop_ms, log_us
 *
 *   <ALLIANCE>_<date_time>_shots.csv     one row per shot (written when the shooter gate closes)
 *       shot_id, t_press_ms, t_open_ms, t_close_ms, cycle_s, wait_ms, x_in, y_in, heading_deg,
 *       hive_dist_cm, target_rpm, rpm_open, rpm_close, rpm_min, rpm_mean, rpm_sag, aligned, at_speed,
 *       speed_in_s (robot speed when the gate opened), aim_err_deg (how far off the aim was),
 *       no_tag_presses (X presses with no tag since the last shot), balls_scored
 *
 *   <ALLIANCE>_<date_time>_settings.txt  the shooter gains, timings and distance table this match ran with
 *
 *   balls_scored is left EMPTY on purpose: fill it in by hand (0-3) after watching the match, then
 *   run tools/match_review/match_review.py on the shots file.
 *
 * All times are milliseconds since PLAY. Position is the robot CENTRE in field inches from the Pinpoint (its pod
 * offsets come from pedro/Constants.java). At PLAY the centre is set to START_X_IN / START_Y_IN (half the robot
 * size from the back-left corner at field (0, 0)), so the logged x and y are already field coordinates.
 * A value that is not available (no tag in view, no Pinpoint) is written as NaN.
 *
 * IT MUST NEVER SLOW THE ROBOT DOWN. How that is kept true:
 *   - The robot loop only copies a few numbers into a queue. A separate low-priority thread turns them
 *     into text and writes the files, so the loop never waits for the flash storage.
 *   - The queue never blocks: if the writer falls behind, rows are DROPPED (counted, shown in Panels).
 *   - Hardware reads are kept few: the Pinpoint is read at POSE_PERIOD_MS (10 Hz), not every loop,
 *     and the battery once a second. Everything else comes from values the mechanisms already read.
 *   - Nothing here can throw into the robot: any error turns the logger OFF for the rest of the run.
 *   - ENABLED = false (changeable live in Panels) turns the whole thing off.
 *   - It times itself: loop_ms (time between loops) and log_us (time this logger used in that loop) are
 *     written to every sample row, so you can check afterwards that log_us is tiny.
 *
 * HOW IT IS USED:
 *   - FearOfBot owns one MatchLogger and lists it in getMechanisms(), so periodic() runs every loop.
 *   - FearOfBot.shoot() calls onShotStart / onGateOpen / onGateClose at the matching moments.
 *   - The TeleOp calls init() in its constructor, begin() at PLAY and close() at STOP.
 *   - OpModes that never call begin() are not affected: periodic() does nothing until begin().
 */
public class MatchLogger implements Mechanism {

    // ---- Settings (Panels can change these live) ----
    public static boolean ENABLED = true;     // false = the logger does nothing at all.

    // The robot starts with its BACK-LEFT corner on the field corner (0, 0), facing +x (heading 0).
    // That puts the robot's CENTRE half a length forward and half a width to the left of the corner.
    public static double ROBOT_LENGTH_IN = 17.5; // Front to back (along x when heading is 0).
    public static double ROBOT_WIDTH_IN = 15.0;  // Side to side (along y when heading is 0).

    // Where the robot's centre is at PLAY, in Pedro field coordinates (inches, origin = that corner, heading in degrees).
    // Change these if you start somewhere else.
    public static double START_X_IN = ROBOT_LENGTH_IN / 2.0;
    public static double START_Y_IN = ROBOT_WIDTH_IN / 2.0;
    public static double START_HEADING_DEG = 0.0;

    public static long SAMPLE_PERIOD_MS = 50; // 20 Hz: how often a sample row is written.
    public static long POSE_PERIOD_MS = 100;  // 10 Hz: how often the Pinpoint is read (it costs about 3.6 ms per read).

    private static final String LOG_DIR = "/sdcard/FIRST/MatchLogs";
    private static final String SAMPLES_HEADER =
            "t_ms,x_in,y_in,heading_deg,stick_fwd,stick_strafe,stick_turn,target_rpm,actual_rpm,"
                    + "shot_id,gate_open,hive_dist_cm,bearing_deg,intake_amps,battery_v,loop_ms,log_us";
    private static final String SHOTS_HEADER =
            "shot_id,t_press_ms,t_open_ms,t_close_ms,cycle_s,wait_ms,x_in,y_in,heading_deg,"
                    + "hive_dist_cm,target_rpm,rpm_open,rpm_close,rpm_min,rpm_mean,rpm_sag,"
                    + "aligned,at_speed,speed_in_s,aim_err_deg,no_tag_presses,balls_scored";

    private final Outtake outtake;
    private final Intake intake;
    private final Limelight limelight;
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    private GoBildaPinpointDriver pinpoint; // null if it is not in the robot configuration.
    private VoltageSensor battery;          // null until init().
    private Gamepad driver;                 // For the stick readout; null = sticks logged as 0.

    private volatile boolean active = false; // True between begin() and close().
    private long startMs;
    private long lastSampleMs;
    private long lastBatteryMs;
    private long lastPoseMs;
    private double batteryVolts = Double.NaN;
    private String logPath = "not started";
    private String status = "starting";

    // Latest pose, refreshed at the sample rate.
    private double x = Double.NaN, y = Double.NaN, headingDeg = Double.NaN;
    private double speedInS = Double.NaN; // Robot speed from the Pinpoint, inches per second.
    private int noTagPresses = 0;         // X presses with no hive tag in view since the last shot.

    // Self-timing (see "It times itself" above).
    private long lastLoopStartNs = 0;
    private double loopMs = 0, logUs = 0;
    private double maxLogUsWindow = 0;
    private long windowStartMs = 0;

    // ---- The shot in progress ----
    private int shotNumber = 0;             // Number of the current (or last) shot.
    private boolean shotActive = false;     // Between onShotStart() and onGateClose().
    private boolean gateWindow = false;     // Between onGateOpen() and onGateClose().
    private long pressMs, openMs;
    private long lastOpenMs = -1;           // When the previous shot's gate opened (for cycle time).
    private double pressDistCm, targetRpm, rpmOpen, rpmMin, rpmSum;
    private int rpmCount;
    private double openX, openY, openHeading, openSpeed, openAimErr;
    private boolean alignedAtOpen, atSpeedAtOpen;

    // ---- Background writer ----
    // One queue entry = one row's numbers. The writer thread formats and writes them.
    private static final class Row {
        final boolean isShot;
        final double[] v;
        Row(boolean isShot, double[] v) { this.isShot = isShot; this.v = v; }
    }

    private static final Row STOP_ROW = new Row(false, new double[0]);
    private ArrayBlockingQueue<Row> queue;
    private Thread writerThread;
    private volatile int dropped = 0;

    public MatchLogger(Outtake outtake, Intake intake, Limelight limelight) {
        this.outtake = outtake;
        this.intake = intake;
        this.limelight = limelight;
    }

    /** Finds the Pinpoint and the battery sensor. Call once from the OpMode constructor. */
    public void init(HardwareMap hardwareMap) {
        try {
            battery = hardwareMap.voltageSensor.iterator().next();
        } catch (Throwable t) {
            battery = null;
        }
        try {
            // Set up exactly as Pedro Pathing does, from the same settings (pedro/Constants.java localizerConfig),
            // so the pod offsets there are what put the reported position at the robot's centre.
            // Unlike PinpointLocalizer this does not reset or recalibrate anything.
            PinpointConfig c = Constants.localizerConfig;
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, c.name.get());
            pinpoint.setOffsets(c.xPodOffset.get(), c.yPodOffset.get(), c.offsetUnits.get());
            if (c.ticksPerUnit.get().isPresent()) {
                pinpoint.setEncoderResolution(c.ticksPerUnit.get().getAsDouble(), c.encoderResolutionUnit.get());
            } else {
                pinpoint.setEncoderResolution(c.podType.get());
            }
            pinpoint.setEncoderDirections(c.xPodDirection.get(), c.yPodDirection.get());
        } catch (Throwable notInConfig) {
            pinpoint = null; // Position is logged as NaN.
        }
    }

    /**
     * Starts a new log. Call from the OpMode's start() (PLAY). The robot's centre is assumed to be at
     * START_X_IN / START_Y_IN / START_HEADING_DEG right now (back-left corner on field (0, 0) by default).
     *
     * @param label  goes into the file names, e.g. "RED"
     * @param driver gamepad whose sticks are logged (may be null)
     */
    public void begin(String label, Gamepad driver) {
        close(); // In case a previous run did not.
        if (!ENABLED) return;
        try {
            this.driver = driver;
            startMs = System.currentTimeMillis();
            lastSampleMs = -SAMPLE_PERIOD_MS;
            lastBatteryMs = -1000;
            lastPoseMs = -POSE_PERIOD_MS;
            windowStartMs = 0;
            maxLogUsWindow = 0;
            lastLoopStartNs = 0;
            shotNumber = 0;
            shotActive = false;
            gateWindow = false;
            lastOpenMs = -1;
            noTagPresses = 0;
            speedInS = Double.NaN;
            dropped = 0;
            x = y = headingDeg = Double.NaN;

            if (pinpoint != null) {
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, START_X_IN, START_Y_IN,
                        AngleUnit.DEGREES, START_HEADING_DEG));
            }
            startWriter(label);
            active = true;
        } catch (Throwable t) {
            fail(t);
        }
    }

    /** Finishes both files. Call from the OpMode's end() (STOP). Safe to call twice. */
    public void close() {
        active = false;
        Thread t = writerThread;
        if (t == null) return;
        try {
            if (!queue.offer(STOP_ROW)) {   // Tells the writer to flush and close. If the queue is full, make room.
                queue.clear();
                queue.offer(STOP_ROW);
            }
            t.join(1000);                   // STOP is not time critical; wait briefly so the files are complete.
        } catch (Throwable ignored) {
        }
        writerThread = null;
    }

    // ---- Shot events, called from FearOfBot.shoot() ----

    /** X was pressed and a shot starts. distanceCm is the hive distance at that moment. */
    public void onShotStart(double distanceCm) {
        if (!active) return;
        try {
            shotNumber++;
            shotActive = true;
            gateWindow = false;
            pressMs = now();
            pressDistCm = distanceCm;
        } catch (Throwable t) {
            fail(t);
        }
    }

    /** X was pressed but no hive tag was in view, so no shot started. */
    public void onNoTagPress() {
        if (active) noTagPresses++;
    }

    /** The shooter gate is about to open. aligned / atSpeed say whether the shot waited long enough. */
    public void onGateOpen(boolean aligned, boolean atSpeed) {
        if (!active || !shotActive) return;
        try {
            gateWindow = true;
            openMs = now();
            targetRpm = outtake.targetRpm();
            rpmOpen = outtake.actualRpm();
            rpmMin = rpmOpen;
            rpmSum = 0;
            rpmCount = 0;
            openX = x;
            openY = y;
            openHeading = headingDeg;
            openSpeed = speedInS;
            openAimErr = limelight.alignErrorDeg(); // Cached from the last vision read; NaN if no tag.
            alignedAtOpen = aligned;
            atSpeedAtOpen = atSpeed;
        } catch (Throwable t) {
            fail(t);
        }
    }

    /** The shooter gate has closed: finish the shot and queue its row. */
    public void onGateClose() {
        if (!active || !shotActive || !gateWindow) return;
        try {
            long closeMs = now();
            double rpmClose = outtake.actualRpm();
            double rpmMean = rpmCount > 0 ? rpmSum / rpmCount : rpmOpen;
            double cycleS = lastOpenMs < 0 ? Double.NaN : (openMs - lastOpenMs) / 1000.0;

            enqueue(new Row(true, new double[]{
                    shotNumber, pressMs, openMs, closeMs, cycleS, openMs - pressMs,
                    openX, openY, openHeading, pressDistCm,
                    targetRpm, rpmOpen, rpmClose, rpmMin, rpmMean, targetRpm - rpmMin,
                    alignedAtOpen ? 1 : 0, atSpeedAtOpen ? 1 : 0,
                    openSpeed, openAimErr, noTagPresses}));

            noTagPresses = 0;
            lastOpenMs = openMs;
            gateWindow = false;
            shotActive = false;
        } catch (Throwable t) {
            fail(t);
        }
    }

    /** The number of the current (or last) shot. Handy for the Driver Station screen. */
    public int shotNumber() { return shotNumber; }

    // ---- Every loop ----

    @Override
    public void periodic() {
        if (!active) return;
        long startNs = System.nanoTime();
        try {
            if (lastLoopStartNs != 0) loopMs = (startNs - lastLoopStartNs) / 1e6;
            lastLoopStartNs = startNs;

            // Only during the 1.5 s gate window: track the RPM every loop for min and mean.
            if (gateWindow) {
                double rpm = outtake.actualRpm();
                if (rpm < rpmMin) rpmMin = rpm;
                rpmSum += rpm;
                rpmCount++;
            }

            long t = now();
            if (t - lastSampleMs >= SAMPLE_PERIOD_MS) {
                lastSampleMs = t;
                sample(t);
            }
        } catch (Throwable t) {
            fail(t);
            return;
        }

        logUs = (System.nanoTime() - startNs) / 1000.0;
        if (logUs > maxLogUsWindow) maxLogUsWindow = logUs;
        long t2 = now();
        if (t2 - windowStartMs >= 1000) { // Rebuild the status text once a second, not every loop.
            windowStartMs = t2;
            status = "max " + Math.round(maxLogUsWindow) + " us/loop, dropped " + dropped + ", " + logPath;
            maxLogUsWindow = 0;
        }
        // Cheap cached values, so Panels (and its Capture) can record the pose and shot state too.
        panels.addData("Robot x (in)", x);
        panels.addData("Robot y (in)", y);
        panels.addData("Robot heading (deg)", headingDeg);
        panels.addData("Robot speed (in/s)", speedInS);
        panels.addData("Shot #", shotNumber);
        panels.addData("Shot state", gateWindow ? "GATE OPEN" : (shotActive ? "PREPARING" : "IDLE"));
        panels.addData("Match log", status);  // Text is only rebuilt once a second.
    }

    /** Reads the few things that are not already read elsewhere, and queues one sample row. */
    private void sample(long t) {
        if (pinpoint != null && t - lastPoseMs >= POSE_PERIOD_MS) { // The one extra hardware read, at 10 Hz.
            lastPoseMs = t;
            pinpoint.update();
            x = pinpoint.getPosX(DistanceUnit.INCH);
            y = pinpoint.getPosY(DistanceUnit.INCH);
            headingDeg = pinpoint.getHeading(AngleUnit.DEGREES);
            speedInS = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
        }
        if (battery != null && t - lastBatteryMs >= 1000) { // Battery once a second.
            batteryVolts = battery.getVoltage();
            lastBatteryMs = t;
        }
        Gamepad d = driver;
        enqueue(new Row(false, new double[]{
                t, x, y, headingDeg,
                d == null ? 0 : -d.left_stick_y, d == null ? 0 : d.left_stick_x, d == null ? 0 : d.right_stick_x,
                outtake.targetRpm(), outtake.actualRpm(),
                shotActive ? shotNumber : 0, gateWindow ? 1 : 0,
                limelight.hiveDistanceCm(), limelight.centerBearingDeg(),
                intake.currentAmps(), batteryVolts, loopMs, logUs}));
    }

    // ---- Helpers ----

    private long now() { return System.currentTimeMillis() - startMs; }

    /** Never blocks. If the writer is behind, the row is dropped and counted. */
    private void enqueue(Row row) {
        ArrayBlockingQueue<Row> q = queue;
        if (q == null || !q.offer(row)) dropped++;
    }

    /** Turns the logger off for the rest of the run. Never throws. */
    private void fail(Throwable t) {
        active = false;
        logPath = "LOGGER OFF (error)";
        try {
            RobotLog.ee("MatchLog", t, "MatchLogger disabled");
        } catch (Throwable ignored) {
        }
    }

    private void startWriter(String label) throws IOException {
        File dir = new File(LOG_DIR);
        dir.mkdirs();
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        String base = label + "_" + stamp;
        final PrintWriter samples = new PrintWriter(new FileWriter(new File(dir, base + "_samples.csv")));
        final PrintWriter shots = new PrintWriter(new FileWriter(new File(dir, base + "_shots.csv")));
        samples.println(SAMPLES_HEADER);
        shots.println(SHOTS_HEADER);
        samples.flush();
        shots.flush();
        logPath = dir.getAbsolutePath() + "/" + base;
        writeSettings(new File(dir, base + "_settings.txt"), label); // Once per match, at PLAY.

        queue = new ArrayBlockingQueue<>(4096); // About 3 minutes of samples if the writer stalled.
        final ArrayBlockingQueue<Row> q = queue;
        writerThread = new Thread(() -> runWriter(q, samples, shots), "MatchLogWriter");
        writerThread.setDaemon(true);
        writerThread.setPriority(Thread.MIN_PRIORITY); // Never competes with the robot loop.
        writerThread.start();
    }

    /** Saves the shooter and aiming settings this match ran with, so matches from different tunings can be compared. */
    private static void writeSettings(File file, String label) {
        try (PrintWriter w = new PrintWriter(new FileWriter(file))) {
            w.println("alliance=" + label);
            w.println("shooter_kP=" + Outtake.kP);
            w.println("shooter_kI=" + Outtake.kI);
            w.println("shooter_kD=" + Outtake.kD);
            w.println("shooter_kF=" + Outtake.kF);
            w.println("default_target_rpm=" + Outtake.TARGET_RPM);
            w.println("rpm_tolerance=" + Outtake.RPM_TOLERANCE);
            w.println("gate_start=" + Outtake.GATE_START);
            w.println("gate_shoot=" + Outtake.GATE_SHOOT);
            w.println("gate_open_ms=" + Outtake.GATE_OPEN_MS);
            w.println("align_wait_ms=" + Outtake.ALIGN_WAIT_MS);
            w.println("align_deadband_deg=" + Limelight.ALIGN_DEADBAND_DEG);
            w.println("start_x_in=" + START_X_IN);
            w.println("start_y_in=" + START_Y_IN);
            w.println("start_heading_deg=" + START_HEADING_DEG);
            w.println("table_min_cm,table_max_cm,rpm");
            for (Outtake.ShooterTableEntry e : Outtake.DistanceToVelocityReferenceTable) {
                w.println(e.minCm + "," + e.maxCm + "," + e.rpm);
            }
        } catch (IOException ignored) {
            // Not having the settings file never matters to the robot.
        }
    }

    /** The writer thread: formats and writes rows, flushes about once a second, closes on STOP_ROW. */
    private static void runWriter(ArrayBlockingQueue<Row> q, PrintWriter samples, PrintWriter shots) {
        long lastFlush = System.currentTimeMillis();
        try {
            while (true) {
                Row r = q.poll(250, java.util.concurrent.TimeUnit.MILLISECONDS);
                if (r == STOP_ROW) break;
                if (r != null) {
                    if (r.isShot) {
                        String row = formatShot(r.v);
                        shots.println(row);
                        shots.flush();                 // Shots are rare, so flush every one.
                        RobotLog.ii("MatchLog", row);
                    } else {
                        samples.println(formatSample(r.v));
                    }
                }
                long nowMs = System.currentTimeMillis();
                if (nowMs - lastFlush >= 1000) {
                    samples.flush();
                    lastFlush = nowMs;
                }
            }
        } catch (Throwable t) {
            // Writer problems must never reach the robot; the rest of the run just isn't logged.
        } finally {
            samples.close();
            shots.close();
        }
    }

    private static String n(double v, int decimals) {
        return Double.isNaN(v) ? "NaN" : String.format(Locale.US, "%." + decimals + "f", v);
    }

    private static String formatSample(double[] v) {
        return String.format(Locale.US, "%d,%s,%s,%s,%.2f,%.2f,%.2f,%.0f,%.0f,%d,%d,%s,%s,%.1f,%s,%.1f,%.0f",
                (long) v[0], n(v[1], 2), n(v[2], 2), n(v[3], 1), v[4], v[5], v[6], v[7], v[8],
                (int) v[9], (int) v[10], n(v[11], 0), n(v[12], 1), v[13], n(v[14], 2), v[15], v[16]);
    }

    private static String formatShot(double[] v) {
        return String.format(Locale.US, "%d,%d,%d,%d,%s,%d,%s,%s,%s,%s,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%b,%b,%s,%s,%d,",
                (int) v[0], (long) v[1], (long) v[2], (long) v[3], n(v[4], 2), (long) v[5],
                n(v[6], 2), n(v[7], 2), n(v[8], 1), n(v[9], 0),
                v[10], v[11], v[12], v[13], v[14], v[15], v[16] == 1, v[17] == 1,
                n(v[18], 1), n(v[19], 1), (int) v[20]); // balls_scored stays empty.
    }
}
