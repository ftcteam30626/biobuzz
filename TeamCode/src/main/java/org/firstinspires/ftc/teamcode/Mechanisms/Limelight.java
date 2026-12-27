package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.configurables.annotations.Configurable; // Lets us edit the settings below live in Panels.
import com.bylazar.telemetry.PanelsTelemetry;     // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;      // The Panels object this mechanism adds its readouts to.
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import dev.nextftc.robot.Mechanism;

/*
 * LIMELIGHT MECHANISM (AprilTag pipeline 1)
 *
 * HARDWARE (name must match the robot configuration on the Driver Station):
 *   limelight = Limelight 3A
 *
 * HOW IT WORKS:
 *   - init(hardwareMap, alliance) starts the Limelight on that alliance's pipeline (RED = 1, BLUE = 2).
 *     init(hardwareMap) does the same using DEFAULT_ALLIANCE.
 *   - periodic() reads the latest result every loop: tag yaw, hive center bearing, and hive distance.
 *   - turnPower(aligning, driverTurn) returns the turn to use: the align turn while aligning,
 *     otherwise the driver's turn stick.
 *   - Distance is the straight-line distance from the camera to the hive center.
 *
 * If it turns the wrong way, set TURN_SIGN to -1.0.
 */
@Configurable
public class Limelight implements Mechanism {

    // ---- Settings ----
    public static long TIP_CHECK_MS = 500;            // checkHiveTipped(): how long to look for a tag before calling the hive tipped.
    public static double TURN_SIGN = 1.0;              // 1.0 if the robot turns away from the tag.
    public static double TARGET_YAW_DEG = 0.0;         // The tag yaw the robot should end up at (0 = square).
    // true = turn until the hive CENTER is straight ahead. false = turn to TARGET_YAW_DEG.
    public static boolean ALIGN_TO_HIVE_CENTER = true;
    // -1.0 if moving along the hive face goes the wrong way for the offsets below.
    public static double FACE_SIGN = 1.0;
    public static double KP_TURN = 0.02;              // Turn power per degree of error.
    public static double MIN_TURN_POWER = 0.08;       // Overcomes carpet friction near center.
    public static double MAX_TURN_POWER = 0.6;        // Cap on turn speed.
    public static double ALIGN_DEADBAND_DEG = 1.0;    // Within this many degrees = aligned.
    // Extra degrees to point to the RIGHT of the hive center. Positive = aim further right,
    // for when shots land left. Negative = aim further left. 0 = aim straight at the center.
    // LEFT_SIDE is used when the robot sees the hive from the left (tag yaw negative, like -25 to -55),
    // RIGHT_SIDE when the tag yaw is positive. Each only applies at a steep angle (see below), so
    // the near-square spots on the right are not changed.
    public static double LEFT_SIDE_AIM_ADJUSTMENT_DEGREES = 5.0;
    public static double RIGHT_SIDE_AIM_ADJUSTMENT_DEGREES = 0.0;
    public static double ADJUSTMENT_STARTS_AT_ANGLE_DEGREES = 15.0;   // Below this viewing angle there is no adjustment.
    public static double ADJUSTMENT_FULL_AT_ANGLE_DEGREES = 30.0;     // At or above this viewing angle the full adjustment is used.

    /** Which hive we are aiming at. Each alliance has its own Limelight pipeline and tag offsets. */
    public enum Alliance {
        RED(1),   // Pipeline 1, hive tags 30-37.
        BLUE(2);  // Pipeline 2, hive tags 38-46.

        public final int pipeline;

        Alliance(int pipeline) { this.pipeline = pipeline; }
    }

    // Alliance used when init(hardwareMap) is called without one (test and tuning OpModes).
    // Change this one line to switch every such OpMode between RED and BLUE.
    public static final Alliance DEFAULT_ALLIANCE = Alliance.RED;

    // ---- Hardware ----
    private Limelight3A limelight;
    private Alliance alliance = DEFAULT_ALLIANCE;      // Set by init(); picks the pipeline and tag offsets.

    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    // ---- Latest readings (updated in readVision) ----
    private LLResult result;
    private double tagYawDeg = Double.NaN;
    private double centerBearingDeg = Double.NaN;   // + = hive center is to the right.
    private double hiveDistanceIn = Double.NaN;     // Camera to hive center, inches.

    // ---- Debug readings (shown on Panels) ----
    private String usedTagIds = "none";             // Hive tags used for the center estimate.
    private int usedTagCount = 0;
    private String detectedTagIds = "";            // Every AprilTag id seen this loop (any tag, not just hive tags), comma separated.

    /**
     * Same as init(hardwareMap, DEFAULT_ALLIANCE). Use this in test/tuning OpModes that
     * don't care which alliance they are on, so the alliance can never be "forgotten".
     */
    public void init(HardwareMap hardwareMap) {
        init(hardwareMap, DEFAULT_ALLIANCE);
    }

    /**
     * Starts the Limelight on this alliance's pipeline and uses this alliance's hive tag offsets.
     * Call once from the OpMode constructor. The Red and Blue TeleOps each pass their own alliance.
     */
    public void init(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(alliance.pipeline);
    }

    /** Stops the Limelight right now. Use this in an OpMode's end(). */
    public void stopNow() {
        if (limelight != null) limelight.stop();
    }

    /**
     * The turn power to use this loop.
     * While aligning, the robot turns toward the hive (ignores driverTurn).
     * Otherwise it returns driverTurn unchanged.
     */
    public double turnPower(boolean aligning, double driverTurn) {
        if (!aligning) return driverTurn;
        double error = alignErrorDeg();
        if (Double.isNaN(error)) return 0.0;                            // No tag: don't spin blind.
        if (Math.abs(error) <= ALIGN_DEADBAND_DEG) return 0.0;          // Aligned.
        return computeTurnPower(TURN_SIGN * error);
    }

    /** True when a tag is seen and the robot is within ALIGN_DEADBAND_DEG of straight at the hive. */
    public boolean isAligned() {
        double error = alignErrorDeg();
        return !Double.isNaN(error) && Math.abs(error) <= ALIGN_DEADBAND_DEG;
    }

    // Degrees still to turn: the hive center bearing, or the tag yaw if the center isn't known. NaN with no tag.
    // Public so the MatchLogger can record how far off the aim was when the gate opened.
    public double alignErrorDeg() {
        boolean useCenter = ALIGN_TO_HIVE_CENTER && !Double.isNaN(centerBearingDeg);
        return useCenter ? (centerBearingDeg + aimAdjustmentDegrees()) : (tagYawDeg - TARGET_YAW_DEG);
    }

    // Degrees to aim to the right of the hive center. Grows from 0 at ADJUSTMENT_STARTS_AT_ANGLE_DEGREES
    // to the full adjustment at ADJUSTMENT_FULL_AT_ANGLE_DEGREES, so near-square spots are unchanged
    // and there is no sudden jump.
    private double aimAdjustmentDegrees() {
        if (Double.isNaN(tagYawDeg)) return 0.0;
        double adjustment = tagYawDeg < 0 ? LEFT_SIDE_AIM_ADJUSTMENT_DEGREES : RIGHT_SIDE_AIM_ADJUSTMENT_DEGREES;
        double span = Math.max(1e-6, ADJUSTMENT_FULL_AT_ANGLE_DEGREES - ADJUSTMENT_STARTS_AT_ANGLE_DEGREES);
        double ramp = Range.clip((Math.abs(tagYawDeg) - ADJUSTMENT_STARTS_AT_ANGLE_DEGREES) / span, 0.0, 1.0);
        return adjustment * ramp;
    }

    public double centerBearingDeg() { return centerBearingDeg; }
    /** True this loop if the Limelight sees at least one hive tag for the current alliance. */
    public boolean hasHiveTag() { return usedTagCount > 0; }
    /** Ids of every AprilTag seen this loop, like "31,32". Empty string when none. */
    public String detectedTagIds() { return detectedTagIds; }

    // ---- Hive tipped check (used by the autos) ----
    private boolean tagSeenDuringCheck = false;
    private boolean hiveTipped = false;

    /** True if the last checkHiveTipped() finished without seeing a hive tag. False until a check has finished. */
    public boolean isHiveTipped() { return hiveTipped; }

    /**
     * Looks for a hive tag for up to TIP_CHECK_MS (0.5 s). Seeing a tag at any moment means the hive
     * is standing (NOT tipped), and the check ends right away; seeing none the whole time means TIPPED.
     * Read the answer with isHiveTipped() after the command finishes.
     */
    public Command checkHiveTipped() {
        final long[] startMs = new long[1];
        return Groups.sequential(
                Commands.instant(() -> {
                    tagSeenDuringCheck = false;
                    hiveTipped = false;
                    startMs[0] = System.currentTimeMillis();
                }),
                Commands.waitUntil(() -> {
                    if (hasHiveTag()) tagSeenDuringCheck = true;
                    return tagSeenDuringCheck || System.currentTimeMillis() - startMs[0] >= TIP_CHECK_MS;
                }),
                Commands.instant(() -> hiveTipped = !tagSeenDuringCheck));
    }
    public double hiveDistanceCm() { return hiveDistanceIn * 2.54; }   // NaN if no hive tag.
    // Runs every loop automatically (FearOfBot lists this mechanism).
    @Override
    public void periodic() {
        readVision();
        addTelemetry(panels);
    }

    /**
     * Reads the latest Limelight result and works out the tag yaw, hive bearing, and distance.
     * periodic() calls this. An OpMode that does not use FearOfBot (e.g. AutoShootSoloTeleOp)
     * calls it directly, so it does not publish to Panels.
     */
    public void readVision() {
        if (limelight == null) return; // init() has not been called in this OpMode.

        result = limelight.getLatestResult();
        tagYawDeg = Double.NaN;
        centerBearingDeg = Double.NaN;
        hiveDistanceIn = Double.NaN;
        usedTagIds = "none";
        usedTagCount = 0;
        detectedTagIds = "";

        if (result != null && result.isValid()) {
            if (result.getFiducialResults() != null) {
                StringBuilder ids = new StringBuilder();
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    if (ids.length() > 0) ids.append(',');
                    ids.append(tag.getFiducialId());
                }
                detectedTagIds = ids.toString();
            }
            tagYawDeg = averageTagYawDeg(result);
            double[] hiveCenter = hiveCenterCameraIn(result);
            if (hiveCenter != null) {
                centerBearingDeg = Math.toDegrees(Math.atan2(hiveCenter[0], hiveCenter[2]));
                hiveDistanceIn = Math.sqrt(
                        hiveCenter[0] * hiveCenter[0]
                                + hiveCenter[1] * hiveCenter[1]
                                + hiveCenter[2] * hiveCenter[2]);            }
        }
    }

    /** Limelight readouts (align mode, tag status, hive distance) for Panels. Prints nothing until init(). */
    private void addTelemetry(TelemetryManager panels) {
        if (limelight == null) return; // init() has not run in this OpMode.
        double distanceCm = hiveDistanceCm();
        panels.addData("Distance from tag", Double.isNaN(distanceCm) ? "--" : String.valueOf(Math.round(distanceCm)));

        // Debug: log these when the robot stops short of center, then compare left vs right side.
        panels.addData("LL hive tags used", usedTagCount + " " + usedTagIds);
        panels.addData("LL tag yaw (deg)", fmt(tagYawDeg));
        panels.addData("LL center bearing (deg)", fmt(centerBearingDeg));
        panels.addData("LL aim error (deg)", fmt(alignErrorDeg())); // What the aligner is working to zero.
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "--" : String.format(java.util.Locale.US, "%.2f", v);
    }


    /** Turn power toward the error, with a small push so the robot doesn't stall short of center. */
    private static double computeTurnPower(double errorDeg) {
        double power = KP_TURN * errorDeg;
        power += Math.signum(power) * MIN_TURN_POWER;
        return Range.clip(power, -MAX_TURN_POWER, MAX_TURN_POWER);
    }

    /**
     * Offset (inches) of a hive tag from the hive cluster center, measured along the face.
     * Positive = right of center when looking at the hive. NaN if the tag is not a hive tag for the current alliance.
     * RED tags 30-37, BLUE tags 38-46 (44 is not in the blue list). Values are from the 2026 field figure.
     */
    private double hiveTagOffsetIn(int id) {
        if (alliance == Alliance.BLUE) {
            switch (id) {
                case 38: return -6.5;
                case 39: return -2.75;
                case 40: return 2.75;
                case 41: return 6.5;
                case 42: return -6.5;
                case 43: return -2.75;
                case 44: return 2.75;
                case 45: return 6.5;
                default: return Double.NaN;
            }
        }
        switch (id) {
            case 30: return -6.5;
            case 31: return -2.75;
            case 32: return 2.75;
            case 33: return 6.5;
            case 34: return -6.5;
            case 35: return -2.75;
            case 36: return 2.75;
            case 37: return 6.5;
            default: return Double.NaN;
        }
    }

    /**
     * Estimated hive cluster center in camera space (x, y, z, inches), averaged over every visible hive tag.
     * Returns null if no hive tag has a pose.
     */
    private double[] hiveCenterCameraIn(LLResult result) {
        if (result.getFiducialResults() == null) return null;
        double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
        int count = 0;
        StringBuilder used = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            double offset = hiveTagOffsetIn(tag.getFiducialId());
            if (Double.isNaN(offset)) continue;
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null || pose.getPosition() == null || pose.getOrientation() == null) continue;

            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            double yawRad = Math.toRadians(pose.getOrientation().getYaw(AngleUnit.DEGREES));
            // Unit vector along the hive face (the tag's horizontal axis), in camera space.
            double dirX = Math.cos(yawRad);
            double dirZ = -Math.sin(yawRad);

            // Center = tag position - offset * face direction.
            sumX += p.x - FACE_SIGN * offset * dirX;
            sumY += p.y;
            sumZ += p.z - FACE_SIGN * offset * dirZ;
            count++;
            if (used.length() > 0) used.append(',');
            used.append(tag.getFiducialId());
        }
        if (count == 0) return null;
        usedTagCount = count;
        usedTagIds = used.toString();
        return new double[]{sumX / count, sumY / count, sumZ / count};
    }

    /** Average yaw (degrees) of all visible AprilTags relative to the camera, or NaN if none has a pose. */
    private static double averageTagYawDeg(LLResult result) {
        if (result.getFiducialResults() == null) return Double.NaN;
        double sum = 0.0;
        int count = 0;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null || pose.getOrientation() == null) continue;
            sum += pose.getOrientation().getYaw(AngleUnit.DEGREES);
            count++;
        }
        return count == 0 ? Double.NaN : sum / count;
    }
}
