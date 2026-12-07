package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;      // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;      // The Panels object this mechanism adds its readouts to.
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
public class Limelight implements Mechanism {

    // ---- Settings ----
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
    private double alignErrorDeg() {
        boolean useCenter = ALIGN_TO_HIVE_CENTER && !Double.isNaN(centerBearingDeg);
        return useCenter ? centerBearingDeg : (tagYawDeg - TARGET_YAW_DEG);
    }

    public double centerBearingDeg() { return centerBearingDeg; }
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

        if (result != null && result.isValid()) {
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
                case 38: return 6.5;
                case 39: return 2.75;
                case 40: return -2.75;
                case 41: return -6.5;
                case 42: return 6.5;
                case 43: return 2.75;
                case 44: return -2.75;
                case 45: return -6.5;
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
        }
        if (count == 0) return null;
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
