package org.firstinspires.ftc.teamcode.PedroPathing.Points;

import com.pedropathing.math.Pose;

/*
 * BLUE ALLIANCE POINTS
 *
 * Shared field poses used by the blue autonomous routines.
 * Units: inches. Heading is the third value, in degrees via Math.toRadians.
 * Mirrored from red: x -> 141.6 - x, y -> 140.6 - y
 * (offsets chosen so redGardenHiveStartPosition (55, 7.6) maps to the measured blue start (86.6, 133)).
 * Keep red's counterpart in redPoints.java in sync.
 */
public final class bluePoints {
    private bluePoints() {}

    public static final Pose blueGardenHiveStartPosition = new Pose(86.6, 133, Math.toRadians(270));
    // TODO: set the real coordinates. NaN on purpose: the auto fails safe (stops) instead of driving to a made-up spot.
    public static final Pose blueFlowerHiveStartPosition = new Pose(Double.NaN, Double.NaN);
    public static final Pose blueGardenHiveShootPosition = new Pose(Double.NaN, Double.NaN);
    public static final Pose blueGardenPosition = new Pose(132.8, 132.4, Math.toRadians(0));
    public static final Pose blueHiveByGardenRecheckPosition = new Pose(108.6, 127.6, Math.toRadians(240));
    public static final Pose blueGardenFlowerPosition = new Pose(129.9, 93.6, Math.toRadians(0));
    public static final Pose blueHiveFlowerPosition = new Pose(94.8, 10.7, Math.toRadians(270));
    public static final Pose blueFlowerHiveShootPosition = new Pose(85.1, 21.7, Math.toRadians(90));
    public static final Pose blueAllianceFencePollenPosition = new Pose(132.8, 8.2, Math.toRadians(0));
    public static final Pose blueParkNorthPosition = new Pose(130.6, 21.1, Math.toRadians(90));
    public static final Pose blueParkSouthPosition = new Pose(130.6, 45.1, Math.toRadians(90));
    public static final Pose blueHiveByFlowerRecheckPosition = new Pose(101.9, 22.2, Math.toRadians(120));
    // Control points for the curve from the hive 1 recheck spot to the hive flower (red's mirrored).
    public static final Pose blueHiveFlowerControl1 = new Pose(141.6, 110.9);
    public static final Pose blueHiveFlowerControl2 = new Pose(125.52, 21.28);
}
