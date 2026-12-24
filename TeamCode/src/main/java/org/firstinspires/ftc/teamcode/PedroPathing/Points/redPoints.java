package org.firstinspires.ftc.teamcode.PedroPathing.Points;

import com.pedropathing.math.Pose;

/*
 * RED ALLIANCE POINTS
 *
 * Shared field poses used by the red autonomous routines.
 * Units: inches. Heading is in radians.
 * Keep blue's counterpart in bluePoints.java in sync.
 */
public final class redPoints {

    private redPoints() {}

    public static final Pose redGardenHiveStartPosition =
            new Pose(55, 8.6, Math.toRadians(90));

    public static final Pose redGardenHiveShootPosition =
            new Pose(55, 26, Math.toRadians(90));

    public static final Pose redGardenCurveControlPoint =
            new Pose(56.3, 5.7);

    public static final Pose redGardenPosition =
            new Pose(7.6, 8.2, Math.toRadians(180));

    public static final Pose redHiveByGardenRecheckPosition =
            new Pose(25.6, 23.7, Math.toRadians(60));

    public static final Pose redGardenFlowerPosition =
            new Pose(11.7, 47, Math.toRadians(180));

    public static final Pose redHiveFlowerPosition =
            new Pose(46.8, 129.9, Math.toRadians(90));

    // Same spot as redHiveByFlowerRecheckPosition (x, y); only the heading differs (270 here, 300 there).
    public static final Pose redFlowerHiveShootPosition =
            new Pose(39.7, 118.4, Math.toRadians(300));

    public static final Pose redAllianceFencePollenPosition =
            new Pose(8.5, 133.2, Math.toRadians(180));

    public static final Pose redParkNorthPosition =
            new Pose(11, 119.5, Math.toRadians(270));

    public static final Pose redParkSouthPosition =
            new Pose(11, 95.5, Math.toRadians(270));

    public static final Pose redHiveByFlowerRecheckPosition =
            new Pose(39.7, 118.4, Math.toRadians(300));

    // Control point for the curve from the hive recheck spot to the flower hive shoot spot.
    public static final Pose redFlowerHiveShootControlPoint =
            new Pose(20, 122.5);

    // NEW SHOOTING POSITION after collecting at the garden flower (placeholder: same spot as the
    // flower hive shoot position). Change these numbers to move it.
    public static final Pose redGardenNewShootPosition =
            new Pose(39.7, 118.4, Math.toRadians(270));

    // Control point for the curve from the garden hive recheck spot to the garden flower.
    public static final Pose redGardenFlowerControlPoint =
            new Pose(27.1, 50);

    // Control point for the curve from the flower hive spot to the alliance fence pollen.
    public static final Pose redFencePollenControlPoint =
            new Pose(40.8, 137.5);

    // Retreat points after collecting a flower.
    public static final Pose redGardenFlowerRetreatPosition =
            new Pose(18, 47, Math.toRadians(180));

    public static final Pose redHiveFlowerRetreatPosition =
            new Pose(46.8, 123.6, Math.toRadians(90));
}