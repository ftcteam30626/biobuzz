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

    // Starting Position of Independent Auto
    public static final Pose redGardenHiveStartPosition =
            new Pose(55, 8.6, Math.toRadians(90));

    // Shooting Position for Garden Hive
    public static final Pose redGardenHiveShootPosition =
            new Pose(55, 26, Math.toRadians(90));

    //  When curving to the garden, this control point lets the path be smoother and intake all 4 garden balls
    public static final Pose redGardenCurveControlPoint =
            new Pose(56.3, 5.7);

    // This position collects the 4 garden balls in the independent auto
    public static final Pose redGardenPosition =
            new Pose(7.6, 8.2, Math.toRadians(180));

    // This point is for making sure the garden hive is tipped
    public static final Pose redHiveByGardenRecheckPosition =
            new Pose(25.6, 23.7, Math.toRadians(60));

    // This point is for collecting the 4 balls from the flower nearby the garden
    public static final Pose redGardenFlowerPosition =
            new Pose(11.7, 47, Math.toRadians(180));

    // This point is for collecting the 4 balls from the flower nearby the hive
    public static final Pose redHiveFlowerPosition =
            new Pose(46.8, 129.9, Math.toRadians(90));

    // Same spot as redHiveByFlowerRecheckPosition (x, y); only the heading differs (270 here, 300 there).
    public static final Pose redFlowerHiveShootPosition =
            new Pose(39.7, 118.4, Math.toRadians(300));

    // Same spot as redFlowerHiveShootPosition, facing 90 (turn here, then drive to the hive flower).
    public static final Pose redFlowerHiveShootFacing90Position =
            new Pose(redFlowerHiveShootPosition.x(), redFlowerHiveShootPosition.y(), Math.toRadians(90));

    // Same spot as redFlowerHiveShootPosition, facing 180 (turn here, then drive to the fence pollen).
    public static final Pose redFlowerHiveShootFacing180Position =
            new Pose(redFlowerHiveShootPosition.x(), redFlowerHiveShootPosition.y(), Math.toRadians(180));

    // Same spot as redFlowerHiveShootPosition, facing 270 (turn here before shooting).
    public static final Pose redFlowerHiveShootFacing270Position =
            new Pose(redFlowerHiveShootPosition.x(), redFlowerHiveShootPosition.y(), Math.toRadians(270));

    // This point is for collecting the four ball fence laid by our alliance
    public static final Pose redAllianceFencePollenPosition =
            new Pose(8.5, 133.2, Math.toRadians(180));

    // This point parks higher up in the parking space
    public static final Pose redParkNorthPosition =
            new Pose(11, 119.5, Math.toRadians(270));

    // This point parks lower in the parking space
    public static final Pose redParkSouthPosition =
            new Pose(11, 95.5, Math.toRadians(270));

    // This point is for making sure the flower hive is tipped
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

    // Retreat points after collecting from the garden flower.
    public static final Pose redGardenFlowerRetreatPosition =
            new Pose(18, 47, Math.toRadians(180));

    // Retreat points after collecting from the hive flower.
    public static final Pose redHiveFlowerRetreatPosition =
            new Pose(46.8, 123.6, Math.toRadians(90));
}