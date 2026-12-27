package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.TeleOp.FearOfBot;

import dev.nextftc.robot.opmode.NextAutonomous;

/*
 * RED INDEPENDENT AUTO
 *
 * LAUNCH the pre-loads at the audience CELL, intake the GARDEN, then check for a HIVE TIP.
 *   Tipped     -> work the rear CELL.
 *   Not tipped -> LAUNCH again, use the wall FLOWER, LAUNCH.
 * Then PARK on the rear side, starting after 25 s at the latest.
 *
 * The sequences are in BaseRedAuto.
 */
@NextAutonomous(name = "Red Independent Auto", group = "Auto")
public class RedIndependentAuto extends BaseRedAuto {

    public RedIndependentAuto(FearOfBot robot) {
        super(robot);
    }

    @Override
    protected Command routine() {
        return tipAudienceCell()
                .checkHiveTip()
                    .tipped(scoreRearCell())
                    .notTipped(retryAudienceCell())
                .parkRearSide()
                .build();
    }
}
