package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Red Simple Autonomous: shoots preloads into Hive 1, optionally sweeps the Red Garden
 * (toggleable with X during INIT or {@link SimpleAutoBase#DEFAULT_GARDEN_ENABLED}), and sweeps
 * the Park Zone from near side to far side to guarantee the Park Ranking Point.
 */
@Autonomous(name = "Red Simple Auto", group = "Autonomous")
public class RedSimpleAuto extends SimpleAutoBase {

    public RedSimpleAuto() {
        super("red");
    }
}
