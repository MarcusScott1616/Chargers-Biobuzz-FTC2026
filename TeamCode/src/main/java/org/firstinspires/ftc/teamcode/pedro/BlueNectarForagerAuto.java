package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Blue Nectar Forager Autonomous — mirrored across X = 72.0" from RedNectarForagerAuto
 * with time-gated fallbacks and optional downward "groundHusky" color pickup.
 */
@Autonomous(name = "Blue Nectar Forager Auto", group = "Autonomous")
public class BlueNectarForagerAuto extends NectarForagerAutoBase {

    public BlueNectarForagerAuto() {
        super("blue");
    }
}
