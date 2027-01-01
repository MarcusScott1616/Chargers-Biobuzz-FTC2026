package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Red Nectar Forager Autonomous — uses NectarForager.pp sequence with time-gated
 * fallbacks and optional downward "groundHusky" color pickup.
 */
@Autonomous(name = "Red Nectar Forager Auto", group = "Autonomous")
public class RedNectarForagerAuto extends NectarForagerAutoBase {

    public RedNectarForagerAuto() {
        super("red");
    }
}
