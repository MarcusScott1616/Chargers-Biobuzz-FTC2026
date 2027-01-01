package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Blue Simple Autonomous: mirrors {@link RedSimpleAuto} cleanly across X = 72.0 in
 * while explicitly orienting Nectar's fixed +90 deg shooter toward Blue Hive 1.
 */
@Autonomous(name = "Blue Simple Auto", group = "Autonomous")
public class BlueSimpleAuto extends SimpleAutoBase {

    public BlueSimpleAuto() {
        super("blue");
    }
}
