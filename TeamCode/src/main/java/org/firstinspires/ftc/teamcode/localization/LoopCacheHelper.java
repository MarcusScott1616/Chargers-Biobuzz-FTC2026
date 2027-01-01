package org.firstinspires.ftc.teamcode.localization;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.SwerveCode.SwerveDriveV2;

import java.util.Collections;
import java.util.List;

/**
 * Configures deterministic MANUAL bulk caching on all REV Lynx hubs and OctoQuad,
 * so each loop performs at most one bulk read per hub and one I2C read from OctoQuad.
 */
public final class LoopCacheHelper {

    private List<LynxModule> hubs = Collections.emptyList();
    private OctoQuad octoquad = null;

    public void init(HardwareMap hMap) {
        try {
            hubs = hMap.getAll(LynxModule.class);
            for (LynxModule hub : hubs) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            }
        } catch (Exception ignored) {
            hubs = Collections.emptyList();
        }

        try {
            octoquad = hMap.tryGet(OctoQuad.class, SwerveDriveV2.OCTOQUAD_NAME);
            if (octoquad != null) {
                octoquad.setCachingMode(OctoQuad.CachingMode.MANUAL);
            }
        } catch (Exception ignored) {
            octoquad = null;
        }
        refresh();
    }

    /** Clears Lynx bulk caches and refreshes the OctoQuad snapshot once per OpMode loop. */
    public void refresh() {
        for (LynxModule hub : hubs) {
            try {
                hub.clearBulkCache();
            } catch (Exception ignored) {}
        }
        if (octoquad != null) {
            try {
                octoquad.refreshCache();
            } catch (Exception ignored) {}
        }
    }
}
