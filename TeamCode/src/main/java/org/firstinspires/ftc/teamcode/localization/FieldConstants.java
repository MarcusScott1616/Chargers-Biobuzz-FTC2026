package org.firstinspires.ftc.teamcode.localization;

/**
 * Shared BIOBUZZ field geometry constants and alliance mirroring helpers.
 * Coordinate frame (matches Pedro Pathing): X = 0..144 (Red wall to Blue wall),
 * Y = 0..144 (Audience wall to top scoring wall), heading 0 deg = +X, 90 deg = +Y.
 */
public final class FieldConstants {

    public static final double FIELD_SIZE_IN = 144.0;
    public static final double FIELD_CENTER_X_IN = FIELD_SIZE_IN / 2.0;

    // Hive 1 = near/downfield (starts UP); Hive 2 = far/upfield (starts DOWN).
    public static double RED_HIVE_1_X = 45.0,  RED_HIVE_1_Y = 43.0;
    public static double RED_HIVE_2_X = 45.0,  RED_HIVE_2_Y = 89.0;
    public static double BLUE_HIVE_1_X = 96.5, BLUE_HIVE_1_Y = 43.0;
    public static double BLUE_HIVE_2_X = 96.5, BLUE_HIVE_2_Y = 89.0;

    // Default alliance start-tile poses when TeleOp starts standalone (without Auto beforehand).
    public static final double BLUE_START_X_IN = 89.185, BLUE_START_Y_IN = 14.518, BLUE_START_HEADING_DEG = 90.0;
    public static final double RED_START_X_IN  = 54.815, RED_START_Y_IN  = 14.518, RED_START_HEADING_DEG  = 90.0;

    private FieldConstants() {
    }

    public static boolean isBlue(String alliance) {
        return "blue".equalsIgnoreCase(alliance);
    }

    /** Mirrors a Red-side X coordinate across the field centerline (X = 72.0 in). */
    public static double mirrorX(double redX) {
        return FIELD_SIZE_IN - redX;
    }

    /** Mirrors a Red-side heading (degrees) across X = 72.0 into [0, 360). */
    public static double mirrorHeadingDeg(double redHeadingDeg) {
        return normalizeDeg360(180.0 - redHeadingDeg);
    }

    public static double normalizeDeg360(double deg) {
        if (!Double.isFinite(deg)) return 0.0;
        double mod = deg % 360.0;
        return mod < 0.0 ? mod + 360.0 : mod;
    }

    public static double normalizeDeg180(double deg) {
        if (!Double.isFinite(deg)) return 0.0;
        double mod = ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return mod == -180.0 ? 180.0 : mod;
    }

    public static double getHiveX(String alliance, int hiveNumber) {
        if ("red".equalsIgnoreCase(alliance)) {
            return (hiveNumber == 2) ? RED_HIVE_2_X : RED_HIVE_1_X;
        }
        return (hiveNumber == 2) ? BLUE_HIVE_2_X : BLUE_HIVE_1_X;
    }

    public static double getHiveY(String alliance, int hiveNumber) {
        if ("red".equalsIgnoreCase(alliance)) {
            return (hiveNumber == 2) ? RED_HIVE_2_Y : RED_HIVE_1_Y;
        }
        return (hiveNumber == 2) ? BLUE_HIVE_2_Y : BLUE_HIVE_1_Y;
    }

    /** Hysteresis band (inches) around the Y midpoint so crossing the line never flip-flops Hives. */
    public static final double HIVE_AUTO_SWITCH_HYSTERESIS_IN = 3.0;

    /** Y coordinate halfway between Hive 1 (43") and Hive 2 (89") -> 66.0 in. */
    public static double getHiveMidpointY(String alliance) {
        return 0.5 * (getHiveY(alliance, 1) + getHiveY(alliance, 2));
    }

    /**
     * Picks Hive 1 or Hive 2 automatically from robot field Y using hysteresis around the midpoint
     * between the two Hives (switches 1->2 above midpoint + hysteresis, 2->1 below midpoint - hysteresis).
     */
    public static int chooseHiveForY(String alliance, double fieldYIn, int currentHiveNumber, double hysteresisIn) {
        double midY = getHiveMidpointY(alliance);
        if (!Double.isFinite(fieldYIn)) {
            return (currentHiveNumber == 2) ? 2 : 1;
        }
        if (currentHiveNumber != 1 && currentHiveNumber != 2) {
            return fieldYIn >= midY ? 2 : 1;
        }
        double hyst = Math.max(0.0, hysteresisIn);
        if (currentHiveNumber == 2) {
            return fieldYIn < (midY - hyst) ? 1 : 2;
        }
        return fieldYIn > (midY + hyst) ? 2 : 1;
    }

    public static String getHiveClusterName(String alliance, int hiveNumber) {
        String side = "red".equalsIgnoreCase(alliance) ? "red" : "blue";
        int idx = (hiveNumber == 2) ? 2 : 1;
        return side + " " + idx;
    }

    public static double getStartX(String alliance) {
        return "red".equalsIgnoreCase(alliance) ? RED_START_X_IN : BLUE_START_X_IN;
    }

    public static double getStartY(String alliance) {
        return "red".equalsIgnoreCase(alliance) ? RED_START_Y_IN : BLUE_START_Y_IN;
    }

    public static double getStartHeadingDeg(String alliance) {
        return "red".equalsIgnoreCase(alliance) ? RED_START_HEADING_DEG : BLUE_START_HEADING_DEG;
    }

    /**
     * Competition driver-station forward heading in field degrees:
     * Red drivers stand along X=0 facing +X (0 deg); Blue drivers stand along X=144 facing -X (180 deg).
     */
    public static double getAllianceStationForwardHeadingDeg(String alliance) {
        return "red".equalsIgnoreCase(alliance) ? 0.0 : 180.0;
    }
}
