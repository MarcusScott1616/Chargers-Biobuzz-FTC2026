package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.SwerveCode.TwoZoneSwerveDrive;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;

import java.io.File;
import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.Locale;

/*
 * Pinpoint Tuning OpMode - step-by-step utility to verify and tune goBILDA Pinpoint
 * encoder directions, straight distance/heading accuracy, and pod offsets (Constants.java).
 *
 * MODES (cycle with Right Bumper):
 *   1. POD DIRECTIONS:   Push forward (+X) and left (+Y); press X/Y to flip pod directions.
 *   2. DISTANCE & YAW:   Press A to zero, push/drive a measured distance or spin 360 deg.
 *   3. OFFSET TUNER:     Press A to zero, spin 360+ deg in place, press B to auto-apply
 *                        calculated xOffset/yOffset (or D-Pad +/-2 mm), then spin again to verify.
 *
 * CONTROLS:
 *   Left Bumper (LB)     Toggle Swerve LIMP (push by hand) <-> DRIVE (sticks @ 40% speed)
 *   Right Bumper (RB)    Cycle tuning mode (1 -> 2 -> 3)
 *   A Button             Zero X, Y, Heading to (0, 0, 0)
 *   Back / Guide         Full Pinpoint IMU recalibrate (keep robot still!)
 *   X / Y Buttons        Mode 1: flip X / Y pod direction
 *   B Button             Mode 3: auto-apply calculated xOffset & yOffset from spin
 *   D-Pad                Mode 3: fine-tune xOffset (Left/Right ±2 mm), yOffset (Up/Down ±2 mm)
 */
@TeleOp(name = "Pinpoint Tuning", group = "Pedro")
public class PinpointTuningOpMode extends OpMode {

    private static final String LOG_TAG = "PinpointTuning";
    private static final String EXPORT_FILENAME = "pinpoint_constants.txt";
    private static final double MM_PER_INCH = 25.4;
    private static final double OFFSET_STEP_MM = 2.0;
    private static final double DRIVE_SPEED_SCALE = 0.40;
    private static final float STICK_DEADZONE = 0.05f;
    private static final double IMU_CAL_SETTLE_SEC = 0.35;

    private enum Mode {
        DIRECTIONS("1: POD DIRECTIONS"),
        DISTANCE_YAW("2: DISTANCE & YAW"),
        OFFSET_TUNER("3: OFFSET TUNER (Spin 360)");

        final String label;
        Mode(String label) { this.label = label; }
        Mode next() { return values()[(ordinal() + 1) % values().length]; }
    }

    private PinpointOdometry odometry;
    private TwoZoneSwerveDrive swerveDrive;
    private boolean swerveReady = false;
    private boolean driveEnabled = false;

    private Mode mode = Mode.DIRECTIONS;
    private double xOffsetMm = Constants.xOffset;
    private double yOffsetMm = Constants.yOffset;
    private GoBildaPinpointDriver.EncoderDirection xDir = Constants.xPodDirection;
    private GoBildaPinpointDriver.EncoderDirection yDir = Constants.yPodDirection;

    private double prevXIn = 0.0;
    private double prevYIn = 0.0;
    private double prevHeadingDeg = 0.0;
    private double unwrappedHeadingDeg = 0.0;
    private double accumRobotXIn = 0.0;
    private double accumRobotYIn = 0.0;
    private double maxDriftIn = 0.0;
    private final ElapsedTime calTimer = new ElapsedTime();
    private String note = "Start in LIMP mode: push forward (+X) and left (+Y) to check signs.";

    private boolean lastLB, lastRB, lastA, lastB, lastX, lastY, lastBack;
    private boolean lastDUp, lastDDown, lastDLeft, lastDRight;

    private float deadzone(float val) {
        return Math.abs(val) > STICK_DEADZONE ? val : 0f;
    }

    @Override
    public void init() {
        odometry = PinpointOdometry.tryInit(hardwareMap, "pinpoint");
        if (odometry == null) {
            telemetry.addLine("ERROR: 'pinpoint' not found! Check Robot Config I2C Bus.");
            telemetry.update();
            return;
        }

        try {
            swerveDrive = new TwoZoneSwerveDrive();
            swerveDrive.init(hardwareMap);
            swerveDrive.setPinpoint(odometry.getDriver());
            swerveDrive.disablePwm();
            swerveReady = true;
        } catch (Exception e) {
            swerveReady = false;
        }

        calTimer.reset();
        telemetry.addLine("Pinpoint Tuning ready. Keep robot still, then press PLAY.");
        telemetry.update();
    }

    @Override
    public void start() {
        driveEnabled = false;
        if (swerveReady) {
            swerveDrive.disablePwm();
            swerveDrive.resetEncoders();
            swerveDrive.resetYaw();
        }
        if (odometry != null) {
            zeroPose();
        }
        snapshotButtons();
    }

    @Override
    public void loop() {
        if (odometry == null) {
            telemetry.addLine("ERROR: 'pinpoint' not configured.");
            telemetry.update();
            return;
        }

        odometry.update();
        if (calTimer.seconds() >= IMU_CAL_SETTLE_SEC && odometry.isPoseValid()) {
            double xIn = odometry.getX();
            double yIn = odometry.getY();
            double hDeg = odometry.getHeadingDeg();
            double dDeg = PinpointOdometry.normalizeDegrees(hDeg - prevHeadingDeg);
            double midHeadingRad = Math.toRadians(prevHeadingDeg + dDeg * 0.5);
            double dxField = xIn - prevXIn;
            double dyField = yIn - prevYIn;

            accumRobotXIn += Math.cos(midHeadingRad) * dxField + Math.sin(midHeadingRad) * dyField;
            accumRobotYIn += -Math.sin(midHeadingRad) * dxField + Math.cos(midHeadingRad) * dyField;
            unwrappedHeadingDeg += dDeg;
            maxDriftIn = Math.max(maxDriftIn, Math.hypot(xIn, yIn));

            prevXIn = xIn;
            prevYIn = yIn;
            prevHeadingDeg = hDeg;
        } else if (odometry.isPoseValid()) {
            resetAccumulators(odometry.getX(), odometry.getY(), odometry.getHeadingDeg());
        }

        handleButtons();
        updateSwerve();
        updateTelemetry();
    }

    private void handleButtons() {
        boolean lb = gamepad1.left_bumper && !lastLB;
        boolean rb = gamepad1.right_bumper && !lastRB;
        boolean a = gamepad1.a && !lastA;
        boolean b = gamepad1.b && !lastB;
        boolean x = gamepad1.x && !lastX;
        boolean y = gamepad1.y && !lastY;
        boolean back = (gamepad1.back || gamepad1.guide) && !lastBack;
        boolean dUp = gamepad1.dpad_up && !lastDUp;
        boolean dDown = gamepad1.dpad_down && !lastDDown;
        boolean dLeft = gamepad1.dpad_left && !lastDLeft;
        boolean dRight = gamepad1.dpad_right && !lastDRight;
        snapshotButtons();

        if (lb && swerveReady) {
            driveEnabled = !driveEnabled;
            if (driveEnabled) {
                swerveDrive.enablePwm();
                swerveDrive.resetYaw();
                note = "DRIVE ON (40% speed). Use sticks to drive/spin.";
            } else {
                swerveDrive.stop();
                swerveDrive.disablePwm();
                note = "LIMP MODE: pods relaxed for pushing by hand.";
            }
        }
        if (rb) {
            mode = mode.next();
            note = "Switched to " + mode.label;
        }
        if (a) {
            zeroPose();
            note = "Pose zeroed to (0, 0, 0 deg).";
        }
        if (back) {
            odometry.reset();
            calTimer.reset();
            resetAccumulators(0.0, 0.0, 0.0);
            note = "Recalibrating Pinpoint IMU — keep robot still!";
        }

        if (mode == Mode.DIRECTIONS) {
            if (x) {
                xDir = flipDirection(xDir);
                applyDirections();
                note = "Flipped X direction to " + xDir;
            }
            if (y) {
                yDir = flipDirection(yDir);
                applyDirections();
                note = "Flipped Y direction to " + yDir;
            }
        } else if (mode == Mode.OFFSET_TUNER) {
            if (dLeft) adjustOffsets(-OFFSET_STEP_MM, 0.0);
            if (dRight) adjustOffsets(OFFSET_STEP_MM, 0.0);
            if (dUp) adjustOffsets(0.0, OFFSET_STEP_MM);
            if (dDown) adjustOffsets(0.0, -OFFSET_STEP_MM);
            if (b) applyEstimatedOffsets();
        }
    }

    private void snapshotButtons() {
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastBack = gamepad1.back || gamepad1.guide;
        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;
        lastDLeft = gamepad1.dpad_left;
        lastDRight = gamepad1.dpad_right;
    }

    private void updateSwerve() {
        if (!swerveReady || !driveEnabled) return;
        swerveDrive.move(
                deadzone(gamepad1.left_stick_x),
                deadzone(-gamepad1.left_stick_y),
                deadzone(gamepad1.right_stick_x),
                DRIVE_SPEED_SCALE);
    }

    private GoBildaPinpointDriver.EncoderDirection flipDirection(GoBildaPinpointDriver.EncoderDirection dir) {
        return dir == GoBildaPinpointDriver.EncoderDirection.FORWARD
                ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD;
    }

    private void resetAccumulators(double xIn, double yIn, double headingDeg) {
        prevXIn = xIn;
        prevYIn = yIn;
        prevHeadingDeg = headingDeg;
        unwrappedHeadingDeg = 0.0;
        accumRobotXIn = 0.0;
        accumRobotYIn = 0.0;
        maxDriftIn = 0.0;
    }

    private void zeroPose() {
        odometry.setPose(0.0, 0.0, 0.0);
        odometry.update();
        if (odometry.isPoseValid()) {
            resetAccumulators(odometry.getX(), odometry.getY(), odometry.getHeadingDeg());
        } else {
            resetAccumulators(0.0, 0.0, 0.0);
        }
    }

    private void applyDirections() {
        odometry.getDriver().setEncoderDirections(xDir, yDir);
        Constants.xPodDirection = xDir;
        Constants.yPodDirection = yDir;
        zeroPose();
        exportConstants();
    }

    private void adjustOffsets(double dxMm, double dyMm) {
        xOffsetMm = Math.round((xOffsetMm + dxMm) * 10.0) / 10.0;
        yOffsetMm = Math.round((yOffsetMm + dyMm) * 10.0) / 10.0;
        applyOffsetsToPinpoint();
        note = String.format(Locale.US, "Offsets -> x=%.1f mm, y=%.1f mm", xOffsetMm, yOffsetMm);
    }

    private void applyEstimatedOffsets() {
        double[] est = computeSuggestedOffsets();
        if (est == null) {
            note = "Spin at least 180 deg in place after pressing A before auto-applying!";
            return;
        }
        xOffsetMm = Math.round(est[0] * 10.0) / 10.0;
        yOffsetMm = Math.round(est[1] * 10.0) / 10.0;
        applyOffsetsToPinpoint();
        zeroPose();
        note = String.format(Locale.US, "Applied! x=%.1f mm, y=%.1f mm. Spin again to verify!",
                xOffsetMm, yOffsetMm);
    }

    private void applyOffsetsToPinpoint() {
        odometry.getDriver().setOffsets(xOffsetMm, yOffsetMm, DistanceUnit.MM);
        Constants.xOffset = xOffsetMm;
        Constants.yOffset = yOffsetMm;
        exportConstants();
    }

    private double[] computeSuggestedOffsets() {
        if (!odometry.isPoseValid() || Math.abs(unwrappedHeadingDeg) < 180.0) {
            return null;
        }
        double totalRad = Math.toRadians(unwrappedHeadingDeg);
        double robotXMm = accumRobotXIn * MM_PER_INCH;
        double robotYMm = accumRobotYIn * MM_PER_INCH;
        double suggestedX = xOffsetMm - (robotXMm / totalRad);
        double suggestedY = yOffsetMm + (robotYMm / totalRad);
        return new double[]{suggestedX, suggestedY};
    }

    private void exportConstants() {
        String snippet = String.format(Locale.US,
                "public static double xOffset = %.1f;\n"
                        + "public static double yOffset = %.1f;\n"
                        + "public static GoBildaPinpointDriver.EncoderDirection xPodDirection =\n"
                        + "        GoBildaPinpointDriver.EncoderDirection.%s;\n"
                        + "public static GoBildaPinpointDriver.EncoderDirection yPodDirection =\n"
                        + "        GoBildaPinpointDriver.EncoderDirection.%s;\n",
                xOffsetMm, yOffsetMm, xDir.name(), yDir.name());
        RobotLog.ii(LOG_TAG, "Tuned Pinpoint Constants:\n%s", snippet);
        try {
            File file = AppUtil.getInstance().getSettingsFile(EXPORT_FILENAME);
            try (PrintWriter out = new PrintWriter(new FileWriter(file, false))) {
                out.print(snippet);
            }
        } catch (Exception e) {
            RobotLog.ww(LOG_TAG, e, "Failed to save %s", EXPORT_FILENAME);
        }
    }

    private void updateTelemetry() {
        boolean valid = odometry.isPoseValid();
        double xIn = valid ? odometry.getX() : Double.NaN;
        double yIn = valid ? odometry.getY() : Double.NaN;
        double hDeg = valid ? odometry.getHeadingDeg() : Double.NaN;

        telemetry.addData("Mode (RB)", mode.label);
        telemetry.addData("Swerve (LB)", !swerveReady ? "NO SWERVE" : (driveEnabled ? "DRIVE (40%)" : "LIMP (Hand Push)"));
        telemetry.addData("Note", note);
        if (valid) {
            telemetry.addData("Pose (A=Zero)", "X: %+.2f in | Y: %+.2f in | H: %+.1f deg", xIn, yIn, hDeg);
            telemetry.addData("Dist / Turns", "%.2f in from (0,0) | Total Spin: %+.1f deg (%.2f turns)",
                    Math.hypot(xIn, yIn), unwrappedHeadingDeg, unwrappedHeadingDeg / 360.0);
        } else {
            telemetry.addData("Pose", "INVALID / CALIBRATING (wait or press Back)");
        }

        if (mode == Mode.DIRECTIONS) {
            telemetry.addLine("Push FORWARD -> X should go + (X button flips X dir)");
            telemetry.addLine("Push LEFT    -> Y should go + (Y button flips Y dir)");
        } else if (mode == Mode.DISTANCE_YAW) {
            telemetry.addLine("Press A at 0\", push/drive 48\" or spin 360 deg and compare above.");
        } else {
            double[] est = computeSuggestedOffsets();
            telemetry.addLine("Press A, spin 360+ deg in place, then press B to apply (or D-Pad ±2 mm).");
            telemetry.addData("Max Spin Drift", "%.2f in (want < 0.5 in)", maxDriftIn);
            telemetry.addData("Auto-Estimate (B)", est == null
                    ? "Spin >= 180 deg in place to compute"
                    : String.format(Locale.US, "xOffset=%.1f mm | yOffset=%.1f mm", est[0], est[1]));
        }

        telemetry.addData("Constants.java", "xOff=%.1f mm, yOff=%.1f mm | X=%s, Y=%s",
                xOffsetMm, yOffsetMm, xDir.name(), yDir.name());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (swerveReady) {
            swerveDrive.stop();
        }
    }
}
