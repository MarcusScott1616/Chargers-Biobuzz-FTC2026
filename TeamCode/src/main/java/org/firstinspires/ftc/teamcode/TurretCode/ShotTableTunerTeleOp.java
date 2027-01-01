package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.SwerveCode.TwoZoneSwerveDrive;
import org.firstinspires.ftc.teamcode.localization.FieldConstants;
import org.firstinspires.ftc.teamcode.localization.LoopCacheHelper;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;
import org.firstinspires.ftc.teamcode.localization.TagCamera;

import java.io.File;
import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.Locale;

/*
 * Shot Table Tuner - Interactive shooter & shot-table tuning OpMode.
 *
 * Workflow:
 *   1. Before PLAY: X = BLUE, A = RED, D-Pad Up/Down = Hive 1/2.
 *   2. Press X during PLAY once on each turret to auto-calibrate flywheel feedforward (flyKF).
 *   3. Press RB to spin up the selected turret, drive to a shot-table distance (36..132 in),
 *      and press RT to shoot 1 test ball.
 *   4. Adjust RPM (D-Pad Up/Down ±50) and Hood (D-Pad Left/Right ±1°) until shots stay in.
 *   5. Press A to save the tuned (Hood, RPM) into the nearest shot-table row and export
 *      the Java tables to RobotLog and FIRST/settings/shot_tables.txt.
 *
 * GAMEPAD 1 (PLAY):
 *   Left / Right Stick  Field-Centric Drive & Rotate (Back/Guide = reset drive yaw)
 *   Left Trigger        Intake ON at 70% (while held)
 *   Right Bumper (RB)   Toggle active turret Flywheel ON / OFF
 *   Right Trigger (RT)  Shoot 1 test ball
 *   Left Bumper (LB)    Switch turret being tuned (NECTAR <-> POLLEN)
 *   Y Button            Toggle Primary Localization (PINPOINT <-> VISION)
 *   X Button            Auto-Calibrate active flywheel flyKF (~3 sec)
 *   D-Pad Up / Down     RPM ±50 on top of shot table
 *   D-Pad Left / Right  Hood Angle ±1.0° on top of shot table
 *   A Button            Save tuned (Hood, RPM) into nearest Shot Table row
 *   B Button            Reset live RPM & Hood tweaks back to Shot Table
 */
@Disabled

@TeleOp(name = "Shot Table Tuner", group = "Turret")
public class ShotTableTunerTeleOp extends OpMode {

    private static final String LOG_TAG = "ShotTableTuner";
    private static final String EXPORT_FILENAME = "shot_tables.txt";
    private static final String DEFAULT_ALLIANCE = "blue";
    private static final float STICK_DEADZONE = 0.05f;
    private static final double RPM_STEP = 50.0;
    private static final double HOOD_STEP_DEG = 1.0;
    private static final double INTAKE_POWER = 0.70;

    private static final double CAL_LOW_POWER = 0.50;
    private static final double CAL_HIGH_POWER = 0.85;
    private static final double CAL_SETTLE_SEC = 1.0;
    private static final double CAL_PHASE_SEC = 1.5;

    private enum CalState { IDLE, LOW_POWER, HIGH_POWER }

    private final TwoZoneSwerveDrive swerveDrive = new TwoZoneSwerveDrive();
    private final ChassisAlignController alignController = new ChassisAlignController();
    private final Turret nectar = Turret.stationaryNectar();
    private final Turret pollen = Turret.pollen();
    private final TurretAutoLogic feeder = new TurretAutoLogic();
    private final LoopCacheHelper loopCache = new LoopCacheHelper();
    private DcMotor intakeMotor;

    private TagCamera turretCam;
    private PinpointOdometry odometry;

    private String alliance = null;
    private int targetHiveNumber = 1;
    private boolean preferPinpoint = true;
    private boolean tuningNectar = true;
    private boolean flywheelOn = false;

    private double rpmOffset = 0.0;
    private double hoodOffsetDeg = 0.0;
    private int fallbackRowIdx = 2; // 60 in default if neither Pinpoint nor camera has distance

    private CalState calState = CalState.IDLE;
    private final ElapsedTime calTimer = new ElapsedTime();
    private final ElapsedTime initTimer = new ElapsedTime();
    private double calSum = 0.0;
    private int calSamples = 0;
    private double calLowAvgRpm = 0.0;

    private String statusBanner = "Press X to auto-calibrate flyKF, or RB + RT to test shot.";

    private boolean lastLB, lastRB, lastRT, lastA, lastB, lastX, lastY;
    private boolean lastDUp, lastDDown, lastDLeft, lastDRight;

    private float deadzone(float val) {
        return Math.abs(val) > STICK_DEADZONE ? val : 0f;
    }

    @Override
    public void init() {
        odometry = PinpointOdometry.tryInit(hardwareMap, "pinpoint");
        turretCam = TagCamera.tryInit(hardwareMap, "turretHusky");
        preferPinpoint = (odometry != null);

        pollen.init(hardwareMap, turretCam, turretCam); // turretHusky is mounted on Pollen
        nectar.init(hardwareMap, turretCam, null);
        nectar.setMasterTurret(pollen);
        nectar.setOdometry(odometry);
        pollen.setOdometry(odometry);
        nectar.setOdometryPrimary(preferPinpoint);
        pollen.setOdometryPrimary(preferPinpoint);
        feeder.init(hardwareMap);

        swerveDrive.init(hardwareMap);
        if (odometry != null) {
            swerveDrive.setPinpoint(odometry.getDriver());
            swerveDrive.setAutoUpdatePinpoint(false);
        }
        intakeMotor = hardwareMap.tryGet(DcMotor.class, "intakeMotor");
        if (intakeMotor != null) {
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        loopCache.init(hardwareMap);
        initTimer.reset();
        telemetry.addLine("Shot Table Tuner ready. X=BLUE, A=RED, D-Pad Up/Down=Hive 1/2.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        loopCache.refresh();
        if (gamepad1.x) alliance = "blue";
        if (gamepad1.a) alliance = "red";
        if (gamepad1.b) {
            PinpointOdometry.clearSavedFieldPose();
            Turret.clearSavedTurretZeros();
            nectar.resetTurretAtStartAngle(false);
            pollen.resetTurretAtStartAngle(false);
        }
        if (gamepad1.dpad_up) targetHiveNumber = 1;
        if (gamepad1.dpad_down) targetHiveNumber = 2;
        if (odometry != null) odometry.update();

        String activeAlliance = alliance != null ? alliance : DEFAULT_ALLIANCE;
        telemetry.addData("Alliance", alliance == null ? "DEFAULT (" + DEFAULT_ALLIANCE.toUpperCase() + ")" : alliance.toUpperCase());
        telemetry.addData("Target Hive", "Hive " + targetHiveNumber + " (D-Pad Up/Down)");
        telemetry.addData("Turret Zero", Turret.hasAnySavedTurretZero()
                ? String.format(Locale.US, "AUTO SAVED [B=Reset %+.0f°]", pollen.turretStartAngleDeg)
                : String.format(Locale.US, "START %+.0f° (N:%s P:%+.0f°)",
                        pollen.turretStartAngleDeg, nectar.getTurretPanState(), pollen.getMeasuredTurretDeg()));
        telemetry.addData("Start Pose", PinpointOdometry.describeStartPose(activeAlliance));
        telemetry.addLine("Press PLAY when ready.");
        telemetry.update();
    }

    @Override
    public void start() {
        if (alliance == null) {
            alliance = DEFAULT_ALLIANCE;
        }
        if (odometry != null) {
            odometry.applyTeleOpStartPose(alliance, targetHiveNumber, initTimer.seconds());
        }
        nectar.setTargetHiveNumber(targetHiveNumber);
        pollen.setTargetHiveNumber(targetHiveNumber);
        swerveDrive.enablePwm();
        swerveDrive.resetEncoders();
        if (!Turret.hasSavedTurretZero(nectar.getServoName())) {
            nectar.resetTurretAtStartAngle(false);
        }
        if (!Turret.hasSavedTurretZero(pollen.getServoName())) {
            pollen.resetTurretAtStartAngle(false);
        }
        if (odometry != null && odometry.isPoseValid()) {
            swerveDrive.setFieldForwardHeadingDeg(FieldConstants.getAllianceStationForwardHeadingDeg(alliance));
        } else {
            swerveDrive.resetYaw();
        }

        flywheelOn = false;
        calState = CalState.IDLE;
        alignController.reset();
        resetTuningOffsets();
        snapshotButtons();
    }

    @Override
    public void loop() {
        loopCache.refresh();
        if (odometry != null) {
            odometry.update();
        }
        if (gamepad1.back || gamepad1.guide) {
            swerveDrive.resetYaw();
        }
        float strafeX = deadzone(gamepad1.left_stick_x);
        float strafeY = deadzone(-gamepad1.left_stick_y);
        float manualRotate = deadzone(gamepad1.right_stick_x);

        if (intakeMotor != null) {
            intakeMotor.setPower(gamepad1.left_trigger > 0.3f ? INTAKE_POWER : 0.0);
        }

        handleButtons();

        boolean pinpointHealthy = odometry != null && odometry.isPoseValid();
        if (turretCam != null && (!preferPinpoint || !pinpointHealthy)) {
            turretCam.update();
        }

        Turret active = activeTurret();
        Turret idle = tuningNectar ? pollen : nectar;
        idle.setFlywheelOn(false);
        idle.setManualMode(false);

        if (calState != CalState.IDLE) {
            active.setFlywheelOn(true);
            runCalibrationStep(active);
        } else {
            applyActiveShotTarget(active);
            active.setFlywheelOn(flywheelOn || feeder.isBusy());
        }

        pollen.update(alliance);
        nectar.update(alliance);

        boolean autoAlign = tuningNectar && calState == CalState.IDLE
                && (gamepad1.right_trigger > 0.3f || feeder.isBusy())
                && manualRotate == 0f;
        float effectiveRotate;
        if (autoAlign) {
            boolean hasTarget = (nectar.isUsingOdometryFallback() && pinpointHealthy) || nectar.isTagVisible();
            boolean translating = Math.hypot(strafeX, strafeY) > 0.08;
            effectiveRotate = alignController.calculate(
                    nectar.getAimErrorDeg(), hasTarget, translating, odometry, swerveDrive.getSpeedScale());
        } else {
            alignController.reset();
            effectiveRotate = manualRotate;
        }
        swerveDrive.move(strafeX, strafeY, effectiveRotate);

        feeder.update(active.readyToShoot());
        updateTelemetry(active, pinpointHealthy);
    }

    private Turret activeTurret() {
        return tuningNectar ? nectar : pollen;
    }

    private void handleButtons() {
        boolean lbPressed = gamepad1.left_bumper && !lastLB;
        boolean rbPressed = gamepad1.right_bumper && !lastRB;
        boolean rtPressed = (gamepad1.right_trigger > 0.3f) && !lastRT;
        boolean aPressed = gamepad1.a && !lastA;
        boolean bPressed = gamepad1.b && !lastB;
        boolean xPressed = gamepad1.x && !lastX;
        boolean yPressed = gamepad1.y && !lastY;
        boolean dUp = gamepad1.dpad_up && !lastDUp;
        boolean dDown = gamepad1.dpad_down && !lastDDown;
        boolean dLeft = gamepad1.dpad_left && !lastDLeft;
        boolean dRight = gamepad1.dpad_right && !lastDRight;
        snapshotButtons();

        if (lbPressed) {
            cancelCalibration();
            tuningNectar = !tuningNectar;
            resetTuningOffsets();
            statusBanner = "Switched to " + (tuningNectar ? "NECTAR" : "POLLEN");
        }
        if (rbPressed) {
            if (calState != CalState.IDLE) {
                cancelCalibration();
                flywheelOn = false;
            } else {
                flywheelOn = !flywheelOn;
            }
        }
        if (yPressed) {
            if (preferPinpoint && turretCam != null) {
                preferPinpoint = false;
            } else if (!preferPinpoint && odometry != null) {
                preferPinpoint = true;
            }
            nectar.setOdometryPrimary(preferPinpoint);
            pollen.setOdometryPrimary(preferPinpoint);
        }
        if (xPressed) {
            if (calState == CalState.IDLE) {
                startCalibration();
            } else {
                cancelCalibration();
            }
        }
        if (calState != CalState.IDLE) {
            return;
        }

        if (dUp) rpmOffset += RPM_STEP;
        if (dDown) rpmOffset -= RPM_STEP;
        if (dRight || dLeft) {
            if (activeTurret().isFixedHood()) {
                hoodOffsetDeg = 0.0;
                statusBanner = String.format(Locale.US,
                        "Nectar hood is FIXED (%.0f°) - tune RPM with D-Pad Up/Down.", activeTurret().hoodInitDeg);
            } else {
                if (dRight) hoodOffsetDeg += HOOD_STEP_DEG;
                if (dLeft) hoodOffsetDeg -= HOOD_STEP_DEG;
            }
        }
        if (bPressed) {
            resetTuningOffsets();
            statusBanner = "Reset live RPM & Hood tweaks to Shot Table.";
        }
        if (aPressed) {
            saveCurrentRow(activeTurret());
        }
        if (rtPressed && !feeder.isBusy()) {
            flywheelOn = true;
            feeder.fireShots(1);
        }
    }

    private void snapshotButtons() {
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;
        lastRT = gamepad1.right_trigger > 0.3f;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastDUp = gamepad1.dpad_up;
        lastDDown = gamepad1.dpad_down;
        lastDLeft = gamepad1.dpad_left;
        lastDRight = gamepad1.dpad_right;
    }

    private void resetTuningOffsets() {
        rpmOffset = 0.0;
        hoodOffsetDeg = 0.0;
        nectar.setManualMode(false);
        pollen.setManualMode(false);
    }

    private double[] computeActiveTarget(Turret active) {
        double dist = active.getDistanceIn();
        if (dist > 0) {
            fallbackRowIdx = nearestRowIndex(active.shotTable, dist);
        }
        double[] base = dist > 0
                ? active.lookUpShot(dist)
                : new double[]{active.shotTable[fallbackRowIdx][1], active.shotTable[fallbackRowIdx][2]};
        double hood = active.isFixedHood()
                ? Range.clip(active.hoodInitDeg, active.hoodMinDeg, active.hoodMaxDeg)
                : Range.clip(base[0] + hoodOffsetDeg, active.hoodMinDeg, active.hoodMaxDeg);
        double rpm = Range.clip(base[1] + rpmOffset, 0.0, Turret.MOTOR_FREE_RPM);
        return new double[]{hood, rpm};
    }

    private void applyActiveShotTarget(Turret active) {
        double dist = active.getDistanceIn();
        double[] target = computeActiveTarget(active);
        if (rpmOffset == 0.0 && hoodOffsetDeg == 0.0 && dist > 0) {
            active.setManualMode(false);
            return;
        }
        active.setManualMode(true);
        active.setManualShot(target[1], target[0]);
    }

    private void startCalibration() {
        calState = CalState.LOW_POWER;
        calSum = 0.0;
        calSamples = 0;
        calLowAvgRpm = 0.0;
        calTimer.reset();
        statusBanner = "Calibrating flyKF (0.50 power)...";
    }

    private void cancelCalibration() {
        nectar.clearCalibrationPower();
        pollen.clearCalibrationPower();
        if (calState != CalState.IDLE) {
            calState = CalState.IDLE;
            statusBanner = "Calibration cancelled.";
        }
    }

    private void runCalibrationStep(Turret active) {
        double t = calTimer.seconds();
        if (calState == CalState.LOW_POWER) {
            active.setCalibrationPower(CAL_LOW_POWER);
            if (t >= CAL_SETTLE_SEC) {
                calSum += active.getCurrentRpm();
                calSamples++;
            }
            if (t >= CAL_PHASE_SEC) {
                calLowAvgRpm = calSamples > 0 ? calSum / calSamples : 0.0;
                calState = CalState.HIGH_POWER;
                calSum = 0.0;
                calSamples = 0;
                calTimer.reset();
                statusBanner = "Calibrating flyKF (0.85 power)...";
            }
            return;
        }

        active.setCalibrationPower(CAL_HIGH_POWER);
        if (t >= CAL_SETTLE_SEC) {
            calSum += active.getCurrentRpm();
            calSamples++;
        }
        if (t >= CAL_PHASE_SEC) {
            double highAvgRpm = calSamples > 0 ? calSum / calSamples : 0.0;
            active.clearCalibrationPower();
            calState = CalState.IDLE;

            if (highAvgRpm < -200.0) {
                statusBanner = String.format(Locale.US,
                        "CAL ABORT: Encoder negative (%.0f RPM). Flip flywheelReversed!", highAvgRpm);
            } else if (highAvgRpm < 200.0) {
                statusBanner = "CAL ABORT: No encoder RPM detected. Check encoder cable.";
            } else {
                double newKF = Range.clip(CAL_HIGH_POWER / highAvgRpm, 0.00010, 0.00040);
                active.flyKF = newKF;
                double estMax = highAvgRpm / CAL_HIGH_POWER;
                statusBanner = String.format(Locale.US,
                        "CAL OK! flyKF=%.6f (0.50->%.0f, 0.85->%.0f, ~Max %.0f)",
                        newKF, calLowAvgRpm, highAvgRpm, estMax);
                RobotLog.ii(LOG_TAG, "%s %s", tuningNectar ? "NECTAR" : "POLLEN", statusBanner);
            }
        }
    }

    private void saveCurrentRow(Turret active) {
        double dist = active.getDistanceIn();
        double[] target = computeActiveTarget(active);
        int row = dist > 0 ? nearestRowIndex(active.shotTable, dist) : fallbackRowIdx;

        active.shotTable[row][1] = Math.round(target[0] * 10.0) / 10.0;
        active.shotTable[row][2] = Math.round(target[1]);
        resetTuningOffsets();

        exportShotTables();
        statusBanner = String.format(Locale.US, "SAVED [%.0f in]: Hood %.1f°, %.0f RPM",
                active.shotTable[row][0], active.shotTable[row][1], active.shotTable[row][2]);
    }

    private int nearestRowIndex(double[][] table, double distanceIn) {
        int bestIdx = 0;
        double bestDiff = Math.abs(distanceIn - table[0][0]);
        for (int i = 1; i < table.length; i++) {
            double diff = Math.abs(distanceIn - table[i][0]);
            if (diff < bestDiff) {
                bestDiff = diff;
                bestIdx = i;
            }
        }
        return bestIdx;
    }

    private void exportShotTables() {
        String nectarJava = formatTableJava("NECTAR_SHOT_TABLE", Turret.NECTAR_SHOT_TABLE);
        String pollenJava = formatTableJava("POLLEN_SHOT_TABLE", Turret.POLLEN_SHOT_TABLE);
        String combined = nectarJava + "\n" + pollenJava;
        RobotLog.ii(LOG_TAG, "Updated shot tables:\n%s", combined);

        try {
            File file = AppUtil.getInstance().getSettingsFile(EXPORT_FILENAME);
            try (PrintWriter out = new PrintWriter(new FileWriter(file, false))) {
                out.print(combined);
            }
        } catch (Exception e) {
            RobotLog.ww(LOG_TAG, e, "Failed to write %s", EXPORT_FILENAME);
        }
    }

    private String formatTableJava(String name, double[][] table) {
        StringBuilder sb = new StringBuilder();
        sb.append("public static final double[][] ").append(name).append(" = {\n");
        for (double[] row : table) {
            sb.append(String.format(Locale.US, "        {%4.0f, %4.1f, %4.0f},\n", row[0], row[1], row[2]));
        }
        sb.append("};\n");
        return sb.toString();
    }

    private void updateTelemetry(Turret active, boolean pinpointHealthy) {
        String turretName = tuningNectar ? "NECTAR" : "POLLEN";
        double dist = active.getDistanceIn();
        int rowIdx = dist > 0 ? nearestRowIndex(active.shotTable, dist) : fallbackRowIdx;
        double rowDist = active.shotTable[rowIdx][0];
        String moveHint = "NO DIST";
        if (dist > 0) {
            double diff = dist - rowDist;
            if (Math.abs(diff) <= 1.5) {
                moveHint = "ON ROW!";
            } else if (diff > 0) {
                moveHint = String.format(Locale.US, "Drive %.1f in CLOSER", diff);
            } else {
                moveHint = String.format(Locale.US, "Drive %.1f in BACK", -diff);
            }
        }

        telemetry.addData("Tuning Turret (LB)", "%s | Hive %d | Loc (Y): %s",
                turretName, targetHiveNumber, preferPinpoint ? "PINPOINT" : "VISION");
        telemetry.addData("Note", statusBanner);
        telemetry.addData("Distance", dist > 0
                ? String.format(Locale.US, "%.1f in | Nearest Row: [%.0f in] (%s)", dist, rowDist, moveHint)
                : String.format(Locale.US, "No Pose/Tag -> Using Row [%.0f in]", rowDist));
        telemetry.addData("Table Row [%.0f in]", "Hood %.1f° | %.0f RPM",
                rowDist, active.shotTable[rowIdx][1], active.shotTable[rowIdx][2]);
        telemetry.addData("Live Tweaks (DPad)", active.isFixedHood()
                ? String.format(Locale.US, "RPM %+.0f | Hood FIXED | A=Save | B=Reset", rpmOffset)
                : String.format(Locale.US, "RPM %+.0f | Hood %+.1f° | A=Save | B=Reset", rpmOffset, hoodOffsetDeg));
        telemetry.addData("Flywheel (RB/RT/X)", "%s | %.0f / %.0f RPM | Pwr:%.2f | flyKF=%.6f",
                active.isFlywheelOn() ? "ON" : "OFF",
                active.getCurrentRpm(), active.getTargetRpm(), active.getFlywheelPower(), active.flyKF);
        telemetry.addData("Hood & Aim", "Hood %.1f° (%s) | Turret %.1f°->%.1f° [%s Err:%+.1f°] | Ready: %s",
                active.getTargetHoodDeg(), active.getHoodServoStatus(),
                active.getTurretDeg(), active.getTargetTurretDeg(), active.getTurretPanState(),
                active.getAimErrorDeg(), active.readyToShoot());
        if (pinpointHealthy) {
            telemetry.addData("Pose", "X: %.1f, Y: %.1f, H: %.1f°",
                    odometry.getX(), odometry.getY(), odometry.getHeadingDeg());
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        cancelCalibration();
        flywheelOn = false;
        if (intakeMotor != null) {
            intakeMotor.setPower(0);
        }
        feeder.stop();
        nectar.stop();
        pollen.stop();
        swerveDrive.stop();
    }
}
