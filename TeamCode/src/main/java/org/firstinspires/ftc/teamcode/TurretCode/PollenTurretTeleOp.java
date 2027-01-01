package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.SwerveCode.SwerveDriveV2;
import org.firstinspires.ftc.teamcode.localization.TagCamera;

/*
 * Pollen Turret Mockup TeleOp - standalone single-turret OpMode for testing the Pollen turret
 * driven by a Continuous Rotation Servo (CRServo) with a 33T -> 90T gear reduction and a
 * side-mounted HuskyLens tilted 29 degrees upwards.
 *
 *   No drivetrain required. Reads AprilTag clusters on the Hive, drives the
 *   continuous pan servo toward the target tag (compensating for the 3.5" side mount), computes
 *   distance from the 29° camera tilt + ty, runs hood + flywheel from Turret.POLLEN_SHOT_TABLE,
 *   and feeds 4-ball volleys via TurretAutoLogic once goal flywheel RPM is reached.
 *
 * BEFORE PLAY (init_loop):
 *   X = BLUE alliance | A = RED alliance | Y = ALL tag clusters (for bench testing any tag)
 *   B = Toggle start pose (+90° auto-deploy R->L vs 0° safe hold without startup spin)
 *
 * GAMEPAD 1 (PLAY):
 *   Right Bumper (RB)   Toggle Flywheel ON / OFF
 *   Right Trigger (RT)  Hold for continuous feeding (spins flywheel & waits for goal RPM)
 *   Y / B               Flywheel Speed ±100 RPM
 *   D-Pad Up / Down     Hood Angle ±1.0°
 *   D-Pad Left          Intake ON at 70% power while held
 *   Left Bumper (LB)    Stop pan servo & zero turret angle at 0°
 *   Left Stick X        Manual pan override (CRServo power)
 *
 * HARDWARE NAMES (Driver Station Config):
 *   "turretHusky"     HuskyLens mounted on side of Pollen turret at 29° upward tilt
 *   "pollenTurret"    Turret pan Continuous Rotation Servo (CRServo, 33T -> 90T gear ratio)
 *   "pollenFlywheel"  Flywheel motor (DcMotorEx, goBILDA 5203 6000 RPM)
 *   "pollenHood"      Hood servo (optional on mockup)
 *   "indexMotor"      Feeder motor (falls back to "feederMotor" / "pollenFeeder")
 *   "intakeMotor"     Intake motor (falls back to "intake", runs at 70% while D-Pad Left is held)
 */

@TeleOp(name = "Pollen Turret TeleOp", group = "Turret")
public class PollenTurretTeleOp extends OpMode {

    // ==================== Mockup Camera & Gear Settings ====================
    private static final double CAMERA_TILT_DEG = 29.0;        // upward pitch of side-mounted HuskyLens
    private static final double CAMERA_HEIGHT_IN = 15.0;       // floor to center of HuskyLens lens
    private static final double TAG_HEIGHT_IN = 50.0;          // floor to center of Hive AprilTag
    // Lateral offset from turret shooter center (looking forward): + = RIGHT of center, - = LEFT of center
    private static final double CAMERA_SIDE_OFFSET_IN = 3.5;
    private static final double DEFAULT_PARALLAX_DIST_IN = 60.0; // fallback distance before first tag read
    private static final double AIM_TRIM_DEG = 5.5;              // fixed yaw trim on top of side-mount parallax
    private static final double INITIAL_FLYWHEEL_RPM_OFFSET = 0.0;   // no extra RPM tack-on by default (Y/B still adjusts ±100)
    private static final double FLYWHEEL_RPM_STEP = 100.0;       // RPM adjustment per Y/B press
    private static final double HOOD_ANGLE_STEP_DEG = 1.0;       // hood angle adjustment per D-Pad Up/Down press
    private static final double INTAKE_POWER = 0.70;             // 70% intake power while D-Pad Left is held

    /** Turret gear reduction: 33T on CRServo/encoder -> 90T on turret (~2.727:1). */
    private static final double SERVO_GEAR_TEETH = 33.0;
    private static final double TURRET_GEAR_TEETH = 90.0;
    private static final double TURRET_GEAR_RATIO = TURRET_GEAR_TEETH / SERVO_GEAR_TEETH; // 2.7273

    // ==================== Continuous Servo Aiming (OctoQuad Closed-Loop) ====================
    private static final boolean INITIAL_TURRET_REVERSED = false;
    private static final boolean INITIAL_TURRET_ENCODER_REVERSED = true;
    private static final double INITIAL_FAST_PAN_POWER = 0.65;
    private static final double INITIAL_APPROACH_POWER = 0.36;
    private static final double INITIAL_CREEP_POWER = 0.22;
    private static final double RAMP_END_DEG = 25.0;               // two-zone transition into gentle approach ramp
    private static final double RAMP_EXPONENT = 1.0;               // >=1 eases down gently near zero for smooth settles
    private static final double AIM_TOLERANCE_DEG = 2.5;           // stop turning once within ±2.5°
    private static final double AIM_WAKE_DEG = 5.0;                // Schmitt-trigger hysteresis band to prevent hunting
    private static final double LEAD_TIME_SEC = 0.025;             // gentle close-range braking lookahead for servo/I2C lag
    private static final double MANUAL_PAN_POWER = 0.65;           // max CRServo power for Left Stick X

    private static final String DEFAULT_ALLIANCE = "blue";
    private static final float STICK_DEADZONE = 0.15f;

    // ==================== Subsystems ====================
    private final Turret pollen = Turret.pollen();
    private final TurretAutoLogic feeder = new TurretAutoLogic();
    private DcMotor intakeMotor;
    private String intakeMotorName = "NONE";
    private TagCamera turretCam;
    private String activeCamName = "turretHusky";
    private OctoQuad octoquad;
    private String octoquadBankLabel = "UNKNOWN";
    private final int[] initEncTicks = new int[8];
    private boolean hasInitEncSnapshot = false;

    // ==================== State ====================
    private String alliance = DEFAULT_ALLIANCE; // "blue", "red", or null (any cluster)
    private boolean allianceChosen = false;
    private boolean deployOnStart = true;
    private boolean lastInitB = false;
    private boolean flywheelToggle = false;
    private double flywheelRpmOffset = INITIAL_FLYWHEEL_RPM_OFFSET;
    private double hoodAngleOffsetDeg = 0.0;
    private double baseIdleRpm = 1500.0;
    private double baseInitHoodDeg = 27.0;

    private boolean lastRB = false;
    private boolean lastLB = false;
    private boolean lastY = false;
    private boolean lastB = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void init() {


        // Prefer "turretHusky", fall back to other common mockup names if configured
        String[] candidateCams = {"turretHusky", "pollenHusky", "stationaryHusky", "husky"};
        for (String name : candidateCams) {
            if (hardwareMap.tryGet(HuskyLens.class, name) != null) {
                activeCamName = name;
                break;
            }
        }
        turretCam = TagCamera.init(hardwareMap, activeCamName);

        Turret.clearSavedTurretZeros();

        // Configure Pollen turret for side-mounted 29-deg upward camera & OctoQuad Ch5 encoder (+90 deg right start)
        pollen.cameraTiltDeg = CAMERA_TILT_DEG;
        pollen.cameraHeightIn = CAMERA_HEIGHT_IN;
        pollen.tagHeightIn = TAG_HEIGHT_IN;
        pollen.aimOffsetDeg = Math.toDegrees(Math.atan2(-CAMERA_SIDE_OFFSET_IN, DEFAULT_PARALLAX_DIST_IN))
                + AIM_TRIM_DEG;
        pollen.aimToleranceDeg = AIM_TOLERANCE_DEG;
        pollen.turretGearRatio = TURRET_GEAR_RATIO;
        pollen.turretServoReversed = INITIAL_TURRET_REVERSED;
        pollen.turretEncoderReversed = INITIAL_TURRET_ENCODER_REVERSED;
        pollen.panMaxPower = INITIAL_FAST_PAN_POWER;
        pollen.panApproachPower = INITIAL_APPROACH_POWER;
        pollen.panCreepPower = INITIAL_CREEP_POWER;
        pollen.panRampEndDeg = RAMP_END_DEG;
        pollen.panRampExponent = RAMP_EXPONENT;
        pollen.panWakeDeg = AIM_WAKE_DEG;
        pollen.panLeadTimeSec = LEAD_TIME_SEC;
        pollen.flywheelReversed = false;
        baseIdleRpm = pollen.idleRpm;
        baseInitHoodDeg = pollen.hoodInitDeg;
        pollen.shotTable = new double[Turret.POLLEN_SHOT_TABLE.length][3];
        applyShotTableOffsets();
        pollen.init(hardwareMap, turretCam, turretCam, false);
        feeder.tryInit(hardwareMap);

        octoquad = hardwareMap.tryGet(OctoQuad.class, SwerveDriveV2.OCTOQUAD_NAME);
        if (octoquad != null) {
            try {
                octoquadBankLabel = String.valueOf(octoquad.getChannelBankConfig());
            } catch (Exception ignored) {
                octoquadBankLabel = "UNKNOWN";
            }
            for (int ch = 0; ch < initEncTicks.length; ch++) {
                initEncTicks[ch] = octoquad.readSinglePosition_Caching(ch);
            }
            hasInitEncSnapshot = true;
        } else {
            octoquadBankLabel = "MISSING";
            hasInitEncSnapshot = false;
        }
        deployOnStart = true;
        lastInitB = gamepad1.b;
        pollen.turretStartAngleDeg = Turret.POLLEN_START_ANGLE_DEG;
        pollen.deployToCenterOnStart = true;
        baseInitHoodDeg = pollen.hoodInitDeg;

        intakeMotor = hardwareMap.tryGet(DcMotor.class, "intakeMotor");
        intakeMotorName = intakeMotor != null ? "intakeMotor" : "NONE";
        if (intakeMotor == null) {
            intakeMotor = hardwareMap.tryGet(DcMotor.class, "intake");
            if (intakeMotor != null) {
                intakeMotorName = "intake";
            }
        }
        if (intakeMotor != null) {
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intakeMotor.setPower(0.0);
        }

        telemetry.addLine("=== Pollen Turret Ready (CRServo 33T:90T + OctoQuad) ===");
        telemetry.addData("Camera", "%s (tilt %.0f deg, side %+.1f in)",
                activeCamName, pollen.cameraTiltDeg, CAMERA_SIDE_OFFSET_IN);
        telemetry.addData("Encoder", pollen.hasTurretEncoder()
                ? String.format("OctoQuad Ch%d (%+.0f° start)", pollen.turretEncoderChannel, pollen.turretStartAngleDeg)
                : "NOT FOUND (Open-Loop Tag Track)");
        telemetry.addData("Feeder", feeder.hasMotor() ? feeder.getMotorName() : "NOT FOUND");
        telemetry.addData("Intake", intakeMotor != null ? intakeMotorName : "NOT FOUND");
        telemetry.addLine("Choose target: X = BLUE | A = RED | Y = ALL TAGS");
        telemetry.update();




    }

    @Override
    public void init_loop() {
        if (gamepad1.x) {
            alliance = "blue";
            allianceChosen = true;
        } else if (gamepad1.a) {
            alliance = "red";
            allianceChosen = true;
        } else if (gamepad1.y) {
            alliance = null;
            allianceChosen = true;
        }

        boolean initBPressed = gamepad1.b && !lastInitB;
        lastInitB = gamepad1.b;
        if (initBPressed) {
            deployOnStart = !deployOnStart;
            pollen.turretStartAngleDeg = deployOnStart ? Turret.POLLEN_START_ANGLE_DEG : 0.0;
            pollen.deployToCenterOnStart = deployOnStart;
            pollen.resetTurretAtStartAngle(false);
        }

        telemetry.addLine("=== INIT: Pollen Turret Mockup ===");
        telemetry.addData("Target Filter", allianceChosen
                ? (alliance == null ? "ALL CLUSTERS (Test)" : alliance.toUpperCase())
                : "DEFAULT (" + DEFAULT_ALLIANCE.toUpperCase() + ") — press X=BLUE, A=RED, Y=ALL");
        telemetry.addData("Start Mode [B]", deployOnStart
                ? String.format("TUCKED %+.0f° (Auto-Deploys R->L to 0° on Play)", Turret.POLLEN_START_ANGLE_DEG)
                : "HOLD 0° (No Startup Spin — Safe Manual Test)");
        telemetry.addData("Camera", "%s (tilt %.0f deg, side %+.1f in)",
                activeCamName, pollen.cameraTiltDeg, CAMERA_SIDE_OFFSET_IN);
        telemetry.addData("Encoder", pollen.hasTurretEncoder()
                ? String.format("OctoQuad Ch%d (Ticks %d | Start %+.0f°)",
                        pollen.turretEncoderChannel, pollen.getTurretRawTicks(), pollen.turretStartAngleDeg)
                : "NOT FOUND (Open-Loop)");
        if (octoquad != null && hasInitEncSnapshot) {
            int[] chTicks = new int[8];
            StringBuilder moved = new StringBuilder();
            for (int ch = 0; ch < 8; ch++) {
                chTicks[ch] = octoquad.readSinglePosition_Caching(ch);
                int delta = chTicks[ch] - initEncTicks[ch];
                if (Math.abs(delta) >= 20) {
                    if (moved.length() > 0) moved.append(", ");
                    moved.append(String.format("Ch%d (%+d)", ch, delta));
                }
            }
            telemetry.addData("OctoQuad Bank", octoquadBankLabel);
            telemetry.addData("Ch4..7 Raw", "4:%d | 5:%d | 6:%d | 7:%d",
                    chTicks[4], chTicks[5], chTicks[6], chTicks[7]);
            telemetry.addData("Hand-Turn Check", moved.length() > 0
                    ? moved.toString()
                    : "NONE YET — turn Pollen gently by hand");
        }
        telemetry.addData("Feeder", feeder.hasMotor() ? feeder.getMotorName() : "NOT FOUND");
        telemetry.addData("Intake", intakeMotor != null ? intakeMotorName : "NOT FOUND");
        telemetry.update();
    }

    @Override
    public void start() {
        flywheelToggle = false;
        pollen.clearManualPanPower();
        pollen.turretStartAngleDeg = deployOnStart ? Turret.POLLEN_START_ANGLE_DEG : 0.0;
        pollen.deployToCenterOnStart = deployOnStart;
        pollen.resetTurretAtStartAngle(false);

        lastRB = gamepad1.right_bumper;
        lastLB = gamepad1.left_bumper;
        lastY = gamepad1.y;
        lastB = gamepad1.b;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
    }

    /** Applies live flywheel RPM (Y/B) and hood angle (D-Pad Up/Down) offsets on top of Turret.POLLEN_SHOT_TABLE. */
    private void applyShotTableOffsets() {
        for (int i = 0; i < Turret.POLLEN_SHOT_TABLE.length; i++) {
            pollen.shotTable[i][0] = Turret.POLLEN_SHOT_TABLE[i][0];
            pollen.shotTable[i][1] = Math.max(pollen.hoodMinDeg, Math.min(pollen.hoodMaxDeg,
                    Turret.POLLEN_SHOT_TABLE[i][1] + hoodAngleOffsetDeg));
            pollen.shotTable[i][2] = Math.max(0.0, Math.min(Turret.MOTOR_FREE_RPM,
                    Turret.POLLEN_SHOT_TABLE[i][2] + flywheelRpmOffset));
        }
        pollen.idleRpm = Math.max(0.0, Math.min(Turret.MOTOR_FREE_RPM,
                baseIdleRpm + flywheelRpmOffset));
        // Keep D-Pad Up/Down live even before an AprilTag is detected (bench testing).
        pollen.hoodInitDeg = Math.max(pollen.hoodMinDeg, Math.min(pollen.hoodMaxDeg,
                baseInitHoodDeg + hoodAngleOffsetDeg));
    }

    @Override
    public void loop() {
        // ----- Edge-triggered button reads -----
        boolean rbPressed = gamepad1.right_bumper && !lastRB;
        boolean lbPressed = gamepad1.left_bumper && !lastLB;
        boolean rtHeld = gamepad1.right_trigger > 0.3f;
        boolean yPressed = gamepad1.y && !lastY;
        boolean bPressed = gamepad1.b && !lastB;
        boolean dUpPressed = gamepad1.dpad_up && !lastDpadUp;
        boolean dDownPressed = gamepad1.dpad_down && !lastDpadDown;

        lastRB = gamepad1.right_bumper;
        lastLB = gamepad1.left_bumper;
        lastY = gamepad1.y;
        lastB = gamepad1.b;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        // ----- Shooter & Tuning (Flywheel RPM Y+/B-, Hood Angle D-Pad U+/D-) -----
        if (rbPressed) {
            flywheelToggle = !flywheelToggle;
        }
        boolean offsetsChanged = false;
        if (yPressed) {
            flywheelRpmOffset = Math.min(Turret.MOTOR_FREE_RPM, flywheelRpmOffset + FLYWHEEL_RPM_STEP);
            offsetsChanged = true;
        }
        if (bPressed) {
            flywheelRpmOffset = Math.max(-Turret.MOTOR_FREE_RPM, flywheelRpmOffset - FLYWHEEL_RPM_STEP);
            offsetsChanged = true;
        }
        double minHoodOffset = pollen.getDistanceIn() > 0
                ? -(pollen.hoodMaxDeg - pollen.hoodMinDeg)
                : (pollen.hoodMinDeg - baseInitHoodDeg);
        double maxHoodOffset = pollen.getDistanceIn() > 0
                ? (pollen.hoodMaxDeg - pollen.hoodMinDeg)
                : (pollen.hoodMaxDeg - baseInitHoodDeg);
        if (dUpPressed) {
            hoodAngleOffsetDeg = Math.min(maxHoodOffset, hoodAngleOffsetDeg + HOOD_ANGLE_STEP_DEG);
            offsetsChanged = true;
        }
        if (dDownPressed) {
            hoodAngleOffsetDeg = Math.max(minHoodOffset, hoodAngleOffsetDeg - HOOD_ANGLE_STEP_DEG);
            offsetsChanged = true;
        }
        if (offsetsChanged) {
            applyShotTableOffsets();
        }
        if (lbPressed) {
            pollen.zeroEncoderAtAngle(0.0);
        }

        feeder.setContinuousFeed(rtHeld);

        // Intake at 70% power while D-Pad Left is pressed
        double intakePower = gamepad1.dpad_left ? INTAKE_POWER : 0.0;
        if (intakeMotor != null) {
            intakeMotor.setPower(intakePower);
        }

        // Compensate for parallel side-mounted camera parallax at the current distance
        double effectiveDist = pollen.getDistanceIn() > 0 ? pollen.getDistanceIn() : DEFAULT_PARALLAX_DIST_IN;
        double parallaxDeg = Math.toDegrees(Math.atan2(-CAMERA_SIDE_OFFSET_IN, effectiveDist));
        pollen.aimOffsetDeg = parallaxDeg + AIM_TRIM_DEG;

        // Spin flywheel if toggled ON (RB), RT held, or feeder volley in progress
        boolean spinFlywheel = flywheelToggle || rtHeld || feeder.isBusy();
        pollen.setFlywheelOn(spinFlywheel);

        // Manual stick pan override (else Turret runs OctoQuad + CRServo closed-loop)
        float panStick = Math.abs(gamepad1.left_stick_x) > STICK_DEADZONE ? gamepad1.left_stick_x : 0f;
        if (panStick != 0f) {
            pollen.setManualPanPower(panStick * MANUAL_PAN_POWER);
        } else {
            pollen.clearManualPanPower();
        }

        // ----- Camera + Turret + Feeder Update (waits strictly until goal flywheel RPM is reached) -----
        turretCam.update();
        pollen.update(alliance);
        boolean atGoalRpm = pollen.isAtTargetRpm();
        feeder.update(atGoalRpm);

        // ----- Telemetry -----
        TagClusters.Result cluster = TagClusters.identify(turretCam.getBlocks(), alliance);
        String targetLabel = (alliance == null) ? "ALL" : alliance.toUpperCase();

        telemetry.addLine("=== Pollen Turret (CRServo 33:90 + OctoQuad) ===");
        telemetry.addData("Mode", "AUTO (Tag Track + 90° Offset)");
        telemetry.addData("Alliance", targetLabel);
        telemetry.addData("Cluster", cluster.name == null ? "none"
                : String.format("%s (%d%% tags)", cluster.name, cluster.percentFound()));
        telemetry.addData("Pan", "[%-12s] Srv:%+.2f | Meas:%+.1f° -> Tgt:%+.1f° (Ticks:%d | LB=Zero 0°)",
                pollen.getTurretPanState(), pollen.getTurretPanPower(),
                pollen.getMeasuredTurretDeg(), pollen.getTargetTurretDeg(), pollen.getTurretRawTicks());
        if (pollen.isTurretSafetyTripped()) {
            telemetry.addLine("!! PAN SAFETY TRIP (" + pollen.getTurretPanState()
                    + ") - Check OctoQuad Ch5 / polarity or clear with Left Stick X / LB !!");
        }
        telemetry.addData("Aim", "Err:%+.1f° | Offset:%+.1f° (Side:%+.1f\" Trim:%+.1f°)",
                pollen.getAimErrorDeg(), pollen.aimOffsetDeg,
                CAMERA_SIDE_OFFSET_IN, AIM_TRIM_DEG);
        telemetry.addData("Distance", pollen.getDistanceIn() > 0
                ? String.format("%.1f in %s", pollen.getDistanceIn(), pollen.isTooFar() ? "(TOO FAR)" : "")
                : "no tag");
        telemetry.addData("Flywheel (RB/RT, Y+/B-)", "%s | %.0f / %.0f RPM | Pwr:%.2f (AtGoal:%s | Offset:%+.0f)",
                pollen.isFlywheelOn() ? "ON" : "OFF",
                pollen.getCurrentRpm(), pollen.getTargetRpm(), pollen.getFlywheelPower(),
                atGoalRpm, flywheelRpmOffset);
        telemetry.addData("Hood (DPad U+/D-)", "%.1f deg (%s | Offset:%+.1f°)",
                pollen.getTargetHoodDeg(), pollen.getHoodServoStatus(), hoodAngleOffsetDeg);
        telemetry.addData("Intake (DPad Left 70%)", intakeMotor == null
                ? "NOT FOUND"
                : (intakePower > 0 ? String.format("ON (%.0f%%)", intakePower * 100.0) : "IDLE (0%)"));
        telemetry.addData("Feeder (" + feeder.getMotorName() + ")", feeder.isBusy()
                ? (feeder.isContinuousFeed()
                        ? (atGoalRpm ? "CONTINUOUS FEED" : "WAITING FOR GOAL RPM")
                        : String.format("%s (%d left%s)", feeder.getFeedState(), feeder.getShotsRemaining(),
                                atGoalRpm ? "" : " - waiting for RPM"))
                : "IDLE (Hold RT = Continuous Feed)");
        String statusText;
        if (feeder.isBusy() && !atGoalRpm) {
            statusText = "WAITING FOR GOAL RPM...";
        } else if (feeder.isBusy()) {
            statusText = feeder.isContinuousFeed()
                    ? "FEEDING CONTINUOUSLY (Hold RT)"
                    : ("FEEDING VOLLEY (" + feeder.getShotsRemaining() + " left)");
        } else if (pollen.readyToShoot()) {
            statusText = pollen.isTooFar() ? "AT SPEED & AIMED (Too Far)" : "READY TO SHOOT!";
        } else {
            statusText = "ALIGNING / SPINNING UP";
        }
        telemetry.addData("Status", statusText);
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheelToggle = false;
        if (intakeMotor != null) {
            intakeMotor.setPower(0.0);
        }
        feeder.stop();
        pollen.stop();
    }
}
