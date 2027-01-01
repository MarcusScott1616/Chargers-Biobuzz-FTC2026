package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.TurretCode.Turret;
import org.firstinspires.ftc.teamcode.TurretCode.TurretAutoLogic;
import org.firstinspires.ftc.teamcode.localization.FieldConstants;
import org.firstinspires.ftc.teamcode.localization.HuskyColorCamera;
import org.firstinspires.ftc.teamcode.localization.LoopCacheHelper;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;
import org.firstinspires.ftc.teamcode.localization.TagCamera;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

/**
 * Shared state machine for RedNectarForagerAuto and BlueNectarForagerAuto,
 * derived from NectarForager.pp (mirrored cleanly across X = 72.0" for Blue).
 *
 * Strategy (5 cycles, up to ~20 balls, gated by match clock):
 *   1. Dump preloads into Hive 1 while sweeping Hive 1 corral.
 *   2. Collect channel balls via downward "groundHusky" (or blind corral sweep fallback),
 *      then sprint upfield while shooting on the move toward Hive 2.
 *   3. Refill at Loading Zone, drive to Hive 2 check point, verify if Hive 2 tipped;
 *      if still upright, fire Loading Zone volley to tip it.
 *   4. Sweep/track Hive 2 spill balls via "groundHusky" (or sweep fallback), sprint
 *      downfield toward Hive 1, check Hive 1 upright/tipped and fire if upright.
 *   5. Sweep/track Hive 1 spill balls via "groundHusky" (or sweep fallback), back out
 *      to shooting range, fire final volley, and curve safely to ParkNear.
 *
 * Safety & Fallbacks:
 *   - Missing "groundHusky": gracefully falls back to geometric corral sweep paths.
 *   - Corridor clamping: Husky chasing is bounded to the safe Red/Blue side corridor so
 *     the robot never chases across the field centerline or into the Hive truss.
 *   - Time gates: every major cycle checks remaining match seconds and skips directly to
 *     the safest ParkNear route (direct line if upfield, outside Bezier if downfield)
 *     before the 30s buzzer.
 */
public abstract class NectarForagerAutoBase extends OpMode {

    // ==================== Hardware Names & Color IDs ====================
    protected static final String TURRET_CAMERA_NAME = "turretHusky";
    protected static final String GROUND_CAMERA_NAME = "groundHusky";

    // Standardized HuskyLens Color Recognition IDs (1=Yellow/Pollen, 2=Red Nectar, 3=Blue Nectar)
    protected static final int POLLEN_COLOR_ID      = 1;
    protected static final int RED_NECTAR_COLOR_ID  = 2;
    protected static final int BLUE_NECTAR_COLOR_ID = 3;

    // Color detection disabled: use continuous-intake geometric sweeps whenever looking for balls.
    public static boolean USE_GROUND_HUSKY = false;

    // ==================== Timing & Time-Gated Fallbacks (seconds) ====================
    protected static final double MATCH_DURATION_SECONDS          = 30.0;
    protected static final double PRELOAD_SETTLE_SECONDS          = 1.00; // wait 1.0s after Hive 1 tips to intake fallen balls
    protected static final double PRELOAD_FEED_MAX_SECONDS        = 2.50; // cap waiting for preload volley before starting settle
    protected static final double SHOOT_ON_MOVE_GRACE_SECONDS     = 0.80; // brief settle after sprint if volley still finishing
    protected static final double LOADING_INTAKE_SECONDS          = 0.75; // dwell at Loading Zone for intake grab
    protected static final double HIVE_TIP_CHECK_SECONDS          = 0.40; // observe AprilTags to verify Hive upright vs tipped
    protected static final double HIVE_TIP_CHECK_MAX_SECONDS      = 1.25; // hard ceiling while turret finishes turning to face Hive
    protected static final double AIM_MAX_SECONDS                 = 1.25; // max wait for flywheel/turret lock before firing

    // Remaining-time gates before entering later cycles:
    protected static final double CYCLE_THREE_LOADING_MIN_SEC     = 12.5; // need >=12.5s left to visit Loading Zone
    protected static final double CYCLE_THREE_HIVE_TWO_MIN_SEC    = 7.0;  // need >=7.0s left after Loading Zone to shoot Hive 2
    protected static final double CYCLE_FOUR_DOWNFIELD_MIN_SEC    = 8.5;  // need >=8.5s left to sprint downfield to Hive 1
    protected static final double CYCLE_FIVE_PICKUP_MIN_SEC       = 6.2;  // need >=6.2s left to sweep Hive 1 second spill
    protected static final double CYCLE_FIVE_SHOT_MIN_SEC         = 4.2;  // need >=4.2s left to back out and fire final volley
    protected static final double PARK_RESERVE_DIRECT_SEC         = 3.8;  // emergency divert to ParkNear at phase boundaries
    protected static final double PARK_DEADLINE_SECONDS           = 2.6;  // hard cutoff during late aim/shoot to guarantee park

    // ==================== Shooter & Intake Constants ====================
    protected static final int    SHOTS_PER_VOLLEY                = 4;
    protected static final double INTAKE_POWER                    = 0.70;

    // ==================== Ground HuskyLens Visual Servoing ====================
    protected static final double KP_ALIGN_STRAFE                 = 0.025;
    protected static final double KP_ALIGN_TURN                   = 0.015;
    protected static final double HUSKY_APPROACH_SPEED            = 0.35;
    protected static final double HUSKY_MAX_CORRECTION            = 0.45;
    protected static final double HUSKY_INTAKE_TY_THRESHOLD       = -2.0;
    protected static final int    HUSKY_INTAKE_AREA_THRESHOLD     = 3500;
    protected static final double HUSKY_SWALLOW_DRIVE_POWER       = 0.22;
    protected static final double HUSKY_SWALLOW_SECONDS           = 0.40;
    protected static final double HUSKY_LOST_GRACE_SECONDS        = 0.25;
    protected static final double HUSKY_PICKUP_MAX_SECONDS        = 1.60;
    protected static final int    HUSKY_MAX_BALLS_PER_PICKUP      = 2;

    // ==================== Tuned Geometry (Red-frame; Blue mirrors automatically) ====================
    // Corridor nudged to X=62" (from 57.6-59.4" in .pp) for >13" center clearance from Red HIVE (X=48.6").
    private static final double CORRIDOR_X_IN                     = 62.0;
    // Loading Zone X nudged slightly off wall (from 9.50" in .pp) to avoid wall slam.
    private static final double LOADING_ZONE_X_IN                 = 11.5;
    // Downfield shot Y pulled back slightly (from 26.1" in .pp) for cleaner Hive 1 rim clearance.
    private static final double FINAL_SHOT_Y_IN                   = 15.0;
    private static final double UPFIELD_SAFE_PARK_Y_IN            = 70.0;
    private static final double DYNAMIC_PATH_SKIP_DIST_IN         = 1.5;

    // ==================== Alliance & Pose Helpers ====================
    private final String alliance;
    private final boolean isBlue;
    private final int allianceNectarColorId;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Canonical poses (built in init for Red or mirrored for Blue)
    private Pose startPose;
    private Pose corralOnePose;
    private Pose channelPickupEndPose;
    private Pose upfieldCorridorPose;
    private Pose loadingApproachPose;
    private Pose loadingIntakePose;
    private Pose checkHiveTwoPose;
    private Pose corralHiveTwoPose;
    private Pose hiveTwoSpillEndPose;
    private Pose downfieldCheckHiveOnePose;
    private Pose corralHiveOnePose;
    private Pose hiveOneSpillEndPose;
    private Pose finalShotPose;
    private Pose parkNearPose;

    // Pre-built static Pedro paths
    private Path toCorralOne;
    private Path toChannelPickup;
    private Path toLoadingApproach;
    private Path toLoadingIntake;
    private Path toCheckHiveTwo;
    private Path toCorralHiveTwo;
    private Path toHiveTwoSpill;
    private Path toCorralHiveOne;
    private Path toHiveOneSpill;

    // ==================== Hardware ====================
    private Follower follower;
    private TagCamera turretCam;
    private HuskyColorCamera groundCam;
    private final PinpointOdometry odometry = PinpointOdometry.forExternalPose();
    private final Turret nectar = Turret.stationaryNectar();
    private final Turret pollen = Turret.pollen();
    private final TurretAutoLogic feeder = new TurretAutoLogic();
    private final LoopCacheHelper loopCache = new LoopCacheHelper();
    private DcMotor intakeMotor;
    private double lastIntakePower = Double.NaN;

    // ==================== State Machine ====================
    protected enum State {
        // Cycle 1: Preload shot + Hive 1 dump corral
        SHOOT_PRELOAD_AND_CORRAL_ONE,
        SETTLE_PRELOAD_CORRAL,

        // Cycle 2: Channel pickup (groundHusky or sweep) + upfield shoot-on-the-move
        INTAKE_CHANNEL,
        SPRINT_UPFIELD_AND_SHOOT_FORAGED,

        // Cycle 3: Loading Zone refill + check Hive 2 tipping
        DRIVE_TO_LOADING_APPROACH,
        DRIVE_TO_LOADING_INTAKE,
        DWELL_LOADING_INTAKE,
        DRIVE_TO_CHECK_HIVE_TWO,
        CHECK_HIVE_TWO_TIPPING,
        AIM_HIVE_TWO,
        SHOOT_HIVE_TWO,

        // Cycle 4: Hive 2 spill pickup + downfield sprint & check Hive 1
        DRIVE_TO_CORRAL_HIVE_TWO,
        INTAKE_HIVE_TWO_SPILL,
        SPRINT_DOWNFIELD_CHECK_HIVE_ONE,
        CHECK_HIVE_ONE_TIPPING,
        AIM_HIVE_ONE,
        SHOOT_HIVE_ONE,

        // Cycle 5: Hive 1 spill pickup + final shot
        DRIVE_TO_CORRAL_HIVE_ONE,
        INTAKE_HIVE_ONE_SPILL,
        DRIVE_TO_FINAL_SHOT,
        AIM_FINAL_SHOT,
        SHOOT_FINAL,

        // Safe Park & Done
        DRIVE_TO_PARK,
        DONE
    }

    private enum PickupMode {
        PATH_SWEEP_AND_SCAN,
        HUSKY_CHASING,
        HUSKY_SWALLOWING
    }

    private State state = State.SHOOT_PRELOAD_AND_CORRAL_ONE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime preloadFallTimer = new ElapsedTime();
    private final ElapsedTime sprintArrivalTimer = new ElapsedTime();
    private final ElapsedTime tipObservationTimer = new ElapsedTime();
    private boolean preloadFallTimerStarted = false;
    private boolean sprintArrived = false;
    private boolean tipObservationStarted = false;

    // Pickup sub-state tracking
    private PickupMode pickupMode = PickupMode.PATH_SWEEP_AND_SCAN;
    private final ElapsedTime pickupSubTimer = new ElapsedTime();
    private final ElapsedTime targetLostTimer = new ElapsedTime();
    private int ballsCollectedInPickup = 0;

    protected NectarForagerAutoBase(String alliance) {
        this.alliance = alliance.toLowerCase();
        this.isBlue = "blue".equalsIgnoreCase(this.alliance);
        this.allianceNectarColorId = this.isBlue ? BLUE_NECTAR_COLOR_ID : RED_NECTAR_COLOR_ID;
    }

    @Override
    public void init() {
        initPosesAndPaths();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        Turret.clearSavedTurretZeros();
        turretCam = TagCamera.tryInit(hardwareMap, TURRET_CAMERA_NAME);
        groundCam = USE_GROUND_HUSKY ? HuskyColorCamera.tryInit(hardwareMap, GROUND_CAMERA_NAME) : null;

        pollen.init(hardwareMap, turretCam, turretCam, false);
        nectar.init(hardwareMap, turretCam, null, false);
        nectar.setMasterTurret(pollen);

        // Vision primary so Hive tipping detection can read AprilTag clusters;
        // PinpointOdometry provides seamless fallback + shoot-on-the-move velocity lead.
        setTargetHive(1);
        odometry.updateExternalPose(
                follower.pose().x(),
                follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        nectar.setOdometry(odometry);
        pollen.setOdometry(odometry);
        nectar.setOdometryPrimary(false);
        pollen.setOdometryPrimary(false);

        feeder.tryInit(hardwareMap);
        intakeMotor = hardwareMap.tryGet(DcMotor.class, "intakeMotor");
        if (intakeMotor != null) {
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            setIntakePower(0.0);
        }

        loopCache.init(hardwareMap);
        telemetry.addData("Alliance", alliance.toUpperCase());
        telemetry.addData("Turret Cam", turretCam != null ? "READY" : "MISSING (Pinpoint Fallback)");
        telemetry.addData("Ground Cam", groundCam != null
                ? "READY (" + GROUND_CAMERA_NAME + ")"
                : "NOT MOUNTED (Corral Sweep Fallback)");
        telemetry.addLine("NectarForager Auto ready.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        loopCache.refresh();
        follower.update();
        telemetry.addData("Alliance", alliance.toUpperCase());
        telemetry.addData("Ground Cam", groundCam != null ? "READY (Color Pickup)" : "SWEEP FALLBACK");
        telemetry.addData("Pose", "X: %.1f, Y: %.1f, H: %.1f deg",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addLine("Ready. Press PLAY.");
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        Constants.resetPodEncoders();
        nectar.resetTurretAtStartAngle(true);
        pollen.resetTurretAtStartAngle(true);
        odometry.resetVelocityTracking();
        odometry.updateExternalPose(
                follower.pose().x(),
                follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        setState(State.SHOOT_PRELOAD_AND_CORRAL_ONE);
    }

    @Override
    public void loop() {
        loopCache.refresh();
        follower.update();
        double poseX = follower.pose().x();
        double poseY = follower.pose().y();
        double poseHeadingDeg = Math.toDegrees(follower.pose().heading());

        PinpointOdometry.saveFieldPose(poseX, poseY, poseHeadingDeg);
        odometry.updateExternalPose(poseX, poseY, poseHeadingDeg);

        if (turretCam != null && shouldPollTurretCamera(state)) {
            turretCam.update();
        }
        // Only spend I2C bandwidth reading groundCam during active floor-pickup states
        if (groundCam != null && isPickupState(state)) {
            groundCam.update();
        }

        pollen.update(alliance);
        nectar.update(alliance);
        feeder.update(turretsReady());

        switch (state) {
            // ==================== CYCLE 1: Preload + Hive 1 Corral ====================
            case SHOOT_PRELOAD_AND_CORRAL_ONE:
                if (!follower.isBusy()) {
                    setState(State.SETTLE_PRELOAD_CORRAL);
                }
                break;

            case SETTLE_PRELOAD_CORRAL:
                if (!preloadFallTimerStarted && (!feeder.isBusy() || stateTimer.seconds() >= PRELOAD_FEED_MAX_SECONDS)) {
                    if (feeder.isBusy()) {
                        feeder.stop();
                    }
                    preloadFallTimer.reset();
                    preloadFallTimerStarted = true;
                }
                if (preloadFallTimerStarted && preloadFallTimer.seconds() >= PRELOAD_SETTLE_SECONDS) {
                    if (getRemainingMatchSeconds() < PARK_RESERVE_DIRECT_SEC) {
                        divertToPark();
                    } else {
                        setState(State.INTAKE_CHANNEL);
                    }
                }
                break;

            // ==================== CYCLE 2: Channel Pickup + Upfield Shoot ====================
            case INTAKE_CHANNEL:
                runHuskyOrSweepPickup(
                        toChannelPickup,
                        53.0, 70.0, 18.0, 44.0,
                        State.SPRINT_UPFIELD_AND_SHOOT_FORAGED);
                break;

            case SPRINT_UPFIELD_AND_SHOOT_FORAGED:
                if (!follower.isBusy()) {
                    if (!sprintArrived) {
                        sprintArrived = true;
                        sprintArrivalTimer.reset();
                    }
                    if (!feeder.isBusy() || sprintArrivalTimer.seconds() >= SHOOT_ON_MOVE_GRACE_SECONDS) {
                        if (feeder.isBusy()) {
                            feeder.stop();
                        }
                        double rem = getRemainingMatchSeconds();
                        if (rem < PARK_RESERVE_DIRECT_SEC) {
                            divertToPark();
                        } else if (rem >= CYCLE_THREE_LOADING_MIN_SEC) {
                            setState(State.DRIVE_TO_LOADING_APPROACH);
                        } else if (rem >= CYCLE_THREE_HIVE_TWO_MIN_SEC) {
                            // Skip Loading Zone when short on time; check Hive 2 directly
                            setState(State.DRIVE_TO_CHECK_HIVE_TWO);
                        } else {
                            divertToPark();
                        }
                    }
                }
                break;

            // ==================== CYCLE 3: Loading Zone + Check Hive 2 ====================
            case DRIVE_TO_LOADING_APPROACH:
                if (!follower.isBusy()) {
                    setState(State.DRIVE_TO_LOADING_INTAKE);
                }
                break;

            case DRIVE_TO_LOADING_INTAKE:
                if (!follower.isBusy()) {
                    setState(State.DWELL_LOADING_INTAKE);
                }
                break;

            case DWELL_LOADING_INTAKE:
                if (stateTimer.seconds() >= LOADING_INTAKE_SECONDS) {
                    setIntakePower(0.0);
                    if (getRemainingMatchSeconds() < CYCLE_THREE_HIVE_TWO_MIN_SEC) {
                        divertToPark();
                    } else {
                        setState(State.DRIVE_TO_CHECK_HIVE_TWO);
                    }
                }
                break;

            case DRIVE_TO_CHECK_HIVE_TWO:
                if (!follower.isBusy()) {
                    setState(State.CHECK_HIVE_TWO_TIPPING);
                }
                break;

            case CHECK_HIVE_TWO_TIPPING:
                if (getRemainingMatchSeconds() < PARK_RESERVE_DIRECT_SEC) {
                    divertToPark();
                } else if (isTargetClusterVisible(2)) {
                    // Hive 2 tags visible -> upright -> shoot Loading Zone volley to tip it
                    setState(turretsReady() ? State.SHOOT_HIVE_TWO : State.AIM_HIVE_TWO);
                } else if (isHiveTipCheckTimedOut()) {
                    // Hive 2 already tipped -> immediately sweep spilled balls
                    if (getRemainingMatchSeconds() < CYCLE_FOUR_DOWNFIELD_MIN_SEC) {
                        divertToPark();
                    } else {
                        setState(State.DRIVE_TO_CORRAL_HIVE_TWO);
                    }
                }
                break;

            case AIM_HIVE_TWO:
                if (getRemainingMatchSeconds() < PARK_DEADLINE_SECONDS) {
                    divertToPark();
                } else if (turretsReady() || stateTimer.seconds() >= AIM_MAX_SECONDS) {
                    setState(State.SHOOT_HIVE_TWO);
                }
                break;

            case SHOOT_HIVE_TWO:
                if (getRemainingMatchSeconds() < PARK_DEADLINE_SECONDS) {
                    divertToPark();
                } else if (!feeder.isBusy()) {
                    if (getRemainingMatchSeconds() < CYCLE_FOUR_DOWNFIELD_MIN_SEC) {
                        divertToPark();
                    } else {
                        setState(State.DRIVE_TO_CORRAL_HIVE_TWO);
                    }
                }
                break;

            // ==================== CYCLE 4: Hive 2 Spill + Downfield Check Hive 1 ====================
            case DRIVE_TO_CORRAL_HIVE_TWO:
                if (!follower.isBusy()) {
                    setState(State.INTAKE_HIVE_TWO_SPILL);
                }
                break;

            case INTAKE_HIVE_TWO_SPILL:
                runHuskyOrSweepPickup(
                        toHiveTwoSpill,
                        53.0, 70.0, 90.0, 122.0,
                        State.SPRINT_DOWNFIELD_CHECK_HIVE_ONE);
                break;

            case SPRINT_DOWNFIELD_CHECK_HIVE_ONE:
                if (!follower.isBusy()) {
                    if (getRemainingMatchSeconds() < PARK_RESERVE_DIRECT_SEC) {
                        divertToPark();
                    } else {
                        setState(State.CHECK_HIVE_ONE_TIPPING);
                    }
                }
                break;

            case CHECK_HIVE_ONE_TIPPING:
                if (getRemainingMatchSeconds() < PARK_DEADLINE_SECONDS) {
                    divertToPark();
                } else if (isTargetClusterVisible(1)) {
                    setState(turretsReady() ? State.SHOOT_HIVE_ONE : State.AIM_HIVE_ONE);
                } else if (isHiveTipCheckTimedOut()) {
                    // Hive 1 already tipped -> run Cycle 5 pickup if time permits, else park
                    if (getRemainingMatchSeconds() >= CYCLE_FIVE_PICKUP_MIN_SEC) {
                        setState(State.DRIVE_TO_CORRAL_HIVE_ONE);
                    } else {
                        divertToPark();
                    }
                }
                break;

            case AIM_HIVE_ONE:
                if (getRemainingMatchSeconds() < PARK_DEADLINE_SECONDS) {
                    divertToPark();
                } else if (turretsReady() || stateTimer.seconds() >= AIM_MAX_SECONDS) {
                    setState(State.SHOOT_HIVE_ONE);
                }
                break;

            case SHOOT_HIVE_ONE:
                if (getRemainingMatchSeconds() < PARK_DEADLINE_SECONDS) {
                    divertToPark();
                } else if (!feeder.isBusy()) {
                    if (getRemainingMatchSeconds() >= CYCLE_FIVE_PICKUP_MIN_SEC) {
                        setState(State.DRIVE_TO_CORRAL_HIVE_ONE);
                    } else {
                        divertToPark();
                    }
                }
                break;

            // ==================== CYCLE 5: Hive 1 Spill + Final Shot + Park ====================
            case DRIVE_TO_CORRAL_HIVE_ONE:
                if (!follower.isBusy()) {
                    setState(State.INTAKE_HIVE_ONE_SPILL);
                }
                break;

            case INTAKE_HIVE_ONE_SPILL:
                runHuskyOrSweepPickup(
                        toHiveOneSpill,
                        53.0, 70.0, 16.0, 46.0,
                        State.DRIVE_TO_FINAL_SHOT);
                break;

            case DRIVE_TO_FINAL_SHOT:
                if (!follower.isBusy()) {
                    if (getRemainingMatchSeconds() < PARK_DEADLINE_SECONDS) {
                        divertToPark();
                    } else {
                        setState(turretsReady() ? State.SHOOT_FINAL : State.AIM_FINAL_SHOT);
                    }
                }
                break;

            case AIM_FINAL_SHOT:
                if (getRemainingMatchSeconds() < PARK_DEADLINE_SECONDS) {
                    divertToPark();
                } else if (turretsReady() || stateTimer.seconds() >= AIM_MAX_SECONDS) {
                    setState(State.SHOOT_FINAL);
                }
                break;

            case SHOOT_FINAL:
                if (getRemainingMatchSeconds() < PARK_DEADLINE_SECONDS || !feeder.isBusy()) {
                    divertToPark();
                }
                break;

            case DRIVE_TO_PARK:
                if (!follower.isBusy()) {
                    setState(State.DONE);
                }
                break;

            case DONE:
                break;
        }

        updateTelemetry(poseX, poseY, poseHeadingDeg);
    }

    @Override
    public void stop() {
        follower.stop();
        nectar.stop();
        pollen.stop();
        feeder.stop();
        setIntakePower(0.0);
    }

    // ==================== State Transitions ====================

    private void setState(State next) {
        state = next;
        stateTimer.reset();

        switch (state) {
            case SHOOT_PRELOAD_AND_CORRAL_ONE:
                setTargetHive(1);
                setFlywheels(true);
                feeder.fireShots(SHOTS_PER_VOLLEY);
                setIntakePower(INTAKE_POWER);
                follower.follow(toCorralOne);
                break;

            case SETTLE_PRELOAD_CORRAL:
                preloadFallTimerStarted = false;
                setIntakePower(INTAKE_POWER);
                break;

            case INTAKE_CHANNEL:
                startPickup(toChannelPickup);
                break;

            case SPRINT_UPFIELD_AND_SHOOT_FORAGED:
                if (getRemainingMatchSeconds() < PARK_RESERVE_DIRECT_SEC) {
                    divertToPark();
                    return;
                }
                sprintArrived = false;
                setTargetHive(2);
                setIntakePower(0.0);
                setFlywheels(true);
                feeder.fireShots(SHOTS_PER_VOLLEY);
                followDynamicLine(upfieldCorridorPose);
                break;

            case DRIVE_TO_LOADING_APPROACH:
                setFlywheels(false);
                setIntakePower(0.0);
                follower.follow(toLoadingApproach);
                break;

            case DRIVE_TO_LOADING_INTAKE:
                setIntakePower(INTAKE_POWER);
                follower.follow(toLoadingIntake);
                break;

            case DWELL_LOADING_INTAKE:
                setIntakePower(INTAKE_POWER);
                break;

            case DRIVE_TO_CHECK_HIVE_TWO:
                setTargetHive(2);
                setIntakePower(0.0);
                setFlywheels(true);
                followDynamicLine(checkHiveTwoPose);
                break;

            case CHECK_HIVE_TWO_TIPPING:
            case CHECK_HIVE_ONE_TIPPING:
                tipObservationStarted = false;
                setIntakePower(0.0);
                setFlywheels(true);
                break;

            case AIM_HIVE_TWO:
            case AIM_HIVE_ONE:
            case AIM_FINAL_SHOT:
                setIntakePower(0.0);
                setFlywheels(true);
                break;

            case SHOOT_HIVE_TWO:
            case SHOOT_HIVE_ONE:
            case SHOOT_FINAL:
                setFlywheels(true);
                feeder.fireShots(SHOTS_PER_VOLLEY);
                break;

            case DRIVE_TO_CORRAL_HIVE_TWO:
                setFlywheels(false);
                setIntakePower(INTAKE_POWER);
                follower.follow(toCorralHiveTwo);
                break;

            case INTAKE_HIVE_TWO_SPILL:
                startPickup(toHiveTwoSpill);
                break;

            case SPRINT_DOWNFIELD_CHECK_HIVE_ONE:
                if (getRemainingMatchSeconds() < CYCLE_FOUR_DOWNFIELD_MIN_SEC) {
                    divertToPark();
                    return;
                }
                setTargetHive(1);
                setIntakePower(0.0);
                setFlywheels(true);
                followDynamicLine(downfieldCheckHiveOnePose);
                break;

            case DRIVE_TO_CORRAL_HIVE_ONE:
                setFlywheels(false);
                setIntakePower(INTAKE_POWER);
                follower.follow(toCorralHiveOne);
                break;

            case INTAKE_HIVE_ONE_SPILL:
                startPickup(toHiveOneSpill);
                break;

            case DRIVE_TO_FINAL_SHOT:
                if (getRemainingMatchSeconds() < CYCLE_FIVE_SHOT_MIN_SEC) {
                    divertToPark();
                    return;
                }
                setTargetHive(1);
                setIntakePower(0.0);
                setFlywheels(true);
                followDynamicLine(finalShotPose);
                break;

            case DRIVE_TO_PARK:
                setIntakePower(0.0);
                setFlywheels(false);
                feeder.stop();
                follower.follow(buildSafeParkPath());
                break;

            case DONE:
                setIntakePower(0.0);
                setFlywheels(false);
                feeder.stop();
                follower.stop();
                break;
        }
    }

    /** Cleanly aborts active feeding/shooting and drives the safest ParkNear route. */
    private void divertToPark() {
        feeder.stop();
        setFlywheels(false);
        setIntakePower(0.0);
        setState(State.DRIVE_TO_PARK);
    }

    // ==================== HuskyLens Color Pickup + Sweep Fallback ====================

    private boolean isPickupState(State s) {
        return s == State.INTAKE_CHANNEL
                || s == State.INTAKE_HIVE_TWO_SPILL
                || s == State.INTAKE_HIVE_ONE_SPILL;
    }

    private void startPickup(Path sweepFallbackPath) {
        setFlywheels(false);
        setIntakePower(INTAKE_POWER);
        pickupMode = PickupMode.PATH_SWEEP_AND_SCAN;
        pickupSubTimer.reset();
        targetLostTimer.reset();
        ballsCollectedInPickup = 0;
        follower.follow(sweepFallbackPath);
    }

    /**
     * Runs downward groundHusky ball pickup inside a bounded corridor box, falling back
     * seamlessly to the geometric Pedro sweep path when groundHusky isn't mounted or no
     * target is visible.
     */
    private void runHuskyOrSweepPickup(Path sweepFallbackPath,
                                       double minRedX, double maxRedX,
                                       double minRedY, double maxRedY,
                                       State nextState) {
        if (getRemainingMatchSeconds() < PARK_RESERVE_DIRECT_SEC) {
            divertToPark();
            return;
        }

        // Always run intake continuously during deterministic sweeps when groundHusky is disabled/absent
        if (!USE_GROUND_HUSKY || groundCam == null) {
            setIntakePower(INTAKE_POWER);
            if (!follower.isBusy()) {
                setIntakePower(0.0);
                setState(nextState);
            }
            return;
        }

        double poseX = follower.pose().x();
        double poseY = follower.pose().y();
        boolean insideBox = isInsideRedCorridorBox(poseX, poseY, minRedX, maxRedX, minRedY, maxRedY);
        HuskyColorCamera.ColorTarget target =
                groundCam.getPrioritizedTarget(allianceNectarColorId, POLLEN_COLOR_ID);

        if (pickupMode != PickupMode.PATH_SWEEP_AND_SCAN && stateTimer.seconds() >= HUSKY_PICKUP_MAX_SECONDS) {
            setIntakePower(0.0);
            setState(nextState);
            return;
        }

        switch (pickupMode) {
            case PATH_SWEEP_AND_SCAN:
                if (target != null && insideBox && ballsCollectedInPickup < HUSKY_MAX_BALLS_PER_PICKUP) {
                    pickupMode = PickupMode.HUSKY_CHASING;
                    pickupSubTimer.reset();
                    targetLostTimer.reset();
                } else if (!follower.isBusy()) {
                    setIntakePower(0.0);
                    setState(nextState);
                }
                break;

            case HUSKY_CHASING:
                if (!insideBox) {
                    // Never drift near the Hive or cross field centerline while visual-servoing
                    setIntakePower(0.0);
                    setState(nextState);
                    return;
                }
                if (target != null) {
                    targetLostTimer.reset();
                    if (target.tyDeg <= HUSKY_INTAKE_TY_THRESHOLD || target.area >= HUSKY_INTAKE_AREA_THRESHOLD) {
                        pickupMode = PickupMode.HUSKY_SWALLOWING;
                        pickupSubTimer.reset();
                        ballsCollectedInPickup++;
                        follower.manual(HUSKY_SWALLOW_DRIVE_POWER, 0.0, 0.0);
                    } else {
                        // Pedro DrivePowers uses +forward, +strafe=LEFT, +turn=CCW; Husky txDeg>0 is RIGHT.
                        double strafe = clamp(-target.txDeg * KP_ALIGN_STRAFE, -HUSKY_MAX_CORRECTION, HUSKY_MAX_CORRECTION);
                        double turn = clamp(-target.txDeg * KP_ALIGN_TURN, -HUSKY_MAX_CORRECTION, HUSKY_MAX_CORRECTION);
                        follower.manual(HUSKY_APPROACH_SPEED, strafe, turn);
                    }
                } else if (targetLostTimer.seconds() >= HUSKY_LOST_GRACE_SECONDS) {
                    if (ballsCollectedInPickup > 0) {
                        setIntakePower(0.0);
                        setState(nextState);
                    } else {
                        // Target vanished before grab -> resume sweep toward original endpoint
                        pickupMode = PickupMode.PATH_SWEEP_AND_SCAN;
                        if (!followDynamicLine(sweepFallbackPath.endPose())) {
                            setIntakePower(0.0);
                            setState(nextState);
                        }
                    }
                } else {
                    follower.manual(HUSKY_APPROACH_SPEED * 0.5, 0.0, 0.0);
                }
                break;

            case HUSKY_SWALLOWING:
                follower.manual(HUSKY_SWALLOW_DRIVE_POWER, 0.0, 0.0);
                if (pickupSubTimer.seconds() >= HUSKY_SWALLOW_SECONDS) {
                    if (ballsCollectedInPickup >= HUSKY_MAX_BALLS_PER_PICKUP) {
                        setIntakePower(0.0);
                        setState(nextState);
                    } else {
                        pickupMode = PickupMode.PATH_SWEEP_AND_SCAN;
                        if (!followDynamicLine(sweepFallbackPath.endPose())) {
                            setIntakePower(0.0);
                            setState(nextState);
                        }
                    }
                }
                break;
        }
    }

    private boolean isInsideRedCorridorBox(double poseX, double poseY,
                                           double minRedX, double maxRedX,
                                           double minRedY, double maxRedY) {
        double canonicalX = isBlue ? (144.0 - poseX) : poseX;
        return canonicalX >= minRedX && canonicalX <= maxRedX
                && poseY >= minRedY && poseY <= maxRedY;
    }

    // ==================== Path Construction & Mirroring ====================

    private void initPosesAndPaths() {
        startPose                  = pose(55.288, 14.140, 90.0);
        corralOnePose              = pose(67.456, 21.581, 120.0);
        channelPickupEndPose       = pose(CORRIDOR_X_IN, 40.0, 90.0);
        upfieldCorridorPose        = pose(CORRIDOR_X_IN, 104.475, 90.0);
        loadingApproachPose        = pose(15.249, 97.898, 180.0);
        loadingIntakePose          = pose(LOADING_ZONE_X_IN, 97.819, 180.0);
        checkHiveTwoPose           = pose(46.751, 113.538, 270.0);
        corralHiveTwoPose          = pose(67.477, 109.649, 230.0);
        hiveTwoSpillEndPose        = pose(CORRIDOR_X_IN, 92.0, 265.0);
        downfieldCheckHiveOnePose  = pose(CORRIDOR_X_IN, 13.314, 90.0);
        corralHiveOnePose          = pose(68.759, 21.002, 120.0);
        hiveOneSpillEndPose        = pose(CORRIDOR_X_IN, 40.032, 90.0);
        finalShotPose              = pose(58.634, FINAL_SHOT_Y_IN, 90.0);
        parkNearPose               = pose(7.902, 96.217, 180.0);

        toCorralOne       = line(startPose, corralOnePose).linear(startPose, corralOnePose);
        // Short S-sweeps across spill zones (>=13.4" clear of Red HIVE X=48.6") with continuous intake
        toChannelPickup   = bezierRed(corralOnePose, channelPickupEndPose, 62.0, 27.5, 67.5, 34.0)
                .linear(corralOnePose, channelPickupEndPose);
        toLoadingApproach = line(upfieldCorridorPose, loadingApproachPose).linear(upfieldCorridorPose, loadingApproachPose);
        toLoadingIntake   = line(loadingApproachPose, loadingIntakePose).constant(loadingIntakePose);
        toCheckHiveTwo    = line(loadingIntakePose, checkHiveTwoPose).linear(loadingIntakePose, checkHiveTwoPose);
        toCorralHiveTwo   = line(checkHiveTwoPose, corralHiveTwoPose).linear(checkHiveTwoPose, corralHiveTwoPose);
        toHiveTwoSpill    = bezierRed(corralHiveTwoPose, hiveTwoSpillEndPose, 62.0, 104.0, 67.5, 98.0)
                .linear(corralHiveTwoPose, hiveTwoSpillEndPose);
        toCorralHiveOne   = line(downfieldCheckHiveOnePose, corralHiveOnePose).linear(downfieldCheckHiveOnePose, corralHiveOnePose);
        toHiveOneSpill    = bezierRed(corralHiveOnePose, hiveOneSpillEndPose, 62.0, 27.5, 67.5, 34.0)
                .linear(corralHiveOnePose, hiveOneSpillEndPose);
    }

    /** Follows a straight line from the robot's live pose to targetPose; returns false if already there. */
    private boolean followDynamicLine(Pose targetPose) {
        Pose current = currentFollowerPoseDeg();
        if (Math.hypot(targetPose.x() - current.x(), targetPose.y() - current.y()) < DYNAMIC_PATH_SKIP_DIST_IN) {
            follower.hold(targetPose);
            return false;
        }
        follower.follow(line(current, targetPose).linear(current, targetPose));
        return true;
    }

    /**
     * Builds a collision-free ParkNear path from the robot's live position:
     *   - Upfield (Y >= 70"): straight line north of the Hive to ParkNear.
     *   - Downfield (Y < 70"): curved Bezier around the Audience-side floor (CP 23.78, 9.61) to ParkNear.
     */
    private Path buildSafeParkPath() {
        Pose current = currentFollowerPoseDeg();
        if (current.y() >= UPFIELD_SAFE_PARK_Y_IN) {
            return line(current, parkNearPose).linear(current, parkNearPose);
        }
        double cpX = isBlue ? (144.0 - 23.784) : 23.784;
        double cpY = 9.605;
        return bezier(current, parkNearPose, cpX, cpY).linear(current, parkNearPose);
    }

    private Pose currentFollowerPoseDeg() {
        return poseFactory.of(
                follower.pose().x(),
                follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
    }

    private Pose pose(double redX, double redY, double redHeadingDeg) {
        double x = isBlue ? FieldConstants.mirrorX(redX) : redX;
        double h = isBlue ? FieldConstants.mirrorHeadingDeg(redHeadingDeg) : FieldConstants.normalizeDeg360(redHeadingDeg);
        return poseFactory.of(x, redY, h);
    }

    /** Builds a Bezier path using canonical Red-frame controlXY pairs, automatically mirroring X for Blue. */
    private Path bezierRed(Pose from, Pose to, double... redControlXY) {
        Vector2D[] points = new Vector2D[redControlXY.length / 2 + 2];
        points[0] = Vector2D.cartesian(from.x(), from.y());
        for (int i = 0; i < redControlXY.length / 2; i++) {
            double rx = redControlXY[2 * i];
            double ry = redControlXY[2 * i + 1];
            points[i + 1] = Vector2D.cartesian(isBlue ? FieldConstants.mirrorX(rx) : rx, ry);
        }
        points[points.length - 1] = Vector2D.cartesian(to.x(), to.y());
        return curve(points);
    }

    private static Path bezier(Pose from, Pose to, double... controlXY) {
        Vector2D[] points = new Vector2D[controlXY.length / 2 + 2];
        points[0] = Vector2D.cartesian(from.x(), from.y());
        for (int i = 0; i < controlXY.length / 2; i++) {
            points[i + 1] = Vector2D.cartesian(controlXY[2 * i], controlXY[2 * i + 1]);
        }
        points[points.length - 1] = Vector2D.cartesian(to.x(), to.y());
        return curve(points);
    }

    // ==================== Utilities & Telemetry ====================

    private double getRemainingMatchSeconds() {
        return Math.max(0.0, MATCH_DURATION_SECONDS - matchTimer.seconds());
    }

    private boolean turretsReady() {
        return pollen.readyToShoot() && (!nectar.isFlywheelOn() || nectar.isAtTargetRpm());
    }

    private void setFlywheels(boolean on) {
        nectar.setFlywheelOn(on);
        pollen.setFlywheelOn(on);
    }

    private void setTargetHive(int hiveNumber) {
        odometry.setTargetByAlliance(alliance, hiveNumber);
        nectar.setTargetHiveNumber(hiveNumber);
        pollen.setTargetHiveNumber(hiveNumber);
    }

    private boolean isTargetClusterVisible(int hiveNumber) {
        String cluster = pollen.getClusterName();
        return cluster != null && cluster.equalsIgnoreCase(FieldConstants.getHiveClusterName(alliance, hiveNumber));
    }

    private boolean isHiveTipCheckTimedOut() {
        boolean facingHive = !pollen.hasTurretEncoder() || Math.abs(pollen.getAimErrorDeg()) <= 15.0;
        if (facingHive && !tipObservationStarted) {
            tipObservationStarted = true;
            tipObservationTimer.reset();
        }
        return (tipObservationStarted && tipObservationTimer.seconds() >= HIVE_TIP_CHECK_SECONDS)
                || stateTimer.seconds() >= HIVE_TIP_CHECK_MAX_SECONDS;
    }

    private boolean shouldPollTurretCamera(State s) {
        if (isPickupState(s)) return false;
        return s != State.DRIVE_TO_LOADING_APPROACH
                && s != State.DRIVE_TO_LOADING_INTAKE
                && s != State.DWELL_LOADING_INTAKE
                && s != State.DRIVE_TO_PARK
                && s != State.DONE;
    }

    private void setIntakePower(double power) {
        if (intakeMotor != null && (Double.isNaN(lastIntakePower) || power != lastIntakePower)) {
            intakeMotor.setPower(power);
            lastIntakePower = power;
        }
    }

    private static double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }

    private void updateTelemetry(double poseX, double poseY, double poseHeadingDeg) {
        telemetry.addData("Alliance", alliance.toUpperCase());
        telemetry.addData("Time Left", "%.1f s", getRemainingMatchSeconds());
        telemetry.addData("State", isPickupState(state) ? state + " [" + pickupMode + "]" : state);
        telemetry.addData("Pose", "X: %.1f, Y: %.1f, H: %.1f deg", poseX, poseY, poseHeadingDeg);
        telemetry.addData("Ground Cam", groundCam != null && USE_GROUND_HUSKY
                ? (isPickupState(state) ? "ACTIVE (Picked:" + ballsCollectedInPickup + ")" : "STANDBY")
                : "CONT INTAKE SWEEP");
        telemetry.addData("Hive Cluster", pollen.getClusterName() == null ? "NONE" : pollen.getClusterName());
        telemetry.addData("Ready (N/P)", "%s / %s | Feeder: %s",
                nectar.readyToShoot(), pollen.readyToShoot(), feeder.getFeedState());
        telemetry.update();
    }
}
