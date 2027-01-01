package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.SwerveCode.TwoZoneSwerveDrive;
import org.firstinspires.ftc.teamcode.localization.FieldConstants;
import org.firstinspires.ftc.teamcode.localization.LoopCacheHelper;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;
import org.firstinspires.ftc.teamcode.localization.TagCamera;
import org.firstinspires.ftc.teamcode.TurretCode.Turret;
import org.firstinspires.ftc.teamcode.TurretCode.TurretAutoLogic;

import static com.pedropathing.api.Paths.line;

/**
 * Shared simple, high-reliability autonomous for RedSimpleAuto and BlueSimpleAuto.
 *
 * <p>Strategy:
 * <ol>
 *   <li>Step cleanly off the bottom wall to Preload Shot Pose facing Hive 1 and fire 4 preloads
 *       with the Pollen turret only (Nectar stays OFF on preloads).</li>
 *   <li>Optionally (toggleable via {@link #DEFAULT_GARDEN_ENABLED} or <b>X</b> during INIT)
 *       sweep the Alliance Garden along the bottom wall, step to Garden Shot Pose, and fire.</li>
 *   <li>Route around Hive 1/2 to the <b>near side</b> of the Park Zone, pull barely inside
 *       ({@code Y = 94"}), turn 90 degrees to alliance-station forward ({@code 0° Red / 180° Blue}),
 *       and align all 4 swerve pods straight forward for TeleOp.</li>
 * </ol>
 *
 * <p>Every state enforces strict timeouts and a hard {@link #PARK_DEADLINE_SECONDS} remaining clock
 * cutoff so the park sequence is always reached regardless of obstacles or flywheel recovery.
 */
public abstract class SimpleAutoBase extends OpMode {

    // ==================== Tunable Strategy & Safety Constants ====================
    protected static final String TURRET_CAMERA_NAME = "turretHusky";

    /** Set true to enable Garden intake by default; can also be toggled with X in init_loop(). */
    public static boolean DEFAULT_GARDEN_ENABLED = false;

    /** Nectar target shooter angle (deg, + = right). 90 = straight out right side. */
    public static double NECTAR_SHOT_TRIM_DEG = 90.0;

    public static double MATCH_DURATION_SECONDS         = 30.0;
    public static double PARK_DEADLINE_SECONDS          = 8.0;  // Hard cutoff: abort everything and sprint to Park
    public static double GARDEN_MIN_REMAINING_SECONDS   = 15.0; // Need >=15s left after preloads to attempt Garden
    public static double GARDEN_SHOT_MIN_REMAINING_SEC  = 10.5; // Need >=10.5s left after Garden pickup to shoot before parking

    public static double DRIVE_SEGMENT_TIMEOUT_SECONDS  = 3.5;
    public static double AIM_MAX_SECONDS                = 1.75;
    public static double SHOOT_MAX_SECONDS              = 4.80;
    public static double PRELOAD_SHOOT_SECONDS          = 4.80; // Full continuous index & shoot duration for preloads
    public static double GARDEN_SHOOT_SECONDS           = 4.00; // Full continuous index & shoot duration for Garden
    public static double PRELOAD_RPM_WAIT_FALLBACK_SEC  = 0.80; // Max wait in SHOOT before allowing >=70% RPM continuous feed
    public static double GARDEN_DWELL_SECONDS           = 0.75;
    public static int    SHOTS_PER_VOLLEY               = 4;
    public static double INTAKE_POWER                   = 0.70;

    // ==================== Tunable Field Coordinates (Red-frame; Blue mirrors automatically) ====================
    public static double START_X_IN                     = 55.3;
    public static double START_Y_IN                     = 8.4;
    public static double START_HEADING_DEG              = 90.0;

    public static double WALL_CLEAR_Y_IN                = 13.8;
    public static double POLLEN_DEPLOY_CLEAR_DY_IN      = 4.0;
    public static double WALL_CLEAR_TIMEOUT_SECONDS     = 1.5;

    public static double PRELOAD_SHOT_Y_IN              = 13.8;

    public static double GARDEN_APPROACH_X_IN           = 28.0;
    public static double GARDEN_APPROACH_Y_IN           = 15.0;
    public static double GARDEN_INTAKE_X_IN             = 14.0;
    public static double GARDEN_INTAKE_Y_IN             = 14.0;
    public static double GARDEN_INTAKE_HEADING_DEG      = 180.0;

    public static double GARDEN_SHOT_X_IN               = 20.0;
    public static double GARDEN_SHOT_Y_IN               = 16.0;

    // Far-lane Flower bypass (X = 27" passes >=18" clear of Alliance Flower at X=8.5, Y=47 AND Hives at X=45),
    // then stages at X = 13.5" (4.5" wall margin so sideways deceleration never slaps the perimeter wall).
    public static double PARK_WALL_CLEAR_X_IN           = 26.5;
    public static double PARK_WALL_CLEAR_Y_IN           = 18.0;
    public static double PARK_FLOWER_BYPASS_X_IN        = 27.0;
    public static double PARK_FLOWER_BYPASS_Y_IN        = 62.0;

    // Wall-safe Park staging point right past the Flower (4.5" bumper clearance from X=0/144 wall),
    // short pull into near edge of Tile A5, then 90-deg turn to driver forward (0 deg Red / 180 deg Blue) + straight pods.
    public static double PARK_NEAR_X_IN                 = 13.5;
    public static double PARK_NEAR_Y_IN                 = 78.0;
    public static double PARK_FAR_X_IN                  = 13.5;
    public static double PARK_FAR_Y_IN                  = 94.0;
    public static double PARK_HEADING_DEG               = 90.0;
    public static double PARK_END_HEADING_DEG           = 0.0;  // Red turns CW 90->0 (+X); Blue mirrors to 180 (-X)
    public static double PARK_ALIGN_RESERVE_SECONDS     = 0.8;
    public static double PARK_TURN_RESERVE_SECONDS      = 1.8;
    public static double PARK_TURN_MIN_REMAINING_SEC    = 1.2;
    public static double PARK_TURN_TIMEOUT_SEC          = 1.6;
    public static double PARK_TURN_TOLERANCE_DEG        = 3.0;
    public static double PARK_TURN_SETTLE_SEC           = 0.10;

    private static final double FLOWER_BYPASS_MIN_CLEAR_Y_IN = 30.0;
    private static final double DYNAMIC_SKIP_DIST_IN         = 1.5;
    private static final double DYNAMIC_SKIP_HEADING_DEG     = 5.0;

    protected enum State {
        DRIVE_OFF_WALL,
        DRIVE_TO_PRELOAD_SHOT,
        AIM_PRELOAD,
        SHOOT_PRELOAD,

        DRIVE_TO_GARDEN_APPROACH,
        DRIVE_TO_GARDEN_INTAKE,
        DWELL_GARDEN_INTAKE,
        DRIVE_TO_GARDEN_SHOT,
        AIM_GARDEN,
        SHOOT_GARDEN,

        DRIVE_TO_PARK_WALL_CLEAR,
        DRIVE_TO_PARK_FLOWER_BYPASS,
        DRIVE_TO_PARK_NEAR,
        DRIVE_TO_PARK_FAR,
        TURN_AT_PARK,
        DONE
    }

    private final String alliance;
    private final boolean isBlue;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Pose startPose;
    private Pose wallClearPose;
    private Pose preloadShotPose;
    private Pose gardenApproachPose;
    private Pose gardenIntakePose;
    private Pose gardenShotPose;
    private Pose parkWallClearPose;
    private Pose parkFlowerBypassPose;
    private Pose parkNearPose;
    private Pose parkFarPose;
    private Pose parkTurnEndPose;

    private Follower follower;
    private TagCamera turretCam;
    private final PinpointOdometry odometry = PinpointOdometry.forExternalPose();
    private final Turret nectar = Turret.stationaryNectar();
    private final Turret pollen = Turret.pollen();
    private final TurretAutoLogic feeder = new TurretAutoLogic();
    private final LoopCacheHelper loopCache = new LoopCacheHelper();
    private DcMotor intakeMotor;
    private double lastIntakePower = Double.NaN;

    private boolean gardenEnabled = DEFAULT_GARDEN_ENABLED;
    private boolean lastInitX = false;
    private boolean doneMotorsBraked = false;

    private State state = State.DRIVE_OFF_WALL;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime turnSettleTimer = new ElapsedTime();

    protected SimpleAutoBase(String alliance) {
        this.alliance = alliance.toLowerCase();
        this.isBlue = FieldConstants.isBlue(this.alliance);
    }

    @Override
    public void init() {
        initPoses();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        Turret.clearSavedTurretZeros();
        TwoZoneSwerveDrive.clearSavedPodZeros();
        turretCam = TagCamera.tryInit(hardwareMap, TURRET_CAMERA_NAME);

        pollen.init(hardwareMap, turretCam, turretCam, false);
        nectar.init(hardwareMap, turretCam, null, false);
        nectar.setMasterTurret(pollen);
        nectar.setStationaryTargetAngleDeg(NECTAR_SHOT_TRIM_DEG);

        if (isBlue) {
            // Blue side is 180-deg rotated from Red around field center (72, 72).
            odometry.setTarget(
                    FieldConstants.mirrorX(FieldConstants.RED_HIVE_1_X),
                    FieldConstants.FIELD_SIZE_IN - FieldConstants.RED_HIVE_1_Y);
        } else {
            odometry.setTargetByAlliance(alliance, 1);
        }
        nectar.setTargetHiveNumber(1);
        pollen.setTargetHiveNumber(1);
        odometry.updateExternalPose(
                follower.pose().x(),
                follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        nectar.setOdometry(odometry);
        pollen.setOdometry(odometry);
        nectar.setOdometryPrimary(true);
        pollen.setOdometryPrimary(true);

        feeder.tryInit(hardwareMap);
        intakeMotor = hardwareMap.tryGet(DcMotor.class, "intakeMotor");
        if (intakeMotor != null) {
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            setIntakePower(0.0);
        }

        gardenEnabled = DEFAULT_GARDEN_ENABLED;
        lastInitX = gamepad1.x;

        loopCache.init(hardwareMap);
        telemetry.addData("Simple Auto", alliance.toUpperCase());
        telemetry.addData("Pod Zeros", "Saved on PLAY -> Auto-restored in TeleOp");
        telemetry.addData("Garden Intake (Press X)", gardenEnabled ? "ON" : "OFF (Preloads + Park)");
        telemetry.addLine("Ready. Press PLAY.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        loopCache.refresh();
        follower.update();

        boolean xPressed = gamepad1.x && !lastInitX;
        lastInitX = gamepad1.x;
        if (xPressed) {
            gardenEnabled = !gardenEnabled;
        }

        telemetry.addData("Alliance", alliance.toUpperCase());
        telemetry.addData("Garden Intake (Tap X)", gardenEnabled
                ? "ON (Preloads -> Garden -> Park)"
                : "OFF (Preloads -> Park Only)");
        telemetry.addData("Start Pose", "X: %.1f, Y: %.1f, H: %.1f deg",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addLine("Press PLAY when ready.");
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        doneMotorsBraked = false;
        Constants.resetPodEncoders();
        nectar.resetTurretAtStartAngle(true);
        pollen.resetTurretAtStartAngle(true);
        pollen.setReturnToCenter(false);
        pollen.setPanHoldAtStart(true); // wait until robot moves clear off the wall before swinging Pollen
        nectar.setStationaryTargetAngleDeg(NECTAR_SHOT_TRIM_DEG);
        odometry.resetVelocityTracking();
        odometry.updateExternalPose(
                follower.pose().x(),
                follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        setState(State.DRIVE_OFF_WALL);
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

        if (turretCam != null && !odometry.isPoseValid()) {
            turretCam.update();
        }

        // Release Pollen's start tuck once the robot has moved clear off the start wall
        // (or immediately upon advancing past DRIVE_OFF_WALL), so turret never swings into the wall.
        double progressY = isBlue ? (FieldConstants.FIELD_SIZE_IN - poseY) : poseY;
        boolean clearOfWall = (progressY >= START_Y_IN + POLLEN_DEPLOY_CLEAR_DY_IN)
                || (state != State.DRIVE_OFF_WALL);
        if (clearOfWall && pollen.isPanHeldAtStart()) {
            pollen.setPanHoldAtStart(false);
        }

        pollen.update(alliance);
        nectar.update(alliance);
        feeder.update(shouldFeedNow());

        // Hard match-clock guarantee before park phases
        if (!isParkState(state) && getRemainingMatchSeconds() <= PARK_DEADLINE_SECONDS) {
            divertToPark();
        }

        switch (state) {
            case DRIVE_OFF_WALL:
                if (!follower.isBusy() || stateTimer.seconds() >= WALL_CLEAR_TIMEOUT_SECONDS) {
                    setState(State.DRIVE_TO_PRELOAD_SHOT);
                }
                break;

            case DRIVE_TO_PRELOAD_SHOT:
                if (!follower.isBusy() || stateTimer.seconds() >= DRIVE_SEGMENT_TIMEOUT_SECONDS) {
                    setState(turretsReady() ? State.SHOOT_PRELOAD : State.AIM_PRELOAD);
                }
                break;

            case AIM_PRELOAD:
                if (turretsReady() || stateTimer.seconds() >= AIM_MAX_SECONDS) {
                    setState(State.SHOOT_PRELOAD);
                }
                break;

            case SHOOT_PRELOAD:
                if (stateTimer.seconds() >= PRELOAD_SHOOT_SECONDS) {
                    feeder.stop();
                    if (gardenEnabled && getRemainingMatchSeconds() >= GARDEN_MIN_REMAINING_SECONDS) {
                        setState(State.DRIVE_TO_GARDEN_APPROACH);
                    } else {
                        divertToPark();
                    }
                }
                break;

            case DRIVE_TO_GARDEN_APPROACH:
                if (!follower.isBusy() || stateTimer.seconds() >= DRIVE_SEGMENT_TIMEOUT_SECONDS) {
                    setState(State.DRIVE_TO_GARDEN_INTAKE);
                }
                break;

            case DRIVE_TO_GARDEN_INTAKE:
                if (!follower.isBusy() || stateTimer.seconds() >= DRIVE_SEGMENT_TIMEOUT_SECONDS) {
                    setState(State.DWELL_GARDEN_INTAKE);
                }
                break;

            case DWELL_GARDEN_INTAKE:
                if (stateTimer.seconds() >= GARDEN_DWELL_SECONDS) {
                    setIntakePower(0.0);
                    if (getRemainingMatchSeconds() >= GARDEN_SHOT_MIN_REMAINING_SEC) {
                        setState(State.DRIVE_TO_GARDEN_SHOT);
                    } else {
                        divertToPark();
                    }
                }
                break;

            case DRIVE_TO_GARDEN_SHOT:
                if (!follower.isBusy() || stateTimer.seconds() >= DRIVE_SEGMENT_TIMEOUT_SECONDS) {
                    setState(turretsReady() ? State.SHOOT_GARDEN : State.AIM_GARDEN);
                }
                break;

            case AIM_GARDEN:
                if (turretsReady() || stateTimer.seconds() >= AIM_MAX_SECONDS) {
                    setState(State.SHOOT_GARDEN);
                }
                break;

            case SHOOT_GARDEN:
                if (stateTimer.seconds() >= GARDEN_SHOOT_SECONDS) {
                    feeder.stop();
                    divertToPark();
                }
                break;

            case DRIVE_TO_PARK_WALL_CLEAR:
                if (!follower.isBusy() || stateTimer.seconds() >= DRIVE_SEGMENT_TIMEOUT_SECONDS) {
                    setState(State.DRIVE_TO_PARK_FLOWER_BYPASS);
                }
                break;

            case DRIVE_TO_PARK_FLOWER_BYPASS:
                if (!follower.isBusy() || stateTimer.seconds() >= DRIVE_SEGMENT_TIMEOUT_SECONDS) {
                    setState(State.DRIVE_TO_PARK_NEAR);
                }
                break;

            case DRIVE_TO_PARK_NEAR:
                if (!follower.isBusy() || stateTimer.seconds() >= 2.5) {
                    setState(State.DRIVE_TO_PARK_FAR);
                }
                break;

            case DRIVE_TO_PARK_FAR:
                // Reach near edge of Park Zone, then turn 90 deg toward alliance-station forward
                double minCommitY = Math.max(PARK_NEAR_Y_IN + 8.0, PARK_FAR_Y_IN - 4.0);
                if (!follower.isBusy() || stateTimer.seconds() >= DRIVE_SEGMENT_TIMEOUT_SECONDS) {
                    if (getRemainingMatchSeconds() >= PARK_TURN_MIN_REMAINING_SEC) {
                        setState(State.TURN_AT_PARK);
                    } else {
                        setState(State.DONE);
                    }
                } else if (progressY >= minCommitY && getRemainingMatchSeconds() <= PARK_TURN_RESERVE_SECONDS) {
                    setState(State.TURN_AT_PARK);
                }
                break;

            case TURN_AT_PARK:
                double targetEndHeadingDeg = Math.toDegrees(parkTurnEndPose.heading());
                double turnErrDeg = Math.abs(FieldConstants.normalizeDeg180(poseHeadingDeg - targetEndHeadingDeg));
                if (turnErrDeg > PARK_TURN_TOLERANCE_DEG) {
                    turnSettleTimer.reset();
                }
                if ((turnErrDeg <= PARK_TURN_TOLERANCE_DEG && turnSettleTimer.seconds() >= PARK_TURN_SETTLE_SEC)
                        || stateTimer.seconds() >= PARK_TURN_TIMEOUT_SEC
                        || getRemainingMatchSeconds() <= PARK_ALIGN_RESERVE_SECONDS) {
                    setState(State.DONE);
                }
                break;

            case DONE:
                Constants.alignPodsStraight();
                if (!doneMotorsBraked && Constants.arePodsAlignedStraight()) {
                    Constants.setPodsToBrake();
                    doneMotorsBraked = true;
                }
                break;
        }

        telemetry.addData("Simple Auto", "%s | Garden:%s", alliance.toUpperCase(), gardenEnabled ? "ON" : "OFF");
        telemetry.addData("Time Left", "%.1f s", getRemainingMatchSeconds());
        telemetry.addData("State", state);
        telemetry.addData("Pose", "X: %.1f, Y: %.1f, H: %.1f deg | Busy:%s Mode:%s",
                poseX, poseY, poseHeadingDeg, follower.isBusy(), follower.mode());
        telemetry.addData("Pollen Pan", "%.1f°->%.1f° [%s Srv:%+.2f]",
                pollen.getTurretDeg(), pollen.getTargetTurretDeg(),
                pollen.getTurretPanState(), pollen.getTurretPanPower());
        telemetry.addData("Ready (N/P)", "%s / %s | Err: N %+.1f° P %+.1f°",
                nectar.readyToShoot(), pollen.readyToShoot(),
                nectar.getAimErrorDeg(), pollen.getAimErrorDeg());
        telemetry.addData("Pollen Shot", "Dist:%.1f\" | RPM:%.0f/%.0f | Hood:%.1f°",
                pollen.getDistanceIn(), pollen.getCurrentRpm(), pollen.getTargetRpm(), pollen.getTargetHoodDeg());
        telemetry.update();
    }

    @Override
    public void stop() {
        follower.stop();
        nectar.stop();
        pollen.stop();
        feeder.stop();
        setIntakePower(0.0);
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();

        switch (state) {
            case DRIVE_OFF_WALL:
                setIntakePower(0.0);
                setFlywheels(false, true);
                followDynamicLine(wallClearPose);
                break;

            case DRIVE_TO_PRELOAD_SHOT:
                setIntakePower(0.0);
                setFlywheels(false, true);
                followDynamicLine(preloadShotPose);
                break;

            case AIM_PRELOAD:
                setIntakePower(0.0);
                setFlywheels(false, true);
                break;

            case SHOOT_PRELOAD:
                setIntakePower(0.0);
                setFlywheels(false, true);
                feeder.setContinuousFeed(true);
                break;

            case DRIVE_TO_GARDEN_APPROACH:
                setFlywheels(false, false);
                setIntakePower(INTAKE_POWER);
                followDynamicLine(gardenApproachPose);
                break;

            case DRIVE_TO_GARDEN_INTAKE:
                setFlywheels(false, false);
                setIntakePower(INTAKE_POWER);
                followDynamicLine(gardenIntakePose);
                break;

            case DWELL_GARDEN_INTAKE:
                setFlywheels(false, false);
                setIntakePower(INTAKE_POWER);
                break;

            case DRIVE_TO_GARDEN_SHOT:
                setIntakePower(0.0);
                setFlywheels(true, true);
                followDynamicLine(gardenShotPose);
                break;

            case AIM_GARDEN:
                setIntakePower(0.0);
                setFlywheels(true, true);
                break;

            case SHOOT_GARDEN:
                setIntakePower(0.0);
                setFlywheels(true, true);
                feeder.setContinuousFeed(true);
                break;

            case DRIVE_TO_PARK_WALL_CLEAR:
                setIntakePower(0.0);
                setFlywheels(false, false);
                feeder.stop();
                followDynamicLine(parkWallClearPose);
                break;

            case DRIVE_TO_PARK_FLOWER_BYPASS:
                setIntakePower(0.0);
                setFlywheels(false, false);
                feeder.stop();
                followDynamicLine(parkFlowerBypassPose);
                break;

            case DRIVE_TO_PARK_NEAR:
                setIntakePower(0.0);
                setFlywheels(false, false);
                feeder.stop();
                followDynamicLine(parkNearPose);
                break;

            case DRIVE_TO_PARK_FAR:
                setIntakePower(0.0);
                setFlywheels(false, false);
                feeder.stop();
                followDynamicLine(parkFarPose);
                break;

            case TURN_AT_PARK:
                setIntakePower(0.0);
                setFlywheels(false, false);
                feeder.stop();
                turnSettleTimer.reset();
                Constants.releasePodAlignOverride();
                follower.hold(parkTurnEndPose);
                break;

            case DONE:
                doneMotorsBraked = false;
                setIntakePower(0.0);
                setFlywheels(false, false);
                feeder.stop();
                follower.stop();
                Constants.prepareAlignPodsStraight();
                Constants.alignPodsStraight();
                break;
        }
    }

    private void divertToPark() {
        feeder.stop();
        setFlywheels(false, false);
        setIntakePower(0.0);
        pollen.setReturnToCenter(true); // unwind Pollen back to 0 deg while parking so TeleOp starts centered
        double y = isBlue ? (FieldConstants.FIELD_SIZE_IN - follower.pose().y()) : follower.pose().y();
        if (y < FLOWER_BYPASS_MIN_CLEAR_Y_IN) {
            setState(State.DRIVE_TO_PARK_WALL_CLEAR);
        } else if (y < PARK_FLOWER_BYPASS_Y_IN) {
            setState(State.DRIVE_TO_PARK_FLOWER_BYPASS);
        } else {
            setState(State.DRIVE_TO_PARK_NEAR);
        }
    }

    private boolean isParkState(State s) {
        return s == State.DRIVE_TO_PARK_WALL_CLEAR
                || s == State.DRIVE_TO_PARK_FLOWER_BYPASS
                || s == State.DRIVE_TO_PARK_NEAR
                || s == State.DRIVE_TO_PARK_FAR
                || s == State.TURN_AT_PARK
                || s == State.DONE;
    }

    private void initPoses() {
        startPose            = createStartPose(alliance, poseFactory);
        wallClearPose        = createWallClearPose(alliance, poseFactory);
        preloadShotPose      = createPreloadShotPose(alliance, nectar.mountForwardIn, nectar.mountRightIn, poseFactory);
        gardenApproachPose   = pose(GARDEN_APPROACH_X_IN, GARDEN_APPROACH_Y_IN, GARDEN_INTAKE_HEADING_DEG);
        gardenIntakePose     = pose(GARDEN_INTAKE_X_IN, GARDEN_INTAKE_Y_IN, GARDEN_INTAKE_HEADING_DEG);
        gardenShotPose       = createGardenShotPose(alliance, nectar.mountForwardIn, nectar.mountRightIn, poseFactory);
        parkWallClearPose    = pose(PARK_WALL_CLEAR_X_IN, PARK_WALL_CLEAR_Y_IN, PARK_HEADING_DEG);
        parkFlowerBypassPose = pose(PARK_FLOWER_BYPASS_X_IN, PARK_FLOWER_BYPASS_Y_IN, PARK_HEADING_DEG);
        parkNearPose         = createParkNearPose(alliance, poseFactory);
        parkFarPose          = createParkFarPose(alliance, poseFactory);
        parkTurnEndPose      = createParkTurnEndPose(alliance, poseFactory);
    }

    private void followDynamicLine(Pose targetPose) {
        Constants.releasePodAlignOverride();
        Pose current = poseFactory.of(
                follower.pose().x(),
                follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        double dist = Math.hypot(targetPose.x() - current.x(), targetPose.y() - current.y());
        double dHeading = Math.abs(FieldConstants.normalizeDeg180(
                Math.toDegrees(targetPose.heading()) - Math.toDegrees(current.heading())));
        if (dist < DYNAMIC_SKIP_DIST_IN && dHeading < DYNAMIC_SKIP_HEADING_DEG) {
            follower.hold(targetPose);
            return;
        }
        follower.follow(line(current, targetPose).linear(current, targetPose));
    }

    private Pose pose(double redX, double redY, double redHeadingDeg) {
        return createAlliancePose(alliance, redX, redY, redHeadingDeg, poseFactory);
    }

    private boolean shouldFeedNow() {
        if (state == State.SHOOT_PRELOAD) {
            if (pollen.readyToShoot() || pollen.isAtTargetRpm()) {
                return true;
            }
            return stateTimer.seconds() >= PRELOAD_RPM_WAIT_FALLBACK_SEC
                    && (pollen.getCurrentRpm() >= pollen.getTargetRpm() * 0.70 || stateTimer.seconds() >= 1.5);
        }
        if (state == State.SHOOT_GARDEN) {
            if (turretsReady()) {
                return true;
            }
            return stateTimer.seconds() >= PRELOAD_RPM_WAIT_FALLBACK_SEC
                    && pollen.getCurrentRpm() >= pollen.getTargetRpm() * 0.70
                    && nectar.getCurrentRpm() >= nectar.getTargetRpm() * 0.70;
        }
        return turretsReady();
    }

    private boolean isPreloadState() {
        return state == State.DRIVE_OFF_WALL
                || state == State.DRIVE_TO_PRELOAD_SHOT
                || state == State.AIM_PRELOAD
                || state == State.SHOOT_PRELOAD;
    }

    private boolean turretsReady() {
        return areTurretsReady(isPreloadState(), nectar, pollen);
    }

    public static boolean areTurretsReady(boolean preloadOnly, Turret nectarTurret, Turret pollenTurret) {
        if (preloadOnly) {
            return pollenTurret.readyToShoot();
        }
        return pollenTurret.readyToShoot() && nectarTurret.readyToShoot();
    }

    private void setFlywheels(boolean nectarOn, boolean pollenOn) {
        nectar.setFlywheelOn(nectarOn);
        pollen.setFlywheelOn(pollenOn);
    }

    private double getRemainingMatchSeconds() {
        return Math.max(0.0, MATCH_DURATION_SECONDS - matchTimer.seconds());
    }

    private void setIntakePower(double power) {
        if (intakeMotor != null && (Double.isNaN(lastIntakePower) || power != lastIntakePower)) {
            intakeMotor.setPower(power);
            lastIntakePower = power;
        }
    }

    // ==================== Static Geometry Helpers (Testable on JVM) ====================

    public static Pose createAlliancePose(String alliance, double redX, double redY,
                                          double redHeadingDeg, PoseFactory pf) {
        if (FieldConstants.isBlue(alliance)) {
            double x = FieldConstants.mirrorX(redX);
            double y = FieldConstants.FIELD_SIZE_IN - redY;
            double h = FieldConstants.normalizeDeg360(redHeadingDeg + 180.0);
            return pf.of(x, y, h);
        }
        return pf.of(redX, redY, FieldConstants.normalizeDeg360(redHeadingDeg));
    }

    public static Pose createStartPose(String alliance, PoseFactory pf) {
        return createAlliancePose(alliance, START_X_IN, START_Y_IN, START_HEADING_DEG, pf);
    }

    public static Pose createWallClearPose(String alliance, PoseFactory pf) {
        return createAlliancePose(alliance, START_X_IN, WALL_CLEAR_Y_IN, START_HEADING_DEG, pf);
    }

    public static Pose createPreloadShotPose(String alliance, double mountFwdIn, double mountRightIn, PoseFactory pf) {
        // Line up directly in front of Hive 1 (0 deg Pollen turret) for straight-on preloads.
        if (FieldConstants.isBlue(alliance)) {
            return createAlliancePose(alliance, FieldConstants.RED_HIVE_1_X, PRELOAD_SHOT_Y_IN, START_HEADING_DEG, pf);
        }
        double hiveX = FieldConstants.getHiveX(alliance, 1);
        return pf.of(hiveX, PRELOAD_SHOT_Y_IN, FieldConstants.normalizeDeg360(START_HEADING_DEG));
    }

    public static Pose createGardenShotPose(String alliance, double mountFwdIn, double mountRightIn, PoseFactory pf) {
        return createShotPose(alliance, GARDEN_SHOT_X_IN, GARDEN_SHOT_Y_IN, mountFwdIn, mountRightIn, pf);
    }

    public static Pose createParkNearPose(String alliance, PoseFactory pf) {
        return createAlliancePose(alliance, PARK_NEAR_X_IN, PARK_NEAR_Y_IN, PARK_HEADING_DEG, pf);
    }

    public static Pose createParkFarPose(String alliance, PoseFactory pf) {
        return createAlliancePose(alliance, PARK_FAR_X_IN, PARK_FAR_Y_IN, PARK_HEADING_DEG, pf);
    }

    public static Pose createParkTurnEndPose(String alliance, PoseFactory pf) {
        double endHeadingDeg = FieldConstants.isBlue(alliance) ? PARK_HEADING_DEG : PARK_END_HEADING_DEG;
        return createAlliancePose(alliance, PARK_FAR_X_IN, PARK_FAR_Y_IN, endHeadingDeg, pf);
    }

    /**
     * Solves exact chassis heading (compensating for Nectar's mounted offset) so Nectar's
     * stationary barrel points at Hive 1 on either Red or Blue alliance.
     */
    public static double computeChassisHeadingForShooter(double robotX, double robotY,
                                                         double targetX, double targetY,
                                                         double mountFwdIn, double mountRightIn,
                                                         double turretTargetDeg) {
        double headingDeg = Math.toDegrees(Math.atan2(targetY - robotY, targetX - robotX)) + turretTargetDeg;
        for (int i = 0; i < 6; i++) {
            double rad = Math.toRadians(headingDeg);
            double cos = Math.cos(rad);
            double sin = Math.sin(rad);
            double sx = robotX + mountFwdIn * cos + mountRightIn * sin;
            double sy = robotY + mountFwdIn * sin - mountRightIn * cos;
            headingDeg = Math.toDegrees(Math.atan2(targetY - sy, targetX - sx)) + turretTargetDeg;
        }
        return FieldConstants.normalizeDeg360(headingDeg);
    }

    private static Pose createShotPose(String alliance, double redX, double redY,
                                       double mountFwdIn, double mountRightIn, PoseFactory pf) {
        boolean blue = FieldConstants.isBlue(alliance);
        double x = blue ? FieldConstants.mirrorX(redX) : redX;
        double y = blue ? (FieldConstants.FIELD_SIZE_IN - redY) : redY;
        double targetX = blue
                ? FieldConstants.mirrorX(FieldConstants.RED_HIVE_1_X)
                : FieldConstants.getHiveX(alliance, 1);
        double targetY = blue
                ? (FieldConstants.FIELD_SIZE_IN - FieldConstants.RED_HIVE_1_Y)
                : FieldConstants.getHiveY(alliance, 1);
        double headingDeg = computeChassisHeadingForShooter(
                x, y, targetX, targetY, mountFwdIn, mountRightIn, NECTAR_SHOT_TRIM_DEG);
        return pf.of(x, y, headingDeg);
    }
}
