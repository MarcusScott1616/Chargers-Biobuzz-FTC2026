package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * TurretAutoLogic - the FEEDING sequence for the turrets:
 *   wait until goal flywheel RPM (and aim in multi-turret/auto modes) is reached
 *   -> feed one ball -> pause -> repeat until out of shots.
 *
 * It does NOT aim, set the hood, or spin the flywheels. Turret.java does all of that
 * (it owns the flywheel motors). The OpMode passes readiness each loop via
 * update(turretsReady), and this class only drives the index/feeder motor.
 *
 * Hardware (names must match the Driver Station configuration):
 *   "indexMotor" (with optional fallback to "feederMotor" / "pollenFeeder")
 */
public class TurretAutoLogic {

    private static final String[] DEFAULT_MOTOR_NAMES = {"indexMotor", "feederMotor", "pollenFeeder"};
    public static final double INDEX_POWER = 1.00;     // index motor power while feeding a ball
    private static final double INDEX_SECONDS = 0.3;   // how long to feed one ball
    // TUNE: pause after each ball before the next one. Keep this short for faster volleys;
    // raise it if balls jam because the flywheel hasn't recovered speed yet.
    private static final double RESET_SECONDS = 0.2;
    public boolean indexReversed = true; // REVERSE after swapped indexer gear mesh

    public enum FeedState {
        IDLE,      // waiting for fireShots()
        WAIT,      // waiting for goal RPM / turret readiness
        LAUNCH,    // index motor running, feeding one ball
        RESET      // pause, then either shoot again or go idle
    }

    private DcMotor indexMotor;
    private String indexMotorName = "indexMotor";
    private double lastSentPower = Double.NaN;

    private FeedState feedState = FeedState.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private int shotsRemaining = 0;
    private boolean continuousFeed = false;

    public void init(HardwareMap hwMap) {
        indexMotorName = "indexMotor";
        indexMotor = hwMap.get(DcMotor.class, indexMotorName);
        configureMotor();
    }

    /**
     * Safely initializes the feeder motor using the first configured device found in
     * {@code candidateNames} (defaults to "indexMotor", "feederMotor", "pollenFeeder").
     *
     * @return true if a feeder motor was found, false if none is configured
     */
    public boolean tryInit(HardwareMap hwMap, String... candidateNames) {
        String[] names = (candidateNames != null && candidateNames.length > 0)
                ? candidateNames : DEFAULT_MOTOR_NAMES;
        indexMotor = null;
        for (String name : names) {
            DcMotor candidate = hwMap.tryGet(DcMotor.class, name);
            if (candidate != null) {
                indexMotor = candidate;
                indexMotorName = name;
                configureMotor();
                return true;
            }
        }
        indexMotorName = "NONE";
        return false;
    }

    /**
     * Call once every loop. Moves the feeding state machine along.
     * Feeding strictly waits until {@code turretsReady} is true (no premature timeout bypass).
     *
     * @param turretsReady true when flywheel goal RPM (and any required aim) is reached
     */
    public void update(boolean turretsReady) {
        if (continuousFeed) {
            if (turretsReady) {
                setIndexPower(INDEX_POWER);
                if (feedState != FeedState.LAUNCH) {
                    startState(FeedState.LAUNCH);
                }
            } else {
                setIndexPower(0);
                if (feedState != FeedState.WAIT) {
                    startState(FeedState.WAIT);
                }
            }
            return;
        }

        switch (feedState) {
            case IDLE:
                if (shotsRemaining > 0) startState(FeedState.WAIT);
                break;

            case WAIT:
                if (turretsReady) {
                    setIndexPower(INDEX_POWER);
                    startState(FeedState.LAUNCH);
                }
                break;

            case LAUNCH:
                if (stateTimer.seconds() > INDEX_SECONDS) {
                    shotsRemaining--;
                    setIndexPower(0);
                    // Only pause between shots when more balls remain; last shot finishes immediately.
                    startState(shotsRemaining > 0 ? FeedState.RESET : FeedState.IDLE);
                }
                break;

            case RESET:
                if (stateTimer.seconds() > RESET_SECONDS) {
                    startState(shotsRemaining > 0 ? FeedState.WAIT : FeedState.IDLE);
                }
                break;
        }
    }

    /**
     * Enables or disables continuous (shot-count-free) feeding for TeleOp triggers.
     * While enabled, {@link #update(boolean)} drives the indexer nonstop whenever {@code turretsReady} is true.
     */
    public void setContinuousFeed(boolean enabled) {
        if (enabled) {
            continuousFeed = true;
            return;
        }
        if (continuousFeed) {
            continuousFeed = false;
            if (shotsRemaining <= 0) {
                setIndexPower(0);
                startState(FeedState.IDLE);
            }
        }
    }

    /** True when continuous hold-to-feed mode is active. */
    public boolean isContinuousFeed() {
        return continuousFeed;
    }

    /** Start a feeding sequence. Ignored if one is already running. */
    public void fireShots(int numberOfShots) {
        if (!continuousFeed && feedState == FeedState.IDLE && numberOfShots > 0) {
            shotsRemaining = numberOfShots;
        }
    }

    /** True while a feeding sequence or continuous feed is running. */
    public boolean isBusy() {
        return continuousFeed || feedState != FeedState.IDLE;
    }

    public boolean hasMotor()          { return indexMotor != null; }
    public String getMotorName()       { return indexMotorName; }
    public FeedState getFeedState()    { return feedState; }
    public int getShotsRemaining()     { return shotsRemaining; }

    /** Stop the index motor right away (for example, when the OpMode stops). */
    public void stop() {
        continuousFeed = false;
        shotsRemaining = 0;
        setIndexPower(0);
        startState(FeedState.IDLE);
    }

    /** Cancels any active or queued volley immediately without touching OpMode stop lifecycle. */
    public void cancel() {
        stop();
    }

    /** Attach a motor directly for unit testing without HardwareMap. */
    public void attachMotorForTest(DcMotor motor, String name) {
        this.indexMotor = motor;
        this.indexMotorName = name != null ? name : "testIndex";
        configureMotor();
    }

    private void configureMotor() {
        lastSentPower = Double.NaN;
        if (indexMotor != null) {
            indexMotor.setDirection(indexReversed
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
        }
        setIndexPower(0);
    }

    private void setIndexPower(double power) {
        if (indexMotor != null && (Double.isNaN(lastSentPower) || power != lastSentPower)) {
            indexMotor.setPower(power);
            lastSentPower = power;
        }
    }

    /** Change state and restart the timer. */
    private void startState(FeedState next) {
        feedState = next;
        stateTimer.reset();
    }
}
