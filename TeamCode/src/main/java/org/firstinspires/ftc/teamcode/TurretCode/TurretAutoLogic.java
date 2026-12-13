package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.hardware.DcMotor;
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
    private static final double INDEX_POWER = 0.5;     // index motor power while feeding a ball
    private static final double INDEX_SECONDS = 0.5;   // how long to feed one ball
    // TUNE: pause after each ball before the next one. Keep this short for faster volleys;
    // raise it if balls jam because the flywheel hasn't recovered speed yet.
    private static final double RESET_SECONDS = 0.75;

    public enum FeedState {
        IDLE,      // waiting for fireShots()
        WAIT,      // waiting for goal RPM / turret readiness
        LAUNCH,    // index motor running, feeding one ball
        RESET      // pause, then either shoot again or go idle
    }

    private DcMotor indexMotor;
    private String indexMotorName = "indexMotor";

    private FeedState feedState = FeedState.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private int shotsRemaining = 0;

    public void init(HardwareMap hwMap) {
        indexMotorName = "indexMotor";
        indexMotor = hwMap.get(DcMotor.class, indexMotorName);
        setIndexPower(0);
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
                setIndexPower(0);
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
                    startState(FeedState.RESET);
                }
                break;

            case RESET:
                if (stateTimer.seconds() > RESET_SECONDS) {
                    startState(shotsRemaining > 0 ? FeedState.WAIT : FeedState.IDLE);
                }
                break;
        }
    }

    /** Start a feeding sequence. Ignored if one is already running. */
    public void fireShots(int numberOfShots) {
        if (feedState == FeedState.IDLE && numberOfShots > 0) {
            shotsRemaining = numberOfShots;
        }
    }

    /** True while a feeding sequence is running. */
    public boolean isBusy() {
        return feedState != FeedState.IDLE;
    }

    public boolean hasMotor()          { return indexMotor != null; }
    public String getMotorName()       { return indexMotorName; }
    public FeedState getFeedState()    { return feedState; }
    public int getShotsRemaining()     { return shotsRemaining; }

    /** Stop the index motor right away (for example, when the OpMode stops). */
    public void stop() {
        shotsRemaining = 0;
        setIndexPower(0);
        startState(FeedState.IDLE);
    }

    private void setIndexPower(double power) {
        if (indexMotor != null) {
            indexMotor.setPower(power);
        }
    }

    /** Change state and restart the timer. */
    private void startState(FeedState next) {
        feedState = next;
        stateTimer.reset();
    }
}
