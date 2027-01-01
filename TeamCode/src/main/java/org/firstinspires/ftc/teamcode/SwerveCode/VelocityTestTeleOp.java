package org.firstinspires.ftc.teamcode.SwerveCode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * Velocity Test TeleOp - drives the Two-Zone swerve at 100% power and measures:
 *   - Current velocity (in/s, ft/s, Vx, Vy) from Pinpoint odometry
 *   - Max velocity reached (in/s and ft/s)
 *   - Time it took from launch to reach max velocity (plus 95%-peak ramp time to ignore
 *     late steady-state noise and estimated acceleration in in/s^2)
 *
 * GAMEPAD 1:
 *   Left Stick       Drive / strafe
 *   Right Stick X    Rotate
 *   A Button         Reset max velocity & timer for a new sprint run
 *   D-Pad            Up=100% Down=60% Left=-5% Right=+5% speed cap
 *   Back / Guide     Reset field-centric yaw
 *   Start            Re-zero pod steering encoders
 */
@Disabled
@TeleOp(name = "Velocity Test", group = "Two-Zone")
public class VelocityTestTeleOp extends OpMode {

    private static final float STICK_DEADZONE = 0.05f;
    private static final double LAUNCH_THRESHOLD_IN_PER_SEC = 1.5;
    private static final int MAX_SPRINT_SAMPLES = 2000;

    private final TwoZoneSwerveDrive swerveDrive = new TwoZoneSwerveDrive();
    private PinpointOdometry odometry;
    private final SprintTracker tracker = new SprintTracker();
    private final ElapsedTime initTimer = new ElapsedTime();
    private final ElapsedTime runTimer = new ElapsedTime();

    private boolean lastA = false;

    /** Tracks peak speed and time from launch (1.5+ in/s) to max velocity cleanly. */
    public static class SprintTracker {
        private static final class Sample {
            final double timeSec;
            final double speedInPerSec;

            Sample(double timeSec, double speedInPerSec) {
                this.timeSec = timeSec;
                this.speedInPerSec = speedInPerSec;
            }
        }

        private final List<Sample> samples = new ArrayList<>();
        private boolean started = false;
        private double startTimeSec = 0.0;
        private double latestElapsedSec = 0.0;
        private double currentVxInPerSec = 0.0;
        private double currentVyInPerSec = 0.0;
        private double currentSpeedInPerSec = 0.0;
        private double maxSpeedInPerSec = 0.0;
        private double maxVxInPerSec = 0.0;
        private double maxVyInPerSec = 0.0;
        private double timeToMaxSec = 0.0;
        private double timeTo95PctSec = 0.0;

        /** Clears recorded max speed and re-arms the launch timer for the next sprint. */
        public void reset() {
            samples.clear();
            started = false;
            startTimeSec = 0.0;
            latestElapsedSec = 0.0;
            currentVxInPerSec = 0.0;
            currentVyInPerSec = 0.0;
            currentSpeedInPerSec = 0.0;
            maxSpeedInPerSec = 0.0;
            maxVxInPerSec = 0.0;
            maxVyInPerSec = 0.0;
            timeToMaxSec = 0.0;
            timeTo95PctSec = 0.0;
        }

        /** Feeds a velocity sample at monotonic timestamp {@code nowSec}. */
        public void update(double nowSec, double vxInPerSec, double vyInPerSec) {
            if (!Double.isFinite(nowSec) || !Double.isFinite(vxInPerSec) || !Double.isFinite(vyInPerSec)) {
                return;
            }
            double speed = Math.hypot(vxInPerSec, vyInPerSec);
            currentVxInPerSec = vxInPerSec;
            currentVyInPerSec = vyInPerSec;
            currentSpeedInPerSec = speed;

            if (!started) {
                if (speed < LAUNCH_THRESHOLD_IN_PER_SEC) {
                    return;
                }
                started = true;
                startTimeSec = nowSec;
            }

            double elapsed = Math.max(0.0, nowSec - startTimeSec);
            latestElapsedSec = elapsed;
            if (samples.size() < MAX_SPRINT_SAMPLES) {
                samples.add(new Sample(elapsed, speed));
            }

            if (speed > maxSpeedInPerSec) {
                maxSpeedInPerSec = speed;
                maxVxInPerSec = vxInPerSec;
                maxVyInPerSec = vyInPerSec;
                timeToMaxSec = elapsed;
                timeTo95PctSec = findFirstTimeAtFraction(0.95);
            }
        }

        private double findFirstTimeAtFraction(double fraction) {
            double threshold = maxSpeedInPerSec * fraction;
            for (Sample s : samples) {
                if (s.speedInPerSec >= threshold) {
                    return s.timeSec;
                }
            }
            return timeToMaxSec;
        }

        public boolean hasStarted()         { return started; }
        public double getElapsedSec()       { return latestElapsedSec; }
        public double getCurrentVx()        { return currentVxInPerSec; }
        public double getCurrentVy()        { return currentVyInPerSec; }
        public double getCurrentSpeed()     { return currentSpeedInPerSec; }
        public double getMaxSpeed()         { return maxSpeedInPerSec; }
        public double getMaxVx()            { return maxVxInPerSec; }
        public double getMaxVy()            { return maxVyInPerSec; }
        public double getTimeToMaxSec()     { return timeToMaxSec; }
        public double getTimeTo95PctSec()   { return timeTo95PctSec; }

        /** Average acceleration from standstill to 95% of peak velocity (ignores flat-top cruise noise). */
        public double getEstimatedAccelInPerSecSq() {
            if (!started || timeTo95PctSec <= 0.02 || maxSpeedInPerSec <= 0.0) {
                return 0.0;
            }
            return (0.95 * maxSpeedInPerSec) / timeTo95PctSec;
        }
    }

    private static float deadzone(float val) {
        return Math.abs(val) > STICK_DEADZONE ? val : 0f;
    }

    @Override
    public void init() {
        odometry = PinpointOdometry.tryInit(hardwareMap, "pinpoint");
        swerveDrive.init(hardwareMap);
        if (odometry != null) {
            swerveDrive.setPinpoint(odometry.getDriver());
            swerveDrive.setAutoUpdatePinpoint(false);
        }
        initTimer.reset();

        telemetry.addLine("=== Velocity & Max Speed Test Ready ===");
        telemetry.addData("Pinpoint", odometry != null ? "OK" : "NOT FOUND (check Config)");
        telemetry.addLine("Starts at 100% power. Press A during PLAY to reset sprint.");
        telemetry.update();
    }

    @Override
    public void start() {
        if (odometry != null) {
            odometry.applyCustomStartPose("blue", 1, 0.0, 0.0, 0.0, initTimer.seconds());
        }
        swerveDrive.enablePwm();
        swerveDrive.resetEncoders();
        swerveDrive.resetYaw();
        swerveDrive.resetMatchSpeed(
                gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right);
        swerveDrive.setSpeedPercent(TwoZoneSwerveDrive.HIGH_SPEED_PERCENT); // full 100% speed for max-speed test

        tracker.reset();
        runTimer.reset();
        lastA = gamepad1.a;
    }

    @Override
    public void loop() {
        boolean aPressed = gamepad1.a && !lastA;
        lastA = gamepad1.a;
        if (aPressed) {
            tracker.reset();
            runTimer.reset();
        }
        if (gamepad1.back || gamepad1.guide) {
            swerveDrive.resetYaw();
        }
        if (gamepad1.start) {
            swerveDrive.resetEncoders();
        }
        swerveDrive.updateSpeedFromDpad(
                gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right);

        float strafeX = deadzone(gamepad1.left_stick_x);
        float strafeY = deadzone(-gamepad1.left_stick_y);
        float rotate  = deadzone(gamepad1.right_stick_x);
        swerveDrive.move(strafeX, strafeY, rotate);

        boolean pinpointOk = false;
        if (odometry != null) {
            odometry.update();
            pinpointOk = odometry.isPoseValid();
            if (pinpointOk) {
                tracker.update(runTimer.seconds(),
                        odometry.getHardwareVelXInPerSec(),
                        odometry.getHardwareVelYInPerSec());
            }
        }

        double curSpeed = tracker.getCurrentSpeed();
        double maxSpeed = tracker.getMaxSpeed();
        double estAccel = tracker.getEstimatedAccelInPerSecSq();

        telemetry.addLine("=== Velocity & Max Speed Test ===");
        telemetry.addData("Pinpoint", pinpointOk
                ? (tracker.hasStarted()
                        ? String.format(Locale.US, "RUNNING %.2fs (A = Reset)", tracker.getElapsedSec())
                        : "ARMED - Drive straight at full stick (A = Reset)")
                : "UNAVAILABLE");
        telemetry.addData("Current Velocity", String.format(Locale.US,
                "%.1f in/s (%.2f ft/s) | Vx:%+.1f Vy:%+.1f",
                curSpeed, curSpeed / 12.0, tracker.getCurrentVx(), tracker.getCurrentVy()));
        telemetry.addData("Max Velocity", String.format(Locale.US,
                "%.1f in/s (%.2f ft/s) | Vx:%+.1f Vy:%+.1f",
                maxSpeed, maxSpeed / 12.0, tracker.getMaxVx(), tracker.getMaxVy()));
        telemetry.addData("Time to Max Vel", String.format(Locale.US,
                "%.2f s (95%% max at %.2f s)",
                tracker.getTimeToMaxSec(), tracker.getTimeTo95PctSec()));
        telemetry.addData("Est. Accel (0-95%)", String.format(Locale.US,
                "%.1f in/s^2 (%.2f ft/s^2)", estAccel, estAccel / 12.0));
        telemetry.addData("Drive Speed Cap", "%d%% (D-Pad: Up=100%% Down=60%% Left=-5%% Right=+5%%)",
                swerveDrive.getSpeedPercent());
        telemetry.update();
    }

    @Override
    public void stop() {
        swerveDrive.stop();
    }
}
