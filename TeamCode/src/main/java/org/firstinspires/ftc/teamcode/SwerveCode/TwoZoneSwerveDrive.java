package org.firstinspires.ftc.teamcode.SwerveCode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

/*
 * TwoZoneSwerveDrive - field-centric coaxial swerve drive using a simple
 * overshoot-proof Two-Zone Approach steering controller (no PID / no kD needed).
 *
 * Steering zones:
 *   1. Far Zone (|error| >= SLOW_ZONE_DEG): runs at steady FAST_TURN_POWER.
 *   2. Approach Zone (STEER_TOLERANCE_DEG < |error| < SLOW_ZONE_DEG):
 *      smoothly ramps down from APPROACH_POWER to CREEP_POWER so every pod
 *      enters the target at a gentle, predictable speed without overshooting.
 *   3. Settled Band (|error| <= STEER_TOLERANCE_DEG): cuts power to 0 and stays
 *      quiet until error exceeds STEER_WAKE_DEG (Schmitt-trigger deadband).
 *
 * Shares hardware config, OctoQuad encoders, and polarity flags with SwerveDriveV2.
 */
public class TwoZoneSwerveDrive {

    // ==================== Robot Dimensions ====================

    public double WheelbaseLength = 17.5; // front-to-back length (inches)
    public double WheelbaseWidth  = 16.5; // left-to-right width (inches)

    // ==================== Two-Zone Steering Settings ====================

    /** Servo power when far from target (|error| >= SLOW_ZONE_DEG). */
    public static double FAST_TURN_POWER = 0.7;

    /** Angle (degrees) from target where pods switch from fast turn into the gentle approach ramp. */
    public static double SLOW_ZONE_DEG = 25.0;

    /** Servo power right as the pod enters SLOW_ZONE_DEG. */
    public static double APPROACH_POWER = 0.22;


    /** Gentle minimum creep power right outside STEER_TOLERANCE_DEG so pods land cleanly without overshoot. */
    public static double CREEP_POWER = 0.13;

    /** Stop steering once within this angle (degrees) of target. */
    public static double STEER_TOLERANCE_DEG = 2.5;

    /** Stay off after settling until error exceeds this angle (degrees) so backlash/coast never hunts. */
    public static double STEER_WAKE_DEG = 5.0;

    /** Hysteresis thresholds around 90 deg so pods don't chatter reversing drive & steer direction. */
    private static final double FLIP_ENTER_RAD = Math.toRadians(95.0);
    private static final double FLIP_EXIT_RAD  = Math.toRadians(85.0);

    /** Minimum change in servo power before sending a new PWM write (0 is always sent immediately). */
    public static final double SERVO_CACHE_THRESHOLD = 0.002;

    /**
     * Stateful Two-Zone Approach steering controller shared by TeleOp (TwoZoneSwerveDrive)
     * and Pedro Pathing Autonomous (ThroughBoreCoaxialPod).
     */
    public static class SteerController {
        private boolean lastFlipped = false;
        private boolean steerSettled = false;

        /** Clears flip hysteresis and settled state. */
        public void reset() {
            lastFlipped = false;
            steerSettled = false;
        }

        /** True when the pod has settled within STEER_TOLERANCE_DEG and is holding at 0 power. */
        public boolean isSettled() {
            return steerSettled;
        }

        /** Applies 90-degree flip optimization with 85/95-degree hysteresis. */
        public boolean shouldFlip(double errorRad) {
            double threshold = lastFlipped ? FLIP_EXIT_RAD : FLIP_ENTER_RAD;
            return Math.abs(errorRad) > threshold;
        }

        /**
         * Computes Two-Zone Approach steering power in [-1.0, 1.0] for a signed error.
         *
         * @param errorRad      signed shortest angular error (after any 180-deg flip)
         * @param flipped       whether the pod is currently flipped 180 deg
         * @param reverseOutput true to negate output (when CRServo direction is FORWARD in software)
         */
        public double calculate(double errorRad, boolean flipped, boolean reverseOutput) {
            if (flipped != lastFlipped) {
                steerSettled = false;
            }
            lastFlipped = flipped;

            double absDeg = Math.abs(Math.toDegrees(errorRad));
            double wakeDeg = Math.max(STEER_WAKE_DEG, STEER_TOLERANCE_DEG * 1.8);

            if (steerSettled) {
                if (absDeg <= wakeDeg) {
                    return 0.0;
                }
                steerSettled = false;
            }
            if (absDeg <= STEER_TOLERANCE_DEG) {
                steerSettled = true;
                return 0.0;
            }

            double mag;
            if (absDeg >= SLOW_ZONE_DEG) {
                mag = FAST_TURN_POWER;
            } else {
                double span = Math.max(1.0, SLOW_ZONE_DEG - STEER_TOLERANCE_DEG);
                double t = (absDeg - STEER_TOLERANCE_DEG) / span; // 0 at tolerance -> 1 at SLOW_ZONE_DEG
                mag = CREEP_POWER + t * (APPROACH_POWER - CREEP_POWER);
            }

            double turnPower = Math.signum(errorRad) * Math.max(0.0, Math.min(1.0, mag));
            if (reverseOutput) {
                turnPower = -turnPower;
            }
            return Math.max(-1.0, Math.min(1.0, turnPower));
        }
    }

    // ==================== Module Class ====================

    /** One corner of the drivetrain: steering CRServo, drive motor, and steering encoder. */
    public static class Module {
        public final String name;
        public final CRServo servo;
        public final DcMotor motor;
        public final SwerveDriveV2.SteeringEncoder encoderSource;
        public final double x, y; // wheel position from robot center: +x = right, +y = forward
        public double offsetRad;
        public boolean encoderReversed;
        private int zeroOffsetTicks = 0;

        private final SteerController steerController = new SteerController();
        private double targetAngle = 0;
        private double currentErrorDeg = 0;
        private double currentServoPower = 0;
        private double lastSentServoPower = Double.NaN;
        private double currentMotorPower = 0;
        private boolean pwmEnabled = true;

        public Module(String name, CRServo servo, DcMotor motor, SwerveDriveV2.SteeringEncoder encoderSource,
                      double x, double y, double offsetRad, boolean encoderReversed) {
            this.name = name;
            this.servo = servo;
            this.motor = motor;
            this.encoderSource = encoderSource;
            this.x = x;
            this.y = y;
            this.offsetRad = offsetRad;
            this.encoderReversed = encoderReversed;
        }

        /** Returns encoder ticks relative to zero. */
        public int getTicks() {
            return encoderSource.getPosition() - zeroOffsetTicks;
        }

        /** Returns the raw encoder tick count treated as 0 deg straight ahead. */
        public int getZeroOffsetTicks() {
            return zeroOffsetTicks;
        }

        /** Restores a previously saved raw encoder zero tick count (e.g. from Auto) and clears steer state. */
        public void setZeroOffsetTicks(int zeroTicks) {
            zeroOffsetTicks = zeroTicks;
            steerController.reset();
            targetAngle = 0;
            currentErrorDeg = 0;
        }

        /** Resets this pod's encoder to 0 and clears steering state. */
        public void resetEncoder() {
            zeroOffsetTicks = encoderSource.getPosition();
            steerController.reset();
            targetAngle = 0;
            currentErrorDeg = 0;
        }

        /** Reads raw angle in radians [0, 2*PI) from the encoder ticks. */
        public double getRawAngleRad() {
            double ticks = getTicks();
            double ticksPerPodRev = SwerveDriveV2.ENCODER_TICKS_PER_REV * SwerveDriveV2.STEER_GEAR_RATIO;
            if (ticksPerPodRev == 0) return 0;
            double rotations = (ticks % ticksPerPodRev) / ticksPerPodRev;
            if (rotations < 0) {
                rotations += 1.0;
            }
            return rotations * 2.0 * Math.PI;
        }

        /** Current pod angle relative to robot forward (0 rad = forward, + = right) in [-PI, PI]. */
        public double getCurrentAngleRad() {
            double raw = getRawAngleRad();
            if (encoderReversed) {
                raw = (2.0 * Math.PI) - raw;
            }
            return SwerveDriveV2.normalizeAngle(raw - offsetRad);
        }

        public double getCurrentAngleDeg() { return Math.toDegrees(getCurrentAngleRad()); }
        public double getTargetAngleDeg()  { return Math.toDegrees(targetAngle); }
        public double getErrorDeg()        { return currentErrorDeg; }
        public double getServoPower()      { return currentServoPower; }
        public double getMotorPower()      { return currentMotorPower; }
        public String getActiveZone() {
            if (!pwmEnabled) return "LIMP";
            if (steerController.isSettled()) return "SETTLED";
            return Math.abs(currentErrorDeg) >= SLOW_ZONE_DEG ? "FAST" : "APPROACH";
        }

        /** Two-Zone Approach steering power calculation (overshoot-proof, no kD). */
        private double calculateTwoZonePower(double errorRad, boolean flipped) {
            currentErrorDeg = Math.toDegrees(errorRad);
            return steerController.calculate(errorRad, flipped, SwerveDriveV2.SERVO_REVERSED);
        }

        private boolean shouldFlip(double errorRad) {
            return steerController.shouldFlip(errorRad);
        }

        private void sendServoPower(double power) {
            enablePwm();
            if (Double.isNaN(lastSentServoPower)
                    || (power == 0 && lastSentServoPower != 0)
                    || Math.abs(power - lastSentServoPower) >= SERVO_CACHE_THRESHOLD) {
                servo.setPower(power);
                lastSentServoPower = power;
            }
            currentServoPower = power;
        }

        /** Update steering (Two-Zone) and drive motor power. */
        public void update(double commandedAngle, double commandedPower) {
            this.targetAngle = commandedAngle;
            double error = SwerveDriveV2.normalizeAngle(commandedAngle - getCurrentAngleRad());

            double drivePower = commandedPower;
            boolean flipped = shouldFlip(error);
            if (flipped) {
                error = error > 0 ? error - Math.PI : error + Math.PI;
                drivePower = -drivePower;
            }

            double turnPower = calculateTwoZonePower(error, flipped);

            double cosScale = Math.max(0.0, Math.cos(error));
            double alignedDrivePower = drivePower * cosScale;
            double finalDrivePower = Math.abs(alignedDrivePower) < SwerveDriveV2.DEADZONE ? 0 : alignedDrivePower;

            sendServoPower(turnPower);
            motor.setPower(finalDrivePower);
            currentMotorPower = finalDrivePower;
        }

        /** Update steering only (for diagnostic testing without spinning drive motors). */
        public void updateSteering(double commandedAngle) {
            this.targetAngle = commandedAngle;
            double error = SwerveDriveV2.normalizeAngle(commandedAngle - getCurrentAngleRad());

            boolean flipped = shouldFlip(error);
            if (flipped) {
                error = error > 0 ? error - Math.PI : error + Math.PI;
            }

            double turnPower = calculateTwoZonePower(error, flipped);
            sendServoPower(turnPower);
        }

        /** Directly set continuous rotation servo power (respects SERVO_REVERSED). */
        public void setDirectServoPower(double power) {
            double clamped = Math.max(-1.0, Math.min(1.0, power));
            if (SwerveDriveV2.SERVO_REVERSED) {
                clamped = -clamped;
            }
            sendServoPower(clamped);
        }

        /** Disables PWM output so pod can be freely turned by hand. */
        public void disablePwm() {
            if (pwmEnabled) {
                if (Double.isNaN(lastSentServoPower) || lastSentServoPower != 0) {
                    servo.setPower(0);
                }
                if (servo instanceof PwmControl) {
                    ((PwmControl) servo).setPwmDisable();
                }
            }
            pwmEnabled = false;
            lastSentServoPower = Double.NaN;
            currentServoPower = 0;
            currentErrorDeg = 0;
            steerController.reset();
        }

        /** Enables PWM output so steering servo can receive power commands. */
        public void enablePwm() {
            if (!pwmEnabled) {
                if (servo instanceof PwmControl) {
                    ((PwmControl) servo).setPwmEnable();
                }
                pwmEnabled = true;
                lastSentServoPower = Double.NaN;
            }
        }

        public void stopSteer() {
            if (Double.isNaN(lastSentServoPower) || lastSentServoPower != 0) {
                servo.setPower(0);
                lastSentServoPower = 0;
            }
            steerController.reset();
            currentServoPower = 0;
            currentErrorDeg = 0;
        }

        public void stopMotor() {
            motor.setPower(0);
            currentMotorPower = 0;
        }

        public void stop() {
            stopSteer();
            stopMotor();
        }
    }

    // ==================== Match Speed Control Constants ====================

    public static final int DEFAULT_SPEED_PERCENT = 90;
    public static final int HIGH_SPEED_PERCENT    = 100;
    public static final int LOW_SPEED_PERCENT     = 60;
    public static final int SPEED_STEP_PERCENT    = 5;
    public static final int MIN_SPEED_PERCENT     = 10;
    public static final int MAX_SPEED_PERCENT     = 100;

    // ==================== Drivetrain State ====================

    /** Shared Auto -> TeleOp OctoQuad zero ticks (keyed by pod name) so Auto pod turns don't corrupt TeleOp zeros. */
    private static final Map<String, Integer> savedPodZeroTicks = new HashMap<>();

    public static void savePodZero(String podName, int zeroTicks) {
        if (podName != null) {
            savedPodZeroTicks.put(podName, zeroTicks);
        }
    }

    public static void clearSavedPodZeros() {
        savedPodZeroTicks.clear();
    }

    public static boolean hasSavedPodZeros() {
        return !savedPodZeroTicks.isEmpty();
    }

    private Module[] modules;
    private IMU imu;
    private GoBildaPinpointDriver pinpoint;
    private boolean autoUpdatePinpoint = true;
    private double yawOffsetRad = 0.0;
    private int speedPercent = MAX_SPEED_PERCENT;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;

    public void init(HardwareMap hMap) {
        try {
            List<LynxModule> allHubs = hMap.getAll(LynxModule.class);
            for (LynxModule hub : allHubs) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        } catch (Exception ignored) {}

        try {
            pinpoint = hMap.get(GoBildaPinpointDriver.class, "pinpoint");
        } catch (Exception ignored) {
            pinpoint = null;
        }

        try {
            imu = hMap.get(IMU.class, "imu");
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            imu.resetYaw();
        } catch (Exception ignored) {
            imu = null;
        }
        resetYaw();

        double halfL = WheelbaseLength / 2.0;
        double halfW = WheelbaseWidth / 2.0;

        SwerveDriveV2.SteeringEncoder[] encs = SwerveDriveV2.createOctoQuadEncoders(hMap);

        modules = new Module[]{
                new Module("red",
                        hMap.get(CRServo.class, "redServo"),
                        hMap.get(DcMotor.class, "redMotor"),
                        encs[0],
                        -halfW,  halfL, Math.toRadians(SwerveDriveV2.RED_OFFSET_DEG),
                        SwerveDriveV2.ENCODER_REVERSED ^ SwerveDriveV2.RED_ENCODER_REVERSED),
                new Module("blue",
                        hMap.get(CRServo.class, "blueServo"),
                        hMap.get(DcMotor.class, "blueMotor"),
                        encs[1],
                         halfW,  halfL, Math.toRadians(SwerveDriveV2.BLUE_OFFSET_DEG),
                        SwerveDriveV2.ENCODER_REVERSED ^ SwerveDriveV2.BLUE_ENCODER_REVERSED),
                new Module("green",
                        hMap.get(CRServo.class, "greenServo"),
                        hMap.get(DcMotor.class, "greenMotor"),
                        encs[2],
                        -halfW, -halfL, Math.toRadians(SwerveDriveV2.GREEN_OFFSET_DEG),
                        SwerveDriveV2.ENCODER_REVERSED ^ SwerveDriveV2.GREEN_ENCODER_REVERSED),
                new Module("yellow",
                        hMap.get(CRServo.class, "yellowServo"),
                        hMap.get(DcMotor.class, "yellowMotor"),
                        encs[3],
                         halfW, -halfL, Math.toRadians(SwerveDriveV2.YELLOW_OFFSET_DEG),
                        SwerveDriveV2.ENCODER_REVERSED ^ SwerveDriveV2.YELLOW_ENCODER_REVERSED),
        };

        for (Module m : modules) {
            m.motor.setDirection(DcMotor.Direction.FORWARD);
            m.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.servo.setDirection(CRServo.Direction.FORWARD);
            m.resetEncoder();
            m.disablePwm();
        }
    }

    public void resetEncoders() {
        if (modules != null) {
            for (Module m : modules) m.resetEncoder();
        }
    }

    /**
     * Restores Auto's saved 0-deg OctoQuad pod tick origins if present so TeleOp swerve remains
     * aligned even when Auto leaves pods angled; otherwise zeroes all pods at their current pose.
     *
     * @return true if at least one pod restored a saved zero from Autonomous
     */
    public boolean restoreSavedOrResetEncoders() {
        boolean restoredAny = false;
        if (modules != null) {
            for (Module m : modules) {
                Integer saved = savedPodZeroTicks.get(m.name);
                if (saved != null) {
                    m.setZeroOffsetTicks(saved);
                    restoredAny = true;
                } else {
                    m.resetEncoder();
                }
            }
        }
        return restoredAny;
    }

    /** Attach modules directly for unit testing without HardwareMap. */
    public void attachModulesForTest(Module... modules) {
        this.modules = modules;
    }

    public void disablePwm() {
        if (modules != null) {
            for (Module m : modules) m.disablePwm();
        }
    }

    public void enablePwm() {
        if (modules != null) {
            for (Module m : modules) m.enablePwm();
        }
    }

    public void setPinpoint(GoBildaPinpointDriver pinpoint) {
        this.pinpoint = pinpoint;
        resetYaw();
    }

    /**
     * When false, assumes PinpointOdometry already called pinpoint.update() this loop so
     * getHeadingRad() skips a duplicate I2C update while resetYaw() still reads fresh.
     */
    public void setAutoUpdatePinpoint(boolean autoUpdate) {
        this.autoUpdatePinpoint = autoUpdate;
    }

    /** Aligns field-centric stick-forward (yaw = 0) to a field heading in degrees (e.g. 90 upfield). */
    public void setFieldForwardHeadingDeg(double fieldForwardDeg) {
        this.yawOffsetRad = SwerveDriveV2.normalizeAngle(Math.toRadians(fieldForwardDeg));
    }

    public GoBildaPinpointDriver getPinpoint() { return pinpoint; }
    public boolean isUsingPinpoint()          { return pinpoint != null; }
    public Module[] getModules()              { return modules; }

    /** Resets match speed to 90% and snapshots initial D-Pad button states. */
    public void resetMatchSpeed(boolean dpadUp, boolean dpadDown, boolean dpadLeft, boolean dpadRight) {
        setSpeedPercent(DEFAULT_SPEED_PERCENT);
        lastDpadUp = dpadUp;
        lastDpadDown = dpadDown;
        lastDpadLeft = dpadLeft;
        lastDpadRight = dpadRight;
    }

    /** Sets the drivetrain speed limit as a percentage in [MIN_SPEED_PERCENT, MAX_SPEED_PERCENT]. */
    public void setSpeedPercent(int percent) {
        speedPercent = Math.max(MIN_SPEED_PERCENT, Math.min(MAX_SPEED_PERCENT, percent));
    }

    public int getSpeedPercent() {
        return speedPercent;
    }

    public double getSpeedScale() {
        return speedPercent / 100.0;
    }

    /**
     * Edge-triggered D-Pad speed adjustment:
     * Up = 100%, Down = 60%, Left = -5%, Right = +5%.
     */
    public int updateSpeedFromDpad(boolean dpadUp, boolean dpadDown, boolean dpadLeft, boolean dpadRight) {
        boolean upPressed    = dpadUp && !lastDpadUp;
        boolean downPressed  = dpadDown && !lastDpadDown;
        boolean leftPressed  = dpadLeft && !lastDpadLeft;
        boolean rightPressed = dpadRight && !lastDpadRight;

        lastDpadUp = dpadUp;
        lastDpadDown = dpadDown;
        lastDpadLeft = dpadLeft;
        lastDpadRight = dpadRight;

        if (upPressed) {
            setSpeedPercent(HIGH_SPEED_PERCENT);
        } else if (downPressed) {
            setSpeedPercent(LOW_SPEED_PERCENT);
        } else if (leftPressed && !rightPressed) {
            setSpeedPercent(speedPercent - SPEED_STEP_PERCENT);
        } else if (rightPressed && !leftPressed) {
            setSpeedPercent(speedPercent + SPEED_STEP_PERCENT);
        }
        return speedPercent;
    }

    private double readPinpointYawSafe(boolean forceUpdate) {
        if (pinpoint == null) return Double.NaN;
        try {
            if (forceUpdate || autoUpdatePinpoint) {
                pinpoint.update();
            }
            double raw = pinpoint.getHeading(AngleUnit.RADIANS);
            return Double.isFinite(raw) ? raw : Double.NaN;
        } catch (Exception ignored) {
            return Double.NaN;
        }
    }

    public double getHeadingRad() {
        double rawYaw = readPinpointYawSafe(false);
        if (!Double.isFinite(rawYaw)) {
            if (imu != null) {
                try {
                    rawYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                } catch (Exception ignored) {
                    rawYaw = 0.0;
                }
            } else {
                rawYaw = 0.0;
            }
            return SwerveDriveV2.normalizeAngle(rawYaw);
        }
        return SwerveDriveV2.normalizeAngle(rawYaw - yawOffsetRad);
    }

    public void resetYaw() {
        double pinpointYaw = readPinpointYawSafe(true);
        if (Double.isFinite(pinpointYaw)) {
            yawOffsetRad = pinpointYaw;
        } else if (imu != null) {
            try {
                imu.resetYaw();
            } catch (Exception ignored) {}
            yawOffsetRad = 0.0;
        } else {
            yawOffsetRad = 0.0;
        }
    }

    public void stop() {
        if (modules != null) {
            for (Module m : modules) {
                if (SwerveDriveV2.RELAX_SERVOS_WHEN_IDLE) {
                    m.stopMotor();
                    m.disablePwm();
                } else {
                    m.stop();
                }
            }
        }
    }

    /** Field-centric drive using the current speed setting. */
    public void move(float strafeX, float strafeY, float rotate) {
        move(strafeX, strafeY, rotate, getSpeedScale());
    }

    /** Field-centric drive with an explicit speed scale in [0, 1]. */
    public void move(float strafeX, float strafeY, float rotate, double speedScale) {
        moveInternal(strafeX, strafeY, rotate, speedScale, true);
    }

    /** Robot-centric drive using the current speed setting. */
    public void moveRobotCentric(float strafeX, float strafeY, float rotate) {
        moveRobotCentric(strafeX, strafeY, rotate, getSpeedScale());
    }

    /** Robot-centric drive with an explicit speed scale in [0, 1]. */
    public void moveRobotCentric(float strafeX, float strafeY, float rotate, double speedScale) {
        moveInternal(strafeX, strafeY, rotate, speedScale, false);
    }

    private void moveInternal(float strafeX, float strafeY, float rotate, double speedScale, boolean fieldCentric) {
        if (modules == null) return;

        double cleanX = Math.abs(strafeX) < SwerveDriveV2.DEADZONE ? 0 : strafeX;
        double cleanY = Math.abs(strafeY) < SwerveDriveV2.DEADZONE ? 0 : strafeY;
        double cleanRotate = Math.abs(rotate) < SwerveDriveV2.DEADZONE ? 0 : rotate;

        if (cleanX == 0 && cleanY == 0 && cleanRotate == 0) {
            stop();
            return;
        }

        double driveX = cleanX;
        double driveY = cleanY;
        if (fieldCentric) {
            double yaw = getHeadingRad();
            driveX = cleanX * Math.cos(-yaw) - cleanY * Math.sin(-yaw);
            driveY = cleanX * Math.sin(-yaw) + cleanY * Math.cos(-yaw);
        }

        driveWithRobotVector(driveX, driveY, cleanRotate, speedScale);
    }

    private void driveWithRobotVector(double driveX, double driveY, double cleanRotate, double speedScale) {
        enablePwm();

        double clampedScale = Math.max(0.0, Math.min(1.0, speedScale));
        double halfDiagonal = Math.hypot(WheelbaseLength, WheelbaseWidth) / 2.0;
        double[] power = new double[modules.length];
        double[] angle = new double[modules.length];
        double maxPower = 1.0;

        for (int i = 0; i < modules.length; i++) {
            Module m = modules[i];
            double pushX = driveX + cleanRotate * (m.y / halfDiagonal);
            double pushY = driveY - cleanRotate * (m.x / halfDiagonal);
            power[i] = Math.hypot(pushX, pushY);
            angle[i] = Math.atan2(pushX, pushY);
            maxPower = Math.max(maxPower, power[i]);
        }

        for (int i = 0; i < modules.length; i++) {
            modules[i].update(angle[i], (power[i] / maxPower) * clampedScale);
        }
    }
}
