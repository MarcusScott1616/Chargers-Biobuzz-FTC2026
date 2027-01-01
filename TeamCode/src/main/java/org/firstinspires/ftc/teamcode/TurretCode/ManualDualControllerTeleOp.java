package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.Locale;

/**
 * ManualDualControllerTeleOp - Two-controller manual TeleOp for swerve/intake + manual turret,
 * paired with live distance-calculated flywheel speeds that Controller 2 can trim or override.
 *
 * <p><b>Controller 1 (gamepad1 — Driver: Swerve &amp; Intake ONLY)</b>
 * <ul>
 *   <li>Left Stick          : Field-centric swerve drive (strafe / forward)</li>
 *   <li>Right Stick X       : Swerve chassis rotation (100% manual — no auto-align yank)</li>
 *   <li>Left Trigger (&gt;0.3): Intake IN (70%)</li>
 *   <li>Left Bumper         : Intake REVERSE (-70%)</li>
 *   <li>D-Pad Left / Right  : Swerve speed scale ±10% (starts at 90%)</li>
 *   <li>D-Pad Up / Down (1s): Switch target Hive 1 / 2 for distance calculation</li>
 *   <li>Y                   : Toggle distance source (Pinpoint vs HuskyLens Camera)</li>
 *   <li>B                   : Zero Pinpoint in top scoring corner</li>
 *   <li>Back / Guide        : Reset field-centric yaw</li>
 * </ul>
 *
 * <p><b>Controller 2 (gamepad2 — Gunner: Manual Turret &amp; Calculated/Controlled Flywheel)</b>
 * <ul>
 *   <li>Left Stick X        : Manual Pollen turret pan Left/Right (release = hold still, ±140° soft limit)</li>
 *   <li>Left Trigger (&gt;0.3): Precision fine pan speed (50% while held)</li>
 *   <li>Right Bumper (RB)   : Toggle Flywheels ON / OFF</li>
 *   <li>Right Trigger (&gt;0.3): Fire — spins flywheels and feeds continuously once at target RPM</li>
 *   <li>Left Bumper (LB)    : Force Feed while held (ignores RPM wait to unjam / finish shots)</li>
 *   <li>Y / A               : Adjust flywheel speed +100 / -100 RPM</li>
 *   <li>Right Stick Y       : Continuous flywheel speed ramp (Up = faster, Down = slower)</li>
 *   <li>X                   : Toggle Flywheel Mode: CALCULATED (+Trim) vs MANUAL RPM</li>
 *   <li>B                   : Reset flywheel trim to 0 RPM &amp; return to pure CALCULATED speed</li>
 *   <li>D-Pad Up / Down     : Adjust Pollen hood angle +1.0° / -1.0° (D-Pad Left resets trim)</li>
 *   <li>Back / Guide        : Zero Pollen turret encoder at 0° straight ahead</li>
 * </ul>
 */
@Disabled
@TeleOp(name = "Manual Dual Controller TeleOp", group = "Turret")
public class ManualDualControllerTeleOp extends FinalStationaryNectarTeleOp {

    public static final float PAN_STICK_DEADZONE = 0.08f;
    public static final float RPM_STICK_DEADZONE = 0.20f;
    public static final double MANUAL_PAN_MAX_POWER = 0.60;
    public static final double FINE_PAN_SCALE = 0.50;
    public static final double RPM_STEP = 100.0;
    public static final double RPM_SLEW_PER_SEC = 1000.0;
    public static final double DEFAULT_MANUAL_RPM = 3200.0;
    public static final double HOOD_STEP_DEG = 1.0;

    protected final OperatorControlState operatorControl = new OperatorControlState();
    private final ElapsedTime operatorLoopTimer = new ElapsedTime();

    /** Holds Controller 2 operator state and applies pan/flywheel/hood commands cleanly. */
    public static final class OperatorControlState {
        private boolean manualRpmMode = false;
        private double rpmOffset = 0.0;
        private double manualRpm = DEFAULT_MANUAL_RPM;
        private double hoodOffsetDeg = 0.0;
        private double manualHoodDeg = 27.0;

        private boolean lastX = false;
        private boolean lastY = false;
        private boolean lastA = false;
        private boolean lastB = false;
        private boolean lastDpadUp = false;
        private boolean lastDpadDown = false;
        private boolean lastDpadLeft = false;
        private boolean lastBackGuide = false;

        /** Resets edges and returns turrets to pure calculated speed + manual hold at 0 pan power. */
        public void reset(Gamepad operatorGp, Turret nectar, Turret pollen) {
            manualRpmMode = false;
            rpmOffset = 0.0;
            manualRpm = DEFAULT_MANUAL_RPM;
            hoodOffsetDeg = 0.0;
            manualHoodDeg = pollen != null ? pollen.hoodInitDeg : 27.0;

            if (operatorGp != null) {
                lastX = operatorGp.x;
                lastY = operatorGp.y;
                lastA = operatorGp.a;
                lastB = operatorGp.b;
                lastDpadUp = operatorGp.dpad_up;
                lastDpadDown = operatorGp.dpad_down;
                lastDpadLeft = operatorGp.dpad_left;
                lastBackGuide = operatorGp.back || operatorGp.guide;
            } else {
                lastX = false;
                lastY = false;
                lastA = false;
                lastB = false;
                lastDpadUp = false;
                lastDpadDown = false;
                lastDpadLeft = false;
                lastBackGuide = false;
            }

            if (pollen != null) {
                pollen.setManualPanSoftLimit(true);
                pollen.setManualPanPower(0.0);
                pollen.setManualMode(false);
                pollen.setFlywheelRpmOffset(0.0);
                pollen.setHoodAngleOffsetDeg(0.0);
            }
            if (nectar != null) {
                nectar.setManualMode(false);
                nectar.setFlywheelRpmOffset(0.0);
            }
        }

        /** Reads Controller 2 sticks/buttons and updates manual pan, flywheel speed, and hood. */
        public void update(Gamepad operatorGp, Turret nectar, Turret pollen, double dtSec) {
            if (pollen == null) {
                return;
            }
            double safeDt = Range.clip(dtSec, 0.0, 0.05);

            boolean xNow = operatorGp != null && operatorGp.x;
            boolean yNow = operatorGp != null && operatorGp.y;
            boolean aNow = operatorGp != null && operatorGp.a;
            boolean bNow = operatorGp != null && operatorGp.b;
            boolean upNow = operatorGp != null && operatorGp.dpad_up;
            boolean downNow = operatorGp != null && operatorGp.dpad_down;
            boolean leftNow = operatorGp != null && operatorGp.dpad_left;
            boolean backNow = operatorGp != null && (operatorGp.back || operatorGp.guide);

            boolean xPressed = xNow && !lastX;
            boolean yPressed = yNow && !lastY;
            boolean aPressed = aNow && !lastA;
            boolean bPressed = bNow && !lastB;
            boolean upPressed = upNow && !lastDpadUp;
            boolean downPressed = downNow && !lastDpadDown;
            boolean leftPressed = leftNow && !lastDpadLeft;
            boolean backPressed = backNow && !lastBackGuide;

            lastX = xNow;
            lastY = yNow;
            lastA = aNow;
            lastB = bNow;
            lastDpadUp = upNow;
            lastDpadDown = downNow;
            lastDpadLeft = leftNow;
            lastBackGuide = backNow;

            if (backPressed) {
                pollen.zeroEncoderAtAngle(0.0);
            }

            // Always command manual pan power (0 when centered) so turret never snaps to auto-aim.
            double panCmd = 0.0;
            if (operatorGp != null && Math.abs(operatorGp.left_stick_x) > PAN_STICK_DEADZONE) {
                double raw = operatorGp.left_stick_x;
                double norm = (Math.abs(raw) - PAN_STICK_DEADZONE) / (1.0 - PAN_STICK_DEADZONE);
                double shaped = Math.copySign(Math.pow(Range.clip(norm, 0.0, 1.0), 1.3), raw);
                double maxPow = MANUAL_PAN_MAX_POWER * (operatorGp.left_trigger > 0.3f ? FINE_PAN_SCALE : 1.0);
                panCmd = shaped * maxPow;
            }
            pollen.setManualPanSoftLimit(true);
            pollen.setManualPanPower(panCmd);

            // Toggle Calculated (+Trim) vs pure Manual RPM mode, seeding manual RPM seamlessly.
            if (xPressed) {
                manualRpmMode = !manualRpmMode;
                if (manualRpmMode) {
                    double seed = (pollen.getDistanceIn() > 0 && pollen.getCalculatedRpm() > 0)
                            ? (pollen.getCalculatedRpm() + rpmOffset)
                            : ((pollen.getCalculatedRpm() > pollen.idleRpm)
                                    ? (pollen.getCalculatedRpm() + rpmOffset)
                                    : (DEFAULT_MANUAL_RPM + rpmOffset));
                    manualRpm = Range.clip(seed, 0.0, Turret.MOTOR_FREE_RPM);
                    manualHoodDeg = Range.clip(pollen.getTargetHoodDeg(), pollen.hoodMinDeg, pollen.hoodMaxDeg);
                }
            }
            if (bPressed) {
                manualRpmMode = false;
                rpmOffset = 0.0;
            }

            double rpmDelta = 0.0;
            if (yPressed) rpmDelta += RPM_STEP;
            if (aPressed) rpmDelta -= RPM_STEP;
            if (operatorGp != null && Math.abs(operatorGp.right_stick_y) > RPM_STICK_DEADZONE) {
                double stickUp = -operatorGp.right_stick_y;
                double norm = (Math.abs(stickUp) - RPM_STICK_DEADZONE) / (1.0 - RPM_STICK_DEADZONE);
                rpmDelta += Math.copySign(Range.clip(norm, 0.0, 1.0), stickUp) * RPM_SLEW_PER_SEC * safeDt;
            }
            if (manualRpmMode) {
                manualRpm = Range.clip(manualRpm + rpmDelta, 0.0, Turret.MOTOR_FREE_RPM);
            } else {
                rpmOffset = Range.clip(rpmOffset + rpmDelta, -Turret.MOTOR_FREE_RPM, Turret.MOTOR_FREE_RPM);
            }

            double maxHoodSpan = pollen.hoodMaxDeg - pollen.hoodMinDeg;
            double hoodDelta = 0.0;
            if (upPressed) hoodDelta += HOOD_STEP_DEG;
            if (downPressed) hoodDelta -= HOOD_STEP_DEG;
            if (leftPressed) {
                hoodOffsetDeg = 0.0;
                if (manualRpmMode) {
                    manualHoodDeg = Range.clip(pollen.getCalculatedHoodDeg(), pollen.hoodMinDeg, pollen.hoodMaxDeg);
                }
            } else if (manualRpmMode) {
                manualHoodDeg = Range.clip(manualHoodDeg + hoodDelta, pollen.hoodMinDeg, pollen.hoodMaxDeg);
            } else {
                hoodOffsetDeg = Range.clip(hoodOffsetDeg + hoodDelta, -maxHoodSpan, maxHoodSpan);
            }

            if (manualRpmMode) {
                pollen.setManualMode(true);
                pollen.setManualShot(manualRpm, manualHoodDeg);
                if (nectar != null) {
                    nectar.setManualMode(true);
                    nectar.setManualShot(manualRpm, nectar.hoodInitDeg);
                }
            } else {
                pollen.setManualMode(false);
                pollen.setFlywheelRpmOffset(rpmOffset);
                pollen.setHoodAngleOffsetDeg(hoodOffsetDeg);
                if (nectar != null) {
                    nectar.setManualMode(false);
                    nectar.setFlywheelRpmOffset(rpmOffset);
                }
            }
        }

        public boolean isManualRpmMode() { return manualRpmMode; }
        public double getRpmOffset()     { return rpmOffset; }
        public double getManualRpm()     { return manualRpm; }
        public double getHoodOffsetDeg() { return hoodOffsetDeg; }
        public double getManualHoodDeg() { return manualHoodDeg; }
    }

    @Override
    protected void onPlayStart() {
        super.onPlayStart();
        operatorLoopTimer.reset();
        operatorControl.reset(gamepad2, nectar, pollen);
    }

    @Override
    protected void handlePlayButtons() {
        // Override FinalStationaryNectarTeleOp so gamepad1.a never enables chassis align-lock.
        double dtSec = operatorLoopTimer.seconds();
        operatorLoopTimer.reset();
        operatorControl.update(gamepad2, nectar, pollen, dtSec);
    }

    @Override
    protected boolean readShooterToggleRaw() {
        return gamepad2.right_bumper;
    }

    @Override
    protected boolean readAutoShootToggleRaw() {
        return false; // Auto-Shoot disabled; Controller 2 manually commands flywheels & feed.
    }

    @Override
    protected boolean isFireTriggerHeld() {
        return gamepad2.right_trigger > 0.3f;
    }

    @Override
    protected boolean isForceFeedHeld() {
        return gamepad2.left_bumper;
    }

    @Override
    protected String getShooterControlTag() {
        return "GP2 RB";
    }

    @Override
    protected boolean isNectarAimGateRequired(boolean triggerPressed, boolean autoShootActive) {
        return false; // Turret/chassis aiming is manual; feed as soon as flywheels hit target RPM.
    }

    @Override
    protected boolean isAutoAlignActive(boolean triggerPressed) {
        return false;
    }

    @Override
    protected float resolveRotateCommand(float strafeX, float strafeY, float manualRotate,
                                         boolean triggerPressed, double driveScale) {
        return manualRotate;
    }

    @Override
    protected void appendShooterControlTelemetry() {
        telemetry.addData("GP1 (Drive+Intake)",
                "LStick+RStickX (%d%% DPadL/R) | LT:In LB:Rev", swerveDrive.getSpeedPercent());
        telemetry.addData("GP2 (Turret+Fly)",
                "LStickX:Pan (LT:Fine, Back:Zero0) | RB:Fly RT:Fire LB:Force");
        telemetry.addData("Shooter (" + getShooterControlTag() + ")",
                isShooterOnState() ? "ON (Spinning)" : "OFF");
        if (operatorControl.isManualRpmMode()) {
            telemetry.addData("Flywheel Mode (GP2 X)",
                    String.format(Locale.US, "MANUAL %.0f RPM (Calc N:%.0f P:%.0f) [Y/A±100 RStickY B:Calc]",
                            operatorControl.getManualRpm(), nectar.getCalculatedRpm(), pollen.getCalculatedRpm()));
        } else {
            double nectarTarget = Range.clip(nectar.getCalculatedRpm() + operatorControl.getRpmOffset(),
                    0.0, Turret.MOTOR_FREE_RPM);
            double pollenTarget = Range.clip(pollen.getCalculatedRpm() + operatorControl.getRpmOffset(),
                    0.0, Turret.MOTOR_FREE_RPM);
            telemetry.addData("Flywheel Mode (GP2 X)",
                    String.format(Locale.US, "CALCULATED %+.0f Trim -> N:%.0f P:%.0f RPM [Y/A±100 RStickY B:0]",
                            operatorControl.getRpmOffset(), nectarTarget, pollenTarget));
        }
    }

    @Override
    protected void appendExtraTelemetry() {
        telemetry.addData("Pollen Hood (GP2 DPad)",
                String.format(Locale.US, "%.1f° (Calc %.1f° | Trim %+.1f° | Left=Reset)",
                        pollen.getTargetHoodDeg(), pollen.getCalculatedHoodDeg(),
                        operatorControl.getHoodOffsetDeg()));
    }
}
