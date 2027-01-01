package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.localization.FieldConstants;

/**
 * FinalStationaryNectarTeleOp - Match TeleOp for:
 *   - Static Nectar shooter fixed facing +90 deg RIGHT of robot with fixed hood (no pan or hood servo),
 *     paired with closed-loop chassis auto-align + move-and-shoot support.
 *   - Full functioning Pollen turret ("pollenTurret" pan CRServo + OctoQuad Ch 5 + flywheel + hood).
 *
 * Extra Controls over FinalTurretTeleOp (Manual Fire default for angled side shots):
 *   - Hold RB     : Index / Feed continuously while held (spins flywheels and runs indexMotor).
 *   - Pull RT     : Toggle both flywheels ON / OFF (pre-spin before holding RB to feed).
 *   - Tap A       : Toggles closed-loop Align-Lock ON/OFF (+90 deg right side to Hive).
 *   - Tap X       : Optional Auto-Shoot toggle (starts OFF here; use AutoFinalTelop for full auto).
 *   - Right Stick : Manual rotate anytime (also releases Align-Lock so driving to intake never snaps back).
 *
 * Hardware expected in Driver Station config:
 *   - Nectar: "nectarFlywheel" (DcMotorEx; "nectarHood" ignored if present)
 *   - Pollen: "pollenTurret" (CRServo), "pollenFlywheel" (DcMotorEx), "pollenHood" (Servo), OctoQuad Ch 5
 *   - Shared: swerve drive + Pinpoint + intakeMotor + indexMotor (+ "turretHusky" mounted on Pollen)
 */
@TeleOp(name = "Final Stationary Nectar TeleOp", group = "Turret")
public class FinalStationaryNectarTeleOp extends FinalTurretTeleOp {

    /** "turretHusky" is mounted on the rotating Pollen turret. */
    private static final boolean CAMERA_ON_POLLEN = true;
    private static final float MANUAL_ROTATE_OVERRIDE_THRESHOLD = 0.15f;

    protected final ChassisAlignController alignController = new ChassisAlignController();
    protected boolean alignLockEnabled = false;
    private boolean lastA = false;

    @Override
    protected Turret createNectarTurret() {
        return Turret.stationaryNectar();
    }

    /**
     * Swap alliance station forward headings 180 deg (Red=180 deg, Blue=0 deg) so field-centric
     * driving matches the driver standing on the opposite side after SimpleAuto.
     */
    @Override
    protected double getFieldForwardHeadingDeg() {
        return FieldConstants.normalizeDeg360(super.getFieldForwardHeadingDeg() + 180.0);
    }

    @Override
    protected void initTurretsAndFeeder(boolean useNectar) {
        if (CAMERA_ON_POLLEN) {
            pollen.init(hardwareMap, turretCam, turretCam); // Pollen owns turretHusky (aim + distance)
            nectar.init(hardwareMap, turretCam, null);      // Stationary Nectar shares distance / vision via Pollen
            nectar.setMasterTurret(pollen);
        } else {
            nectar.init(hardwareMap, turretCam, turretCam);
            pollen.init(hardwareMap, turretCam, null);
            pollen.setMasterTurret(nectar);
        }
        nectar.setOdometry(odometry);
        nectar.setOdometryPrimary(preferPinpoint);
        pollen.setOdometry(odometry);
        pollen.setOdometryPrimary(preferPinpoint);
        feeder.tryInit(hardwareMap);
    }

    @Override
    protected void updateTurrets() {
        if (CAMERA_ON_POLLEN) {
            pollen.update(alliance);
            nectar.update(alliance);
        } else {
            nectar.update(alliance);
            pollen.update(alliance);
        }
    }

    @Override
    protected void onTargetHiveChanged(int hiveNumber) {
        alignController.reset();
    }

    @Override
    protected void onPlayStart() {
        alignController.reset();
        alignLockEnabled = false;
        lastA = gamepad1.a;
    }

    @Override
    protected void handlePlayButtons() {
        boolean aPressed = gamepad1.a && !lastA;
        lastA = gamepad1.a;
        if (aPressed) {
            alignLockEnabled = !alignLockEnabled;
            if (!alignLockEnabled) {
                alignController.reset();
            }
        }
    }

    @Override
    protected boolean readShooterToggleRaw() {
        return gamepad1.right_trigger > 0.3f;
    }

    @Override
    protected boolean isFireTriggerHeld() {
        return gamepad1.right_bumper;
    }

    @Override
    protected boolean isForceFeedHeld() {
        return gamepad1.right_bumper;
    }

    @Override
    protected String getShooterControlTag() {
        return "RT | Index:Hold RB";
    }

    /** Manual Fire by default so angled bank shots are never yanked straight by shooting. */
    @Override
    protected boolean isAutoShootDefaultEnabled() {
        return false;
    }

    /** Whether holding RT automatically rotates the chassis toward Nectar's target angle. */
    protected boolean isAutoAlignOnTrigger() {
        return false;
    }

    @Override
    protected boolean isNectarAimGateRequired(boolean triggerPressed, boolean autoShootActive) {
        return alignLockEnabled || (triggerPressed && isAutoAlignOnTrigger()) || autoShootActive;
    }

    @Override
    protected boolean isAutoAlignActive(boolean triggerPressed) {
        return alignLockEnabled || (triggerPressed && isAutoAlignOnTrigger());
    }

    @Override
    protected float resolveRotateCommand(float strafeX, float strafeY, float manualRotate,
                                         boolean triggerPressed, double driveScale) {
        if (Math.abs(manualRotate) > MANUAL_ROTATE_OVERRIDE_THRESHOLD) {
            alignLockEnabled = false;
            alignController.reset();
            return manualRotate;
        }
        if (Math.abs(manualRotate) > 0.0f) {
            alignController.reset();
            return manualRotate;
        }
        if (!isAutoAlignActive(triggerPressed)) {
            alignController.reset();
            return manualRotate;
        }
        boolean hasTarget = (nectar.isUsingOdometryFallback() && odometry != null && odometry.isPoseValid())
                || nectar.isTagVisible();
        boolean translating = Math.hypot(strafeX, strafeY) > 0.08;
        return alignController.calculate(
                nectar.getAimErrorDeg(), hasTarget, translating, odometry, driveScale);
    }

    @Override
    protected void appendExtraTelemetry() {
        String label = isAutoAlignOnTrigger() ? "Auto-Align (A / RT)" : "Auto-Align (A)";
        String mode = alignLockEnabled
                ? "LOCKED ON"
                : (isAutoAlignOnTrigger() ? "ON HOLD (RT)" : "OFF (Manual RB)");
        telemetry.addData(label, "%s | Err:%+.1f° | Cmd:%+.2f%s",
                mode,
                nectar.getAimErrorDeg(),
                alignController.getLastCommand(),
                alignController.isSettled() ? " [SETTLED]" : "");
    }
}
