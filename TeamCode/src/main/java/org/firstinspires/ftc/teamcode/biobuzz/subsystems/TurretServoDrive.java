package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.hardware.lynx.LynxController;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.configuration.LynxConstants;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig.ServoCalib;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * Direct-position actuator layer for 4x parallel BYNX ULTRA standard servos (ST1..ST4).
 * Uses {@link Servo} / {@link PwmControl} (ServoImplEx) so individual servos can be cleanly
 * disabled via {@code setPwmDisable()} during calibration polarity testing and freewheeling.
 */
public final class TurretServoDrive {
    private final Servo[] servos = new Servo[TurretServoConfig.COUNT];
    private final PwmControl[] pwms = new PwmControl[TurretServoConfig.COUNT];
    private final boolean[] pwmEnabled = new boolean[TurretServoConfig.COUNT];
    private final double[] lastPositions = new double[TurretServoConfig.COUNT];
    private TurretServoConfig config;
    private int configuredCount;
    private boolean responding = true;
    private double lastLogicalU;

    public TurretServoDrive(HardwareMap map, TurretServoConfig config) {
        this.config = config != null ? config.copy() : TurretServoConfig.defaults();
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            String name = this.config.servos[i] != null ? this.config.servos[i].name : RobotConfig.TURRET_SERVOS[i];
            Servo servo = map.tryGet(Servo.class, name);
            servos[i] = servo;
            if (servo != null) {
                configuredCount++;
                if (servo instanceof PwmControl) {
                    pwms[i] = (PwmControl) servo;
                }
            }
            lastPositions[i] = this.config.servos[i].centerPos;
        }
        // REV Servo Hub pulse periods are bank-wide. Use one period for all four coupled servos.
        double frameUs = !hasMixedServoBank(map) && allOnServoHubs(map)
                ? RobotConfig.TURRET_PWM_FRAME_US : PwmControl.PwmRange.defaultRange.usFrame;
        PwmControl.PwmRange range = new PwmControl.PwmRange(
                RobotConfig.TURRET_PWM_MIN_US, RobotConfig.TURRET_PWM_MAX_US, frameUs);
        for (PwmControl pwm : pwms) {
            if (pwm == null) continue;
            try {
                pwm.setPwmRange(range);
            } catch (RuntimeException unavailable) {
                RobotLog.ww("BioBuzzTurret", "PWM range configuration failed: %s", unavailable.toString());
            }
        }
        disableAll();
    }

    private boolean allOnServoHubs(HardwareMap map) {
        // Only the Servo Hub documentation specifies support for a 5 ms period.
        Set<ServoController> checked = new HashSet<>();
        List<LynxModule> modules = map.getAll(LynxModule.class);
        for (Servo servo : servos) {
            if (servo == null) continue;
            ServoController controller = servo.getController();
            if (!checked.add(controller)) continue;
            if (!(controller instanceof LynxController)) return false;
            LynxController lynx = (LynxController) controller;
            LynxModule matchingModule = null;
            for (LynxModule module : modules) {
                // LynxController.getConnectionInfo() delegates directly to its module.
                if (module.getConnectionInfo().equals(lynx.getConnectionInfo())
                        && module.getSerialNumber().equals(lynx.getSerialNumber())) {
                    matchingModule = module;
                    break;
                }
            }
            if (matchingModule == null) return false;
            try {
                if (matchingModule.getRevProductNumber() != LynxConstants.SERVO_HUB_PRODUCT_NUMBER) return false;
            } catch (RuntimeException unavailable) {
                RobotLog.ww("BioBuzzTurret", "Servo Hub type check failed: %s", unavailable.toString());
                return false;
            }
        }
        return !checked.isEmpty();
    }

    private boolean hasMixedServoBank(HardwareMap map) {
        for (Servo other : map.getAll(Servo.class)) {
            boolean turretServo = false;
            for (Servo servo : servos) {
                if (servo == other) turretServo = true;
            }
            if (!turretServo && sharesTurretBank(other.getController(), other.getPortNumber())) return true;
        }
        for (CRServo other : map.getAll(CRServo.class)) {
            if (sharesTurretBank(other.getController(), other.getPortNumber())) return true;
        }
        return false;
    }

    private boolean sharesTurretBank(ServoController controller, int port) {
        for (Servo servo : servos) {
            if (servo != null && servo.getController() == controller
                    && servo.getPortNumber() / 3 == port / 3) return true;
        }
        return false;
    }

    public void setConfig(TurretServoConfig config) {
        if (config != null) this.config = config.copy();
    }

    public TurretServoConfig config() {
        return config;
    }

    public int configuredCount() {
        return configuredCount;
    }

    public boolean isConfigured(int idx) {
        return idx >= 0 && idx < TurretServoConfig.COUNT && servos[idx] != null;
    }

    public boolean hasHardware() {
        return configuredCount >= 1;
    }

    public boolean responding() {
        return responding && configuredCount >= 1;
    }

    public double lastLogicalU() {
        return lastLogicalU;
    }

    public double[] lastPositions() {
        return lastPositions.clone();
    }

    public boolean isPwmSupported(int idx) {
        return idx >= 0 && idx < TurretServoConfig.COUNT && pwms[idx] != null;
    }

    public void disableAll() {
        boolean wasInterrupted = Thread.interrupted();
        boolean ok = configuredCount >= 1;
        try {
            for (int i = 0; i < TurretServoConfig.COUNT; i++) {
                Servo s = servos[i];
                if (s == null) continue;
                try {
                    s.getController().forgetLastKnownPosition(s.getPortNumber());
                    if (pwms[i] != null) {
                        pwms[i].setPwmDisable();
                        pwmEnabled[i] = false;
                    } else {
                        pwmEnabled[i] = true;
                    }
                } catch (RuntimeException unavailable) {
                    ok = false;
                }
            }
        } finally {
            if (wasInterrupted) Thread.currentThread().interrupt();
        }
        responding = ok;
    }

    /** Moves every configured servo directly to raw position [0, 1] (used on 01 start at 0.5). */
    public void moveAllToRaw(double rawPos01) {
        double clamped = Maths.clip(rawPos01, 0.0, 1.0);
        boolean ok = configuredCount >= 1;
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (servos[i] == null) continue;
            try {
                servos[i].setPosition(clamped);
                if (pwms[i] != null && !pwmEnabled[i]) {
                    pwms[i].setPwmEnable();
                }
                pwmEnabled[i] = true;
                lastPositions[i] = clamped;
            } catch (RuntimeException unavailable) {
                ok = false;
            }
        }
        responding = ok;
        lastLogicalU = 0.0;
    }

    /** Writes raw position [0, 1] to a single servo (enables its PWM if currently disabled). */
    public void writeSingleRawPosition(int idx, double pos01) {
        if (!isConfigured(idx)) {
            responding = false;
            return;
        }
        double clamped = Maths.clip(pos01, 0.0, 1.0);
        try {
            servos[idx].setPosition(clamped);
            if (pwms[idx] != null && !pwmEnabled[idx]) {
                pwms[idx].setPwmEnable();
            }
            pwmEnabled[idx] = true;
            lastPositions[idx] = clamped;
            responding = true;
        } catch (RuntimeException unavailable) {
            responding = false;
        }
    }

    /** Enables only servo idx at pos01 while disabling PWM (freewheeling) on all other servos. */
    public void enableSingleAt(int idx, double pos01) {
        boolean ok = isConfigured(idx);
        double clamped = Maths.clip(pos01, 0.0, 1.0);
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (servos[i] == null) continue;
            try {
                if (i == idx) {
                    servos[i].setPosition(clamped);
                    if (pwms[i] != null) pwms[i].setPwmEnable();
                    pwmEnabled[i] = true;
                    lastPositions[i] = clamped;
                } else if (pwms[i] != null) {
                    pwms[i].setPwmDisable();
                    pwmEnabled[i] = false;
                }
            } catch (RuntimeException unavailable) {
                ok = false;
            }
        }
        responding = ok;
    }

    /** Holds non-active servos at their recorded raw positions while commanding activeIdx. */
    public void holdRawPositionsExcept(int activeIdx, double[] positions) {
        boolean ok = configuredCount >= 1;
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (servos[i] == null) continue;
            double p = Maths.clip(positions[i], 0.0, 1.0);
            try {
                servos[i].setPosition(p);
                if (pwms[i] != null && !pwmEnabled[i]) pwms[i].setPwmEnable();
                pwmEnabled[i] = true;
                lastPositions[i] = p;
            } catch (RuntimeException unavailable) {
                ok = false;
            }
        }
        responding = ok;
    }

    public void enableAllAtLogicalU(double logicalU) {
        writeSynchronized(logicalU);
    }

    public void holdCurrent() {
        boolean ok = configuredCount >= 1;
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            ServoCalib sc = config.servos[i];
            if (servos[i] == null || sc == null || !sc.enabled) continue;
            try {
                servos[i].setPosition(lastPositions[i]);
                if (pwms[i] != null && !pwmEnabled[i]) pwms[i].setPwmEnable();
                pwmEnabled[i] = true;
            } catch (RuntimeException unavailable) {
                ok = false;
            }
        }
        responding = ok;
    }

    /** Commands all enabled servos synchronously to calibrated logical offset u relative to centerPos. */
    public void writeSynchronized(double logicalU) {
        double safeU = Double.isFinite(logicalU) ? logicalU : 0.0;
        boolean ok = configuredCount >= 1;
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            ServoCalib sc = config.servos[i];
            if (servos[i] == null || sc == null || !sc.enabled) continue;
            double pos = mapLogicalUToServoPos(safeU, sc);
            try {
                servos[i].setPosition(pos);
                if (pwms[i] != null && !pwmEnabled[i]) {
                    pwms[i].setPwmEnable();
                }
                pwmEnabled[i] = true;
                lastPositions[i] = pos;
            } catch (RuntimeException unavailable) {
                ok = false;
            }
        }
        responding = ok;
        lastLogicalU = safeU;
    }

    public static double mapLogicalUToServoPos(double logicalU, ServoCalib sc) {
        if (sc == null || !Double.isFinite(logicalU)) return 0.50;
        return Maths.clip(sc.centerPos + sc.polarity * logicalU, 0.0, 1.0);
    }
}
