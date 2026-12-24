package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.biobuzz.core.ControlLoop;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

/**
 * Dual-motor intake/feed subsystem (m-5 main feed/intake + m-6 intake roller) plus FR/FL task servos.
 * Chute motor (m-5) applies 12 V nominal voltage compensation; both motors apply commands immediately.
 */
public final class Intake {
    private final DcMotor motor;
    private final DcMotor roller;
    private final BatteryVoltage battery;
    private boolean idleReverseEnabled = true;
    private boolean chuteIdleEnabled = true;
    private double nominalPower;
    private double power;
    private double rollerPower;
    private boolean lastIntakePressed;
    private boolean feedLogged;
    private double rollerForwardUntil = Double.NEGATIVE_INFINITY;
    private double manualReverseStartedAt = Double.NaN;
    private double shotOpenedAt = Double.NaN;

    public Intake(HardwareMap map) {
        this(map, new BatteryVoltage(map));
    }

    public Intake(HardwareMap map, BatteryVoltage battery) {
        this.battery = battery != null ? battery : new BatteryVoltage(map);
        motor = map.get(DcMotor.class, RobotConfig.INTAKE);
        configureMotor(motor, RobotConfig.INTAKE_DIRECTION);
        roller = map.tryGet(DcMotor.class, RobotConfig.INTAKE_ROLLER);
        if (roller != null) {
            configureMotor(roller, RobotConfig.INTAKE_ROLLER_DIRECTION);
        }
    }

    /** Computes voltage-compensated duty for the chute motor (m-5) from a nominal command in [-1, 1]. */
    public static double compensateChutePower(double nominalPower, double batteryVolts,
                                              double nominalVolts, boolean enabled) {
        double nominal = Double.isFinite(nominalPower) ? Maths.clip(nominalPower, -1.0, 1.0) : 0.0;
        if (!enabled || nominal == 0.0) return nominal;
        if (!Double.isFinite(batteryVolts) || batteryVolts <= 1.0
                || !Double.isFinite(nominalVolts) || nominalVolts <= 1.0) {
            return nominal;
        }
        return Maths.clip(nominal * nominalVolts / batteryVolts, -1.0, 1.0);
    }

    private static void configureMotor(DcMotor m, DcMotor.Direction direction) {
        m.setPower(0);
        m.setDirection(direction);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public boolean hasRoller() {
        return roller != null;
    }

    public void setIdleReverseEnabled(boolean enabled) {
        idleReverseEnabled = enabled;
        if (!enabled && rollerPower != 0.0 && power == 0.0) {
            setRollerPower(0.0);
        }
    }

    public void setChuteIdleEnabled(boolean enabled) {
        chuteIdleEnabled = enabled;
        if (!enabled && power > 0.0 && !Double.isFinite(shotOpenedAt) && !lastIntakePressed) {
            nominalPower = 0.0;
            setPower(0.0);
        }
    }

    public boolean readyToFeed() {
        return power >= 0.0;
    }

    public double chutePower() { return power; }
    public double chuteNominalPower() { return nominalPower; }
    public double chuteVolts() { return power * battery.volts(); }
    public double rollerPower() { return rollerPower; }

    public boolean rollerForward() {
        return RobotConfig.INTAKE_ROLLER_INVERT ? rollerPower < 0.0 : rollerPower > 0.0;
    }

    public double manualHoldRemainingSeconds() {
        return Math.max(0.0, rollerForwardUntil - Maths.time());
    }

    /** Manual RB starts a minimum roller run; the chute follows the live RB input. */
    public void setManual(boolean intakePressed, boolean shootPressed, boolean blockerOpen, boolean reverseRequested) {
        double now = Maths.time();
        if (intakePressed && !lastIntakePressed) {
            rollerForwardUntil = now + Math.max(0.0, RobotConfig.INTAKE_ROLLER_HOLD_SECONDS);
        }
        lastIntakePressed = intakePressed;
        if (reverseRequested) {
            rollerForwardUntil = Double.NEGATIVE_INFINITY;
            if (!Double.isFinite(manualReverseStartedAt)) manualReverseStartedAt = now;
        } else {
            manualReverseStartedAt = Double.NaN;
        }
        double shortReverseSeconds = Math.max(0.0, RobotConfig.INTAKE_MANUAL_ROLLER_ONLY_REVERSE_SECONDS);
        boolean rollerOnlyReverse = reverseRequested && shortReverseSeconds > 0.0
                && now - manualReverseStartedAt <= shortReverseSeconds;
        boolean rollerRequested = intakePressed || now < rollerForwardUntil;
        update(intakePressed, rollerRequested, shootPressed, blockerOpen, reverseRequested, rollerOnlyReverse, now);
    }

    /** Autonomous and calibration callers explicitly control collection duration and the shot trigger. */
    public void set(boolean intakeRequested, boolean shootPressed, boolean blockerOpen, boolean reverseRequested) {
        set(intakeRequested, intakeRequested, shootPressed, blockerOpen, reverseRequested);
    }

    /** Allows the intake roller to collect while the chute remains at idle power. */
    public void set(boolean chuteIntakeRequested, boolean rollerRequested, boolean shootPressed,
                    boolean blockerOpen, boolean reverseRequested) {
        manualReverseStartedAt = Double.NaN;
        update(chuteIntakeRequested, rollerRequested, shootPressed, blockerOpen, reverseRequested, false, Maths.time());
    }

    private void update(boolean intakeRequested, boolean rollerRequested, boolean shootPressed,
                        boolean blockerOpen, boolean reverseRequested, boolean rollerOnlyReverse, double now) {
        battery.update(now);
        if (!shootPressed) shotOpenedAt = Double.NaN;
        else if (blockerOpen && !Double.isFinite(shotOpenedAt)) shotOpenedAt = now;

        double rollerSign = RobotConfig.INTAKE_ROLLER_INVERT ? -1.0 : 1.0;
        double rollerFwd = rollerSign * Maths.clip(Math.abs(RobotConfig.INTAKE_ROLLER_POWER), 0.0, 1.0);
        double rollerRev = -rollerSign * Maths.clip(Math.abs(RobotConfig.INTAKE_ROLLER_REVERSE_POWER), 0.0, 1.0);
        double idleMag = Math.abs(RobotConfig.INTAKE_ROLLER_IDLE_REVERSE_POWER);
        double idleRoller = (idleReverseEnabled && idleMag > 1e-4)
                ? -rollerSign * Maths.clip(idleMag, 0.0, 1.0) : 0.0;

        double idleChute = chuteIdleEnabled ? Maths.clip(RobotConfig.INTAKE_IDLE_POWER, 0.0, 1.0) : 0.0;
        double targetChute;
        double targetRoller;
        boolean logFeed = false;
        if (reverseRequested) {
            targetChute = rollerOnlyReverse
                    ? Maths.clip(RobotConfig.INTAKE_MANUAL_REVERSE_CHUTE_FORWARD_POWER, 0.0, 1.0)
                    : -Maths.clip(Math.abs(RobotConfig.INTAKE_REVERSE_POWER), 0.0, 1.0);
            targetRoller = rollerRev;
            feedLogged = false;
        } else {
            if (shootPressed) {
                if (blockerOpen && !feedLogged) {
                    logFeed = true;
                    feedLogged = true;
                }
                targetChute = Maths.clip(RobotConfig.FEED_POWER, 0.0, 1.0);
            } else {
                feedLogged = false;
                if (intakeRequested) {
                    targetChute = Maths.clip(RobotConfig.INTAKE_POWER, 0.0, 1.0);
                } else {
                    targetChute = idleChute;
                }
            }

            if (Double.isFinite(shotOpenedAt)) {
                targetRoller = now - shotOpenedAt < Math.max(0.0, RobotConfig.INTAKE_ROLLER_SHOT_FORWARD_SECONDS)
                        ? rollerFwd : rollerRev;
            } else {
                targetRoller = rollerRequested ? rollerFwd : idleRoller;
            }
        }

        nominalPower = targetChute;
        double chuteDuty = battery.measured()
                ? compensateChutePower(targetChute, battery.volts(),
                        RobotConfig.CHUTE_NOMINAL_VOLTS, RobotConfig.ENABLE_CHUTE_VOLTAGE_COMP)
                : targetChute;
        if (logFeed) {
            RobotLog.ii("BioBuzzShot", "m-5 feed nom=%.2f duty=%.2f Vbat=%.2f",
                    targetChute, chuteDuty, battery.volts());
        }
        setPower(chuteDuty);
        setRollerPower(targetRoller);
    }

    public void stop() {
        ControlLoop.safeStop(RobotConfig.INTAKE, () -> motor.setPower(0));
        if (roller != null) {
            ControlLoop.safeStop(RobotConfig.INTAKE_ROLLER, () -> roller.setPower(0));
        }
        nominalPower = 0.0;
        power = 0.0;
        rollerPower = 0.0;
        lastIntakePressed = false;
        feedLogged = false;
        rollerForwardUntil = Double.NEGATIVE_INFINITY;
        manualReverseStartedAt = Double.NaN;
        shotOpenedAt = Double.NaN;
    }

    private void setPower(double next) {
        if (next == 0.0 ? power == 0.0 : Math.abs(power - next) < 1e-4) return;
        motor.setPower(next);
        power = next;
    }

    private void setRollerPower(double next) {
        if (roller == null || rollerPower == next) return;
        roller.setPower(next);
        rollerPower = next;
    }

    /** Paired FR / FL auxiliary servos. */
    public static final class TaskServos {
        private enum Position { INIT, HOME, LOWERED }

        private final Servo right, left;
        private Position position = Position.INIT;

        public TaskServos(HardwareMap map) {
            right = map.tryGet(Servo.class, RobotConfig.TASK_RIGHT_SERVO);
            left = map.tryGet(Servo.class, RobotConfig.TASK_LEFT_SERVO);
            if (right != null) right.setPosition(RobotConfig.FR_INIT);
            if (left != null) left.setPosition(RobotConfig.FL_INIT);
        }

        public void moveToInit() {
            if (right != null) right.setPosition(RobotConfig.FR_INIT);
            if (left != null) left.setPosition(RobotConfig.FL_INIT);
            position = Position.INIT;
        }

        public void moveToHome() {
            if (right != null) right.setPosition(RobotConfig.FR_HOME);
            if (left != null) left.setPosition(RobotConfig.FL_HOME);
            position = Position.HOME;
        }

        public void toggle() {
            setLowered(position != Position.LOWERED);
        }

        public void setLowered(boolean lowered) {
            apply(lowered ? Position.LOWERED : Position.HOME, false);
        }

        public void forceLowered(boolean lowered) {
            apply(lowered ? Position.LOWERED : Position.HOME, true);
        }

        private void apply(Position target, boolean force) {
            if (right == null && left == null) return;
            if (!force && position == target) return;
            boolean lowered = target == Position.LOWERED;
            if (right != null) ControlLoop.safeStop(RobotConfig.TASK_RIGHT_SERVO,
                    () -> right.setPosition(lowered ? RobotConfig.FR_OTHER : RobotConfig.FR_HOME));
            if (left != null) ControlLoop.safeStop(RobotConfig.TASK_LEFT_SERVO,
                    () -> left.setPosition(lowered ? RobotConfig.FL_OTHER : RobotConfig.FL_HOME));
            position = target;
            RobotLog.ii("BioBuzzAuto", "FR/FL %s -> %s", force ? "force" : "set", status());
        }

        public boolean configured() { return right != null && left != null; }

        public void relax() {
            if (right instanceof PwmControl) {
                ControlLoop.safeStop(RobotConfig.TASK_RIGHT_SERVO, ((PwmControl) right)::setPwmDisable);
            }
            if (left instanceof PwmControl) {
                ControlLoop.safeStop(RobotConfig.TASK_LEFT_SERVO, ((PwmControl) left)::setPwmDisable);
            }
        }

        public void stop() {
            relax();
        }

        public String status() {
            if (right == null && left == null) return "未配置 FR、FL";
            if (right == null) return "未配置 FR";
            if (left == null) return "未配置 FL";
            if (position == Position.INIT) return String.format("初始化 %.4f / %.4f", RobotConfig.FR_INIT, RobotConfig.FL_INIT);
            return position == Position.LOWERED
                    ? String.format("放下 %.4f / %.4f", RobotConfig.FR_OTHER, RobotConfig.FL_OTHER)
                    : String.format("收回 %.4f / %.4f", RobotConfig.FR_HOME, RobotConfig.FL_HOME);
        }
    }
}
