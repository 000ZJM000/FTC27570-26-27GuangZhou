package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.ControlLoop;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

/**
 * Dual-motor intake/feed subsystem (m-5 main feed/intake + m-6 intake roller) plus FR/FL task servos.
 * Default target power is 0.8, and m-5 applies a configurable 1.0s startup ramp when spinning up.
 */
public final class Intake {
    private final DcMotor motor;
    private final DcMotor roller;
    private boolean idleReverseEnabled = true;
    private double power;
    private double rollerPower;
    private double lastUpdateTime = Maths.time();
    private boolean lastIntakePressed;
    private double rollerForwardUntil = Double.NEGATIVE_INFINITY;
    private double shotOpenedAt = Double.NaN;

    public Intake(HardwareMap map) {
        motor = map.get(DcMotor.class, RobotConfig.INTAKE);
        configureMotor(motor, RobotConfig.INTAKE_DIRECTION);
        roller = map.tryGet(DcMotor.class, RobotConfig.INTAKE_ROLLER);
        if (roller != null) {
            configureMotor(roller, RobotConfig.INTAKE_ROLLER_DIRECTION);
        }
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

    public boolean readyToFeed() {
        return power >= 0.0;
    }

    public double rollerPower() { return rollerPower; }

    public boolean rollerForward() {
        return RobotConfig.INTAKE_ROLLER_INVERT ? rollerPower < 0.0 : rollerPower > 0.0;
    }

    /** Manual LB starts a minimum roller run; the chute still follows the live LB input. */
    public void setManual(boolean intakePressed, boolean shootPressed, boolean blockerOpen, boolean reverseRequested) {
        double now = Maths.time();
        if (intakePressed && !lastIntakePressed) {
            rollerForwardUntil = now + Math.max(0.0, RobotConfig.INTAKE_ROLLER_HOLD_SECONDS);
        }
        lastIntakePressed = intakePressed;
        if (reverseRequested) rollerForwardUntil = Double.NEGATIVE_INFINITY;
        boolean rollerRequested = intakePressed || now < rollerForwardUntil;
        update(intakePressed, rollerRequested, shootPressed, blockerOpen, reverseRequested, now);
    }

    /** Autonomous and calibration callers explicitly control collection duration and the shot trigger. */
    public void set(boolean intakeRequested, boolean shootPressed, boolean blockerOpen, boolean reverseRequested) {
        update(intakeRequested, intakeRequested, shootPressed, blockerOpen, reverseRequested, Maths.time());
    }

    private void update(boolean intakeRequested, boolean rollerRequested, boolean shootPressed,
                        boolean blockerOpen, boolean reverseRequested, double now) {
        double dt = Maths.clip(now - lastUpdateTime, 0.0, 0.25);
        lastUpdateTime = now;

        if (!shootPressed) shotOpenedAt = Double.NaN;
        else if (blockerOpen && !Double.isFinite(shotOpenedAt)) shotOpenedAt = now;

        double rollerSign = RobotConfig.INTAKE_ROLLER_INVERT ? -1.0 : 1.0;
        double rollerFwd = rollerSign * Maths.clip(Math.abs(RobotConfig.INTAKE_ROLLER_POWER), 0.0, 1.0);
        double rollerRev = -rollerSign * Maths.clip(Math.abs(RobotConfig.INTAKE_ROLLER_REVERSE_POWER), 0.0, 1.0);
        double idleRoller = idleReverseEnabled
                ? -rollerSign * Maths.clip(Math.abs(RobotConfig.INTAKE_ROLLER_IDLE_REVERSE_POWER), 0.0, 1.0) : 0.0;

        double targetChute;
        double targetRoller;
        if (reverseRequested) {
            targetChute = -Maths.clip(Math.abs(RobotConfig.INTAKE_REVERSE_POWER), 0.0, 1.0);
            targetRoller = rollerRev;
        } else {
            if (blockerOpen && shootPressed) {
                if (power <= 0.0) RobotLog.ii("BioBuzzShot", "m-5 feed ramping toward %.2f", RobotConfig.FEED_POWER);
                targetChute = Maths.clip(RobotConfig.FEED_POWER, 0.0, 1.0);
            } else if (intakeRequested && !shootPressed) {
                targetChute = Maths.clip(RobotConfig.INTAKE_POWER, 0.0, 1.0);
            } else {
                targetChute = 0.0;
            }

            if (Double.isFinite(shotOpenedAt)) {
                targetRoller = now - shotOpenedAt < Math.max(0.0, RobotConfig.INTAKE_ROLLER_SHOT_FORWARD_SECONDS)
                        ? rollerFwd : rollerRev;
            } else {
                targetRoller = rollerRequested ? rollerFwd : idleRoller;
            }
        }

        double nextPower = computeRampedChutePower(power, targetChute, dt, RobotConfig.INTAKE_RAMP_SECONDS);
        setPower(nextPower);
        setRollerPower(targetRoller);
    }

    /** Pure helper: 1.0s startup ramp on m-5 chute motor when accelerating; instant 0 on stop. */
    public static double computeRampedChutePower(double current, double target, double dt, double rampSeconds) {
        if (target == 0.0) return 0.0;
        if (rampSeconds <= 1e-3) return target;
        double base = (current * target < 0.0) ? 0.0 : current;
        double maxStep = Math.abs(target) * (Math.max(0.0, dt) / rampSeconds);
        double diff = target - base;
        if (Math.abs(diff) <= maxStep) return target;
        return base + Math.copySign(maxStep, diff);
    }

    public void stop() {
        ControlLoop.safeStop(RobotConfig.INTAKE, () -> motor.setPower(0));
        if (roller != null) {
            ControlLoop.safeStop(RobotConfig.INTAKE_ROLLER, () -> roller.setPower(0));
        }
        power = 0.0;
        rollerPower = 0.0;
        lastUpdateTime = Maths.time();
        lastIntakePressed = false;
        rollerForwardUntil = Double.NEGATIVE_INFINITY;
        shotOpenedAt = Double.NaN;
    }

    private void setPower(double next) {
        if (power == next) return;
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
            if (position == Position.INIT) return String.format("初始化 %.3f / %.3f", RobotConfig.FR_INIT, RobotConfig.FL_INIT);
            return position == Position.LOWERED
                    ? String.format("放下 %.2f / %.2f", RobotConfig.FR_OTHER, RobotConfig.FL_OTHER)
                    : String.format("收回 %.2f / %.3f", RobotConfig.FR_HOME, RobotConfig.FL_HOME);
        }
    }
}
