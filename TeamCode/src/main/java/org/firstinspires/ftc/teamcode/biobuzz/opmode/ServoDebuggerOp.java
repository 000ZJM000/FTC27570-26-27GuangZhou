package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.biobuzz.core.ControlLoop;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Universal gamepad servo debugger.
 * Automatically discovers EVERY Servo and CRServo in the active Robot Controller configuration,
 * never moves any servo until explicitly commanded, and supports precise step sizing,
 * smooth stick sweeping, bookmark delta measurement, PWM range switching, and PWM disable/relax.
 */
@TeleOp(name = "手柄舵机调试器 (全Config舵机)", group = "BIOBUZZ 诊断")
public final class ServoDebuggerOp extends LinearOpMode {
    private static final double[] STEP_SIZES = {0.001, 0.005, 0.010, 0.050, 0.100};
    private static final double HOLD_REPEAT_DELAY = 0.35;
    private static final double HOLD_REPEAT_PERIOD = 0.07;
    private static final double STICK_SLEW_RATE = 0.35; // units per second at full deflection

    private static final class ServoEntry {
        final String name;
        final boolean isCrServo;
        final Servo servo;
        final CRServo crServo;
        final PwmControl pwm;

        double value;
        boolean commanded;
        boolean pwmEnabled;
        boolean extendedRange;
        double bookmark = Double.NaN;

        ServoEntry(String name, Servo servo) {
            this.name = name;
            this.isCrServo = false;
            this.servo = servo;
            this.crServo = null;
            this.pwm = (servo instanceof PwmControl) ? (PwmControl) servo : null;
            this.value = 0.500;
        }

        ServoEntry(String name, CRServo crServo) {
            this.name = name;
            this.isCrServo = true;
            this.servo = null;
            this.crServo = crServo;
            this.pwm = (crServo instanceof PwmControl) ? (PwmControl) crServo : null;
            this.value = 0.000;
        }

        void applyValue(double next) {
            if (isCrServo) {
                value = Maths.clip(next, -1.0, 1.0);
                crServo.setPower(value);
                if (pwm != null && !pwmEnabled) pwm.setPwmEnable();
                pwmEnabled = true;
                commanded = true;
            } else {
                value = Maths.clip(next, 0.0, 1.0);
                servo.setPosition(value);
                if (pwm != null && !pwmEnabled) pwm.setPwmEnable();
                pwmEnabled = true;
                commanded = true;
            }
        }

        void togglePwm() {
            if (isCrServo) {
                value = 0.0;
                crServo.setPower(0.0);
                if (pwm != null) {
                    if (pwmEnabled) {
                        pwm.setPwmDisable();
                        pwmEnabled = false;
                    } else {
                        pwm.setPwmEnable();
                        pwmEnabled = true;
                    }
                }
                return;
            }
            if (pwm != null) {
                if (pwmEnabled) {
                    pwm.setPwmDisable();
                    pwmEnabled = false;
                } else {
                    servo.setPosition(value);
                    pwm.setPwmEnable();
                    pwmEnabled = true;
                    commanded = true;
                }
            } else {
                applyValue(value);
            }
        }

        void toggleRange() {
            if (pwm == null) return;
            extendedRange = !extendedRange;
            PwmControl.PwmRange range = extendedRange
                    ? new PwmControl.PwmRange(500.0, 2500.0, 20000.0)
                    : new PwmControl.PwmRange(600.0, 2400.0, 20000.0);
            try {
                pwm.setPwmRange(range);
            } catch (RuntimeException ignored) {
                // Some servo ports may keep fixed frame period.
            }
        }

        void relax() {
            if (isCrServo) {
                value = 0.0;
                ControlLoop.safeStop(name, () -> crServo.setPower(0.0));
                if (pwm != null) {
                    ControlLoop.safeStop(name, pwm::setPwmDisable);
                }
                pwmEnabled = false;
            } else if (pwm != null) {
                ControlLoop.safeStop(name, pwm::setPwmDisable);
                pwmEnabled = false;
            }
        }
    }

    @Override public void runOpMode() throws InterruptedException {
        List<ServoEntry> entries = discoverServos();
        int selected = 0;
        int stepIdx = 2; // 0.010 default
        String status = entries.isEmpty() ? "当前 Config 中未配置任何舵机" : "已安全加载，未下发位置前舵机保持原状/脱力";

        try {
            while (opModeInInit()) {
                telemetry.addLine("通用手柄舵机调试器（INIT 与 START 时不主动动作，安全防打齿）");
                telemetry.addData("已扫描 Config 舵机数", "%d 个", entries.size());
                if (!entries.isEmpty()) {
                    StringBuilder names = new StringBuilder();
                    for (int i = 0; i < entries.size(); i++) {
                        if (i > 0) names.append(", ");
                        names.append(entries.get(i).name);
                        if (entries.get(i).isCrServo) names.append("(CR)");
                    }
                    telemetry.addData("列表", names.toString());
                }
                telemetry.addLine("按 START 开始调试");
                telemetry.update();
                sleep(30);
            }
            if (isStopRequested() || entries.isEmpty()) return;

            Gamepad prev = new Gamepad(), curr = new Gamepad();
            prev.copy(gamepad1);
            HoldRepeater repLeft = new HoldRepeater(), repRight = new HoldRepeater();
            double lastTime = Maths.time();
            double nextDisplay = 0.0;

            while (opModeIsActive()) {
                double now = Maths.time();
                double dt = Maths.clip(now - lastTime, 0.001, 0.10);
                lastTime = now;
                curr.copy(gamepad1);

                if (pressed(curr.dpad_up, prev.dpad_up)) {
                    selected = (selected + entries.size() - 1) % entries.size();
                    status = "切换到 " + entries.get(selected).name;
                } else if (pressed(curr.dpad_down, prev.dpad_down)) {
                    selected = (selected + 1) % entries.size();
                    status = "切换到 " + entries.get(selected).name;
                }

                if (pressed(curr.left_bumper, prev.left_bumper)) {
                    stepIdx = Math.max(0, stepIdx - 1);
                }
                if (pressed(curr.right_bumper, prev.right_bumper)) {
                    stepIdx = Math.min(STEP_SIZES.length - 1, stepIdx + 1);
                }

                ServoEntry cur = entries.get(selected);
                double step = STEP_SIZES[stepIdx];

                double dpadDelta = 0.0;
                if (repLeft.step(curr.dpad_left, now)) dpadDelta -= step;
                if (repRight.step(curr.dpad_right, now)) dpadDelta += step;
                if (dpadDelta != 0.0) {
                    cur.applyValue(cur.value + dpadDelta);
                    status = String.format(Locale.ROOT, "%s -> %.4f", cur.name, cur.value);
                }

                double stickLeftY = deadbandStick(-curr.left_stick_y, 0.08);
                double stickRightX = deadbandStick(curr.right_stick_x, 0.08);
                double stickInput = Math.abs(stickLeftY) >= Math.abs(stickRightX) ? stickLeftY : stickRightX;
                if (stickInput != 0.0) {
                    cur.applyValue(cur.value + stickInput * STICK_SLEW_RATE * dt);
                    status = String.format(Locale.ROOT, "%s 连续扫掠 -> %.4f", cur.name, cur.value);
                }

                if (pressed(curr.a, prev.a)) {
                    double target = cur.isCrServo ? 0.000 : 0.500;
                    cur.applyValue(target);
                    status = String.format(Locale.ROOT, "%s 已回 %.3f", cur.name, target);
                }
                if (pressed(curr.x, prev.x)) {
                    cur.togglePwm();
                    status = cur.pwmEnabled ? cur.name + " PWM 已使能" : cur.name + " 已 PWM 脱力";
                }
                if (pressed(curr.y, prev.y)) {
                    if (cur.pwm != null) {
                        cur.toggleRange();
                        status = cur.name + " 脉宽切换为 " + (cur.extendedRange ? "500–2500 us" : "600–2400 us");
                    } else {
                        status = cur.name + " 不支持切换 PWM 脉宽范围";
                    }
                }
                if (pressed(curr.left_stick_button, prev.left_stick_button)) {
                    cur.bookmark = cur.value;
                    status = String.format(Locale.ROOT, "%s 已记录书签 %.4f", cur.name, cur.bookmark);
                }
                if (pressed(curr.b, prev.b)) {
                    for (ServoEntry e : entries) e.relax();
                    ControlLoop.disableAllServos(hardwareMap);
                    status = "全部舵机已安全脱力 / CR 归零";
                }

                if (now >= nextDisplay) {
                    nextDisplay = now + 0.08;
                    String typeStr = cur.isCrServo ? "CRServo 连续" : "Servo 位置";
                    String pwmStr = !cur.commanded && !cur.pwmEnabled ? "未下发"
                            : (cur.pwmEnabled ? "PWM 使能" : "已脱力");
                    String rangeStr = cur.pwm == null ? "固定" : (cur.extendedRange ? "500–2500us" : "600–2400us");
                    telemetry.addData("当前舵机", "[%d/%d] %s (%s)", selected + 1, entries.size(), cur.name, typeStr);
                    telemetry.addData("设定值 / 距中点 / 步进", "%.4f (%+.4f) | 步进 %.3f",
                            cur.value, cur.value - (cur.isCrServo ? 0.0 : 0.5), step);
                    if (Double.isFinite(cur.bookmark)) {
                        telemetry.addData("书签参考", "A=%.4f | Δ=%+.4f", cur.bookmark, cur.value - cur.bookmark);
                    }
                    telemetry.addData("输出状态 / 脉宽", "%s | %s", pwmStr, rangeStr);
                    telemetry.addData("操作提示", status);
                    telemetry.addLine("—— Config 全舵机总览 ——");
                    for (int i = 0; i < entries.size(); i++) {
                        ServoEntry e = entries.get(i);
                        String prefix = (i == selected) ? "▶ " : "  ";
                        String state = !e.commanded && !e.pwmEnabled ? "待命"
                                : (e.pwmEnabled ? String.format(Locale.ROOT, "%.4f", e.value) : "脱力");
                        telemetry.addData(prefix + e.name, "%s (%s)", state, e.isCrServo ? "CR" : "Servo");
                    }
                    telemetry.addLine("上/下 选舵机 | 左/右 按步进调(可长按) | LB/RB 换步进(0.001~0.1)");
                    telemetry.addLine("左摇杆上/右摇杆横 连续慢扫 | A 回0.5(CR归0) | X 单颗脱力/使能 | Y 切脉宽 | L3 记书签 | B 全部脱力");
                    telemetry.update();
                }

                prev.copy(curr);
                sleep(15);
            }
        } finally {
            for (ServoEntry e : entries) {
                e.relax();
            }
            ControlLoop.disableAllServos(hardwareMap);
        }
    }

    private List<ServoEntry> discoverServos() {
        TreeMap<String, ServoEntry> sorted = new TreeMap<>();
        for (Map.Entry<String, Servo> entry : hardwareMap.servo.entrySet()) {
            sorted.put("S:" + entry.getKey(), new ServoEntry(entry.getKey(), entry.getValue()));
        }
        for (Map.Entry<String, CRServo> entry : hardwareMap.crservo.entrySet()) {
            sorted.put("C:" + entry.getKey(), new ServoEntry(entry.getKey(), entry.getValue()));
        }
        return new ArrayList<>(sorted.values());
    }

    private static boolean pressed(boolean curr, boolean prev) {
        return curr && !prev;
    }

    private static double deadbandStick(double val, double db) {
        double abs = Math.abs(val);
        if (abs <= db) return 0.0;
        return Math.copySign((abs - db) / (1.0 - db), val);
    }

    private static final class HoldRepeater {
        private boolean holding;
        private double pressedAt;
        private double nextRepeatAt;

        boolean step(boolean down, double now) {
            if (!down) {
                holding = false;
                return false;
            }
            if (!holding) {
                holding = true;
                pressedAt = now;
                nextRepeatAt = now + HOLD_REPEAT_DELAY;
                return true;
            }
            if (now >= nextRepeatAt && now >= pressedAt + HOLD_REPEAT_DELAY) {
                nextRepeatAt = now + HOLD_REPEAT_PERIOD;
                return true;
            }
            return false;
        }
    }
}
