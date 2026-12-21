package org.firstinspires.ftc.teamcode.biobuzz.calibration;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.ControlLoop;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.VelocityRampLimiter;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretServoDrive;

import java.util.Arrays;
import java.util.Locale;

/**
 * 01 云台舵机零点校准 (4× BYNX ULTRA positional servos, ST1..ST4):
 * - Automatically loads any previous calibration (displays old values instead of resetting to zero)
 * - Supports jumping directly to or skipping any step from a main step menu
 * - Center 0.50 / phi = 0 is Straight FORWARD (正前)
 * Steps:
 *   1: +-0.01 coarse meshing
 *   2: Backlash left/right touch centering -> centerPos
 *   3: Per-servo polarity test (other 3 PWM-disabled)
 *   4: Synchronized 5-point landmark calibration (正前 / 偏左正后 / 最左 / 偏右正后 / 最右)
 *   5: 420-deg live rotation & 80% / 0.30s velocity-ramp test
 */
@TeleOp(name = "01 云台舵机零点校准", group = "BIOBUZZ 自测")
public final class TurretZeroCalibrationOpMode extends CalibrationOp {
    private static final double HOLD_REPEAT_DELAY = 0.40;
    private static final double HOLD_REPEAT_PERIOD = 0.08;
    private static final double POLARITY_PULSE_DELTA = 0.045;

    private TurretServoConfig savedConfig;
    private String outcome = "未完成";

    @Override String intro() {
        return "4×BYNX ULTRA 云台零点校准（0.50 = 正前）：自动读取已有参数（兼容 v4 无缝迁移），支持跳步或直测旋转。";
    }

    @Override void calibrate() throws InterruptedException {
        TurretServoConfig cfg = TurretServoConfig.load(store);
        TurretServoDrive drive = new TurretServoDrive(hardwareMap, cfg);
        if (!drive.hasHardware()) {
            outcome = "未检测到任何 ST1..ST4 云台舵机";
            telemetry.log().add(outcome);
            return;
        }

        double[] rawPos = new double[TurretServoConfig.COUNT];
        double[] leftTouch = new double[TurretServoConfig.COUNT];
        double[] rightTouch = new double[TurretServoConfig.COUNT];
        double[] centerPos = new double[TurretServoConfig.COUNT];
        double[] backlash = new double[TurretServoConfig.COUNT];
        int[] polarity = new int[TurretServoConfig.COUNT];
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            TurretServoConfig.ServoCalib sc = cfg.servos[i];
            rawPos[i] = sc.centerPos;
            centerPos[i] = sc.centerPos;
            backlash[i] = sc.backlashPos;
            polarity[i] = sc.polarity;
            leftTouch[i] = cfg.step2Done ? sc.leftTouchPos : Double.NaN;
            rightTouch[i] = cfg.step2Done ? sc.rightTouchPos : Double.NaN;
        }

        int menuIdx = !cfg.step2Done ? 0 : !cfg.step3Done ? 2 : !cfg.step4Done ? 3 : 4;
        String menuMsg = cfg.calibrated
                ? "已加载上次保存的零点参数（可任选步骤微调或按第5步测旋转）"
                : "首次校准：建议按 1 → 2 → 3 → 4 → 5 依次进行";

        try {
            while (active()) {
                int choice = showMainMenu(cfg, drive, centerPos, polarity, menuIdx, menuMsg);
                if (choice < 0) {
                    if (cfg.isValid()) {
                        cfg.calibrated = cfg.step4Done;
                        savedConfig = cfg.copy();
                    }
                    outcome = "已退出（舵机已全部脱力）";
                    return;
                }
                menuIdx = choice;

                if (choice == 0) {
                    int next = runStep1CoarseMesh(drive, cfg, rawPos);
                    if (next == 1) {
                        choice = 1;
                    } else if (next < 0) {
                        return;
                    } else {
                        menuMsg = "已返回主菜单";
                        drive.disableAll();
                        continue;
                    }
                }
                if (choice == 1) {
                    int next = runStep2BacklashCenter(drive, cfg, rawPos, leftTouch, rightTouch, centerPos, backlash);
                    syncServoCalibsIntoConfig(cfg, drive, leftTouch, rightTouch, centerPos, backlash, polarity);
                    if (next == 1) {
                        cfg.step2Done = true;
                        cfg.save(store);
                        choice = 2;
                    } else if (next < 0) {
                        return;
                    } else {
                        cfg.save(store);
                        menuMsg = "第 2 步进度已保存";
                        drive.disableAll();
                        continue;
                    }
                }
                if (choice == 2) {
                    int next = runStep3PolarityTest(drive, cfg, centerPos, polarity);
                    syncServoCalibsIntoConfig(cfg, drive, leftTouch, rightTouch, centerPos, backlash, polarity);
                    if (next == 1) {
                        cfg.step3Done = true;
                        cfg.save(store);
                        choice = 3;
                    } else if (next < 0) {
                        return;
                    } else {
                        cfg.save(store);
                        menuMsg = "第 3 步旋向进度已保存";
                        drive.disableAll();
                        continue;
                    }
                }
                if (choice == 3) {
                    syncServoCalibsIntoConfig(cfg, drive, leftTouch, rightTouch, centerPos, backlash, polarity);
                    drive.setConfig(cfg);
                    int next = runStep4Landmarks(drive, cfg);
                    if (next == 1) {
                        cfg.step4Done = true;
                        cfg.calibrated = cfg.isValid();
                        if (cfg.calibrated && cfg.save(store)) {
                            savedConfig = cfg.copy();
                            menuMsg = "五点行程标定已保存！可直接按 A 测试旋转";
                            menuIdx = 4;
                            RobotLog.ii("BioBuzzTurret",
                                    "01 saved: uFront=%.4f uRearL=%.4f uLeft=%.4f uRearR=%.4f uRight=%.4f",
                                    cfg.uFront, cfg.uRearLeft, cfg.uLeftLimit, cfg.uRearRight, cfg.uRightLimit);
                            choice = 4;
                        } else {
                            menuMsg = "五点校验未通过或写入失败，请重测第 4 步";
                            drive.disableAll();
                            continue;
                        }
                    } else if (next < 0) {
                        return;
                    } else {
                        menuMsg = "已返回主菜单";
                        drive.disableAll();
                        continue;
                    }
                }
                if (choice == 4) {
                    if (!cfg.isValid()) {
                        menuMsg = "五点参数尚不完整，请先完成第 4 步";
                        menuIdx = 3;
                        continue;
                    }
                    syncServoCalibsIntoConfig(cfg, drive, leftTouch, rightTouch, centerPos, backlash, polarity);
                    drive.setConfig(cfg);
                    runStep5RotationTest(drive, cfg);
                    drive.disableAll();
                    menuMsg = "旋转测试结束（舵机已脱力）";
                    continue;
                }
                if (choice == 5) {
                    syncServoCalibsIntoConfig(cfg, drive, leftTouch, rightTouch, centerPos, backlash, polarity);
                    cfg.calibrated = cfg.isValid() && cfg.step4Done;
                    boolean ok = cfg.save(store);
                    savedConfig = cfg.copy();
                    outcome = ok
                            ? String.format(Locale.ROOT,
                            "校准已保存至 %s（总行程 %.1f°：%.1f° .. %.1f°）",
                            CalibrationStore.TURRET_SERVO_CALIB_FILE,
                            Math.toDegrees(cfg.totalSpanRad()),
                            Math.toDegrees(cfg.phiRightMinRad()),
                            Math.toDegrees(cfg.phiLeftMaxRad()))
                            : "保存失败，请重试";
                    return;
                }
            }
        } finally {
            drive.disableAll();
            ControlLoop.disableAllServos(hardwareMap);
        }
    }

    @Override void showResults() {
        telemetry.addData("校准结果", outcome);
        if (savedConfig != null) {
            telemetry.addData("五点偏移 u", "右极 %.4f | 右后 %.4f | 正前 %.4f | 左后 %.4f | 左极 %.4f",
                    savedConfig.uRightLimit, savedConfig.uRearRight, savedConfig.uFront,
                    savedConfig.uRearLeft, savedConfig.uLeftLimit);
            for (int i = 0; i < TurretServoConfig.COUNT; i++) {
                TurretServoConfig.ServoCalib s = savedConfig.servos[i];
                telemetry.addData(s.name, s.enabled
                        ? String.format(Locale.ROOT, "中位 %.4f | 齿隙 %.4f | 极性 %+d",
                        s.centerPos, s.backlashPos, s.polarity)
                        : "未配置");
            }
        }
    }

    private int showMainMenu(TurretServoConfig cfg, TurretServoDrive drive,
                             double[] centerPos, int[] polarity,
                             int selected, String notice) throws InterruptedException {
        final String[] items = {
                "1. 齿轮啮合粗调 (±0.01，初次装齿)",
                "2. 齿隙左右对中 (测物理中位 centerPos)" + (cfg.step2Done ? " [已标]" : " [未标]"),
                "3. 单颗测旋向 (其余脱力，测 polarity)" + (cfg.step3Done ? " [已标]" : " [未标]"),
                "4. 五点行程标定 (0.50 = 正前)" + (cfg.step4Done ? " [已标]" : " [未标]"),
                "5. 420° 云台旋转测试 (连续扫掠 + ±90°斜坡)",
                "6. 保存当前配置并退出 (舵机脱力)"
        };
        int cur = Math.max(0, Math.min(selected, items.length - 1));
        Gamepad prev = new Gamepad(), curr = new Gamepad();
        waitButtonRelease();
        prev.copy(gamepad1);

        while (active()) {
            curr.copy(gamepad1);
            if (pressed(curr.b, prev.b)) return -1;
            if (pressed(curr.dpad_up, prev.dpad_up)) cur = (cur + items.length - 1) % items.length;
            if (pressed(curr.dpad_down, prev.dpad_down)) cur = (cur + 1) % items.length;
            if (pressed(curr.a, prev.a)) return cur;

            telemetry.addLine("【01 云台舵机零点校准 — 步骤选择（支持跳步）】");
            telemetry.addData("提示", notice);
            for (int i = 0; i < items.length; i++) {
                telemetry.addLine((i == cur ? "▶ " : "  ") + items[i]);
            }
            telemetry.addLine("—— 当前已加载参数（不会清零） ——");
            for (int i = 0; i < TurretServoConfig.COUNT; i++) {
                if (!drive.isConfigured(i)) continue;
                telemetry.addData(RobotConfig.TURRET_SERVOS[i], "中位 %.4f | 极性 %+d | 齿隙 %.4f",
                        centerPos[i], polarity[i], cfg.servos[i].backlashPos);
            }
            telemetry.addData("五点 u (前=0)", "右极%.4f | 右后%.4f | 正前%.4f | 左后%.4f | 左极%.4f",
                    cfg.uRightLimit, cfg.uRearRight, cfg.uFront, cfg.uRearLeft, cfg.uLeftLimit);
            telemetry.addLine("方向键上/下 选步骤 | A 进入该步 | B 直接脱力退出");
            telemetry.update();
            tickLights();
            prev.copy(curr);
            sleep(20);
        }
        return -1;
    }

    /** Returns 1 to advance to Step 2, 0 to return to Menu, -1 on abort. */
    private int runStep1CoarseMesh(TurretServoDrive drive, TurretServoConfig cfg, double[] rawPos)
            throws InterruptedException {
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (drive.isConfigured(i)) drive.writeSingleRawPosition(i, rawPos[i]);
        }
        int activeIdx = firstConfiguredIndex(drive);
        Gamepad prev = new Gamepad(), curr = new Gamepad();
        waitButtonRelease();
        prev.copy(gamepad1);

        while (active()) {
            curr.copy(gamepad1);
            if (pressed(curr.b, prev.b)) return -1;
            if (pressed(curr.left_stick_button, prev.left_stick_button)) return 0;
            if (pressed(curr.a, prev.a)) return 1;

            if (pressed(curr.x, prev.x) || pressed(curr.dpad_down, prev.dpad_down)) {
                activeIdx = nextConfiguredIndex(drive, activeIdx, 1);
            } else if (pressed(curr.dpad_up, prev.dpad_up)) {
                activeIdx = nextConfiguredIndex(drive, activeIdx, -1);
            }
            if (pressed(curr.y, prev.y)) {
                rawPos[activeIdx] = 0.500;
                drive.writeSingleRawPosition(activeIdx, rawPos[activeIdx]);
            }
            if (pressed(curr.right_stick_button, prev.right_stick_button)) {
                for (int i = 0; i < TurretServoConfig.COUNT; i++) {
                    if (drive.isConfigured(i)) {
                        rawPos[i] = 0.500;
                        drive.writeSingleRawPosition(i, 0.500);
                    }
                }
            }

            double step = 0.0;
            if (pressed(curr.dpad_left, prev.dpad_left)) step -= 0.01;
            if (pressed(curr.dpad_right, prev.dpad_right)) step += 0.01;
            if (pressed(curr.left_bumper, prev.left_bumper)) step -= 0.002;
            if (pressed(curr.right_bumper, prev.right_bumper)) step += 0.002;
            if (step != 0.0) {
                rawPos[activeIdx] = Maths.clip(rawPos[activeIdx] + step, 0.05, 0.95);
                drive.writeSingleRawPosition(activeIdx, rawPos[activeIdx]);
            }

            telemetry.addLine("【第 1/5 步】齿轮啮合粗调（已保持上次位置或 0.500）");
            telemetry.addData("当前操作舵机", "%s  位置 %.3f (距0.5: %+.3f)",
                    RobotConfig.TURRET_SERVOS[activeIdx], rawPos[activeIdx], rawPos[activeIdx] - 0.500);
            showAllServosLine(drive, rawPos, activeIdx);
            telemetry.addLine("左/右 ±0.01 | LB/RB ±0.002 | X 或 上/下 切舵机 | Y 单颗归0.5 | R3 四颗全归0.5");
            telemetry.addLine("A 继续第 2 步 | L3 返回步骤菜单 | B 退出");
            telemetry.update();
            tickLights();
            prev.copy(curr);
            sleep(20);
        }
        return -1;
    }

    /** Returns 1 to advance to Step 3, 0 to return to Menu, -1 on abort. */
    private int runStep2BacklashCenter(TurretServoDrive drive, TurretServoConfig cfg, double[] rawPos,
                                       double[] leftTouch, double[] rightTouch,
                                       double[] centerPos, double[] backlash) throws InterruptedException {
        int activeIdx = firstConfiguredIndex(drive);
        boolean otherFree = false;
        String warning = "";
        Gamepad prev = new Gamepad(), curr = new Gamepad();
        HoldRepeater repeatLeft = new HoldRepeater(), repeatRight = new HoldRepeater();

        waitButtonRelease();
        prev.copy(gamepad1);
        applyStep2DriveMode(drive, activeIdx, rawPos, otherFree);

        while (active()) {
            double now = Maths.time();
            curr.copy(gamepad1);
            if (pressed(curr.b, prev.b)) return -1;
            if (pressed(curr.left_stick_button, prev.left_stick_button)) return 0;

            if (pressed(curr.back, prev.back)) {
                otherFree = !otherFree;
                applyStep2DriveMode(drive, activeIdx, rawPos, otherFree);
            }

            if (pressed(curr.dpad_down, prev.dpad_down) || pressed(curr.dpad_up, prev.dpad_up)) {
                int oldIdx = activeIdx;
                if (Double.isFinite(leftTouch[oldIdx]) && Double.isFinite(rightTouch[oldIdx])) {
                    rawPos[oldIdx] = centerPos[oldIdx];
                }
                int dir = pressed(curr.dpad_down, prev.dpad_down) ? 1 : -1;
                activeIdx = nextConfiguredIndex(drive, activeIdx, dir);
                applyStep2DriveMode(drive, activeIdx, rawPos, otherFree);
                warning = "";
            }

            double delta = 0.0;
            if (repeatLeft.step(curr.dpad_left, now)) delta -= 0.001;
            if (repeatRight.step(curr.dpad_right, now)) delta += 0.001;
            if (pressed(curr.left_bumper, prev.left_bumper)) delta -= 0.005;
            if (pressed(curr.right_bumper, prev.right_bumper)) delta += 0.005;
            if (delta != 0.0) {
                rawPos[activeIdx] = Maths.clip(rawPos[activeIdx] + delta, 0.02, 0.98);
                drive.writeSingleRawPosition(activeIdx, rawPos[activeIdx]);
            }

            if (pressed(curr.x, prev.x)) {
                leftTouch[activeIdx] = rawPos[activeIdx];
                updateCenter(activeIdx, leftTouch, rightTouch, centerPos, backlash);
                warning = "";
            }
            if (pressed(curr.y, prev.y)) {
                rightTouch[activeIdx] = rawPos[activeIdx];
                updateCenter(activeIdx, leftTouch, rightTouch, centerPos, backlash);
                warning = "";
            }
            if (pressed(curr.right_stick_button, prev.right_stick_button)
                    && Double.isFinite(leftTouch[activeIdx]) && Double.isFinite(rightTouch[activeIdx])) {
                rawPos[activeIdx] = centerPos[activeIdx];
                drive.writeSingleRawPosition(activeIdx, rawPos[activeIdx]);
            }

            if (pressed(curr.a, prev.a)) {
                String missing = missingTouchList(drive, leftTouch, rightTouch);
                if (missing.isEmpty()) {
                    for (int i = 0; i < TurretServoConfig.COUNT; i++) {
                        if (drive.isConfigured(i)) rawPos[i] = centerPos[i];
                    }
                    return 1;
                }
                warning = "尚缺左右贴合记录：" + missing;
            }

            telemetry.addLine("【第 2/5 步】齿隙左右对中（已加载旧值，可按需复测或直按 A 继续）");
            telemetry.addData("当前舵机", "%s  位置 %.4f | 其余三颗：%s",
                    RobotConfig.TURRET_SERVOS[activeIdx], rawPos[activeIdx],
                    otherFree ? "PWM 脱力 (Back 切换)" : "锁定当前位置 (Back 切换)");
            if (!warning.isEmpty()) telemetry.addLine(warning);
            for (int i = 0; i < TurretServoConfig.COUNT; i++) {
                if (!drive.isConfigured(i)) continue;
                String mark = (i == activeIdx) ? "▶ " : "  ";
                String lt = Double.isFinite(leftTouch[i]) ? String.format(Locale.ROOT, "%.4f", leftTouch[i]) : "—";
                String rt = Double.isFinite(rightTouch[i]) ? String.format(Locale.ROOT, "%.4f", rightTouch[i]) : "—";
                String ct = (Double.isFinite(leftTouch[i]) && Double.isFinite(rightTouch[i]))
                        ? String.format(Locale.ROOT, "中位 %.4f (隙 %.4f)", centerPos[i], backlash[i])
                        : "待标定";
                telemetry.addData(mark + RobotConfig.TURRET_SERVOS[i],
                        "当前 %.4f | 左 %s / 右 %s | %s", rawPos[i], lt, rt, ct);
            }
            telemetry.addLine("左/右 ±0.001 | LB/RB ±0.005 | X 左贴 | Y 右贴 | R3 回中位 | 上/下 切舵机");
            telemetry.addLine("A 保存并进第 3 步 | L3 保存并返回菜单 | B 退出");
            telemetry.update();
            tickLights();
            prev.copy(curr);
            sleep(15);
        }
        return -1;
    }

    /** Returns 1 to advance to Step 4, 0 to return to Menu, -1 on abort. */
    private int runStep3PolarityTest(TurretServoDrive drive, TurretServoConfig cfg,
                                     double[] centerPos, int[] polarity) throws InterruptedException {
        drive.holdRawPositionsExcept(0, centerPos);
        waitSeconds(0.25);
        Gamepad prev = new Gamepad(), curr = new Gamepad();
        waitButtonRelease();
        prev.copy(gamepad1);

        for (int idx = 0; idx < TurretServoConfig.COUNT; idx++) {
            if (!drive.isConfigured(idx)) continue;
            double center = centerPos[idx];
            double delta = center <= 0.85 ? POLARITY_PULSE_DELTA : -POLARITY_PULSE_DELTA;

            drive.enableSingleAt(idx, center);
            waitSeconds(0.20);
            if (!playPolarityPulse(drive, idx, center, delta)) return -1;

            boolean decided = false;
            prev.copy(gamepad1);
            while (active() && !decided) {
                curr.copy(gamepad1);
                if (pressed(curr.b, prev.b)) return -1;
                if (pressed(curr.left_stick_button, prev.left_stick_button)) return 0;
                if (pressed(curr.a, prev.a) && cfg.step3Done) {
                    decided = true;
                    break;
                }
                if (pressed(curr.y, prev.y)) {
                    if (!playPolarityPulse(drive, idx, center, delta)) return -1;
                    prev.copy(gamepad1);
                    continue;
                }
                if (pressed(curr.dpad_left, prev.dpad_left)) {
                    polarity[idx] = delta > 0 ? 1 : -1;
                    decided = true;
                } else if (pressed(curr.dpad_right, prev.dpad_right)) {
                    polarity[idx] = delta > 0 ? -1 : 1;
                    decided = true;
                }
                telemetry.addLine(String.format(Locale.ROOT,
                        "【第 3/5 步】测试 %s 旋向（其余 3 颗已 PWM 脱力 | 已有极性: %+d）",
                        RobotConfig.TURRET_SERVOS[idx], polarity[idx]));
                telemetry.addData("测试动作", "中位 %.4f → %.4f → 回到 %.4f", center, center + delta, center);
                telemetry.addLine("方向键左 = 去程云台向左/逆时针转 | 方向键右 = 去程向右/顺时针转");
                telemetry.addLine((cfg.step3Done ? "A 沿用旧极性直接下一颗 | " : "") + "Y 重演 | L3 返回菜单 | B 取消");
                telemetry.update();
                tickLights();
                prev.copy(curr);
                sleep(20);
            }
            if (!decided) return -1;
            telemetry.log().add("%s 旋向记为 %+d (中位 %.4f)", RobotConfig.TURRET_SERVOS[idx], polarity[idx], center);
        }
        return 1;
    }

    /**
     * Step 4: Synchronized 5-point landmark calibration with 0.50 = Straight FORWARD (正前).
     * Pre-loads previously saved landmarks so operator sees old calibration and can tweak from there.
     * Returns 1 when all 5 confirmed, 0 to return to Menu, -1 on abort.
     */
    private int runStep4Landmarks(TurretServoDrive drive, TurretServoConfig cfg) throws InterruptedException {
        final String[] names = {
                "1/5 正前中位 (0°)",
                "2/5 偏左极限的正后 (+180°)",
                "3/5 最左极限 (约 +210°)",
                "4/5 偏右极限的正后 (-180°)",
                "5/5 最右极限 (约 -210°)"
        };
        double[] bounds = cfg.safeLogicalUBounds();
        double uMin = bounds[0], uMax = bounds[1];
        double[] marks = {
                cfg.uFront,
                cfg.uRearLeft,
                cfg.uLeftLimit,
                cfg.uRearRight,
                cfg.uRightLimit
        };
        boolean[] recorded = {
                cfg.step4Done, cfg.step4Done, cfg.step4Done, cfg.step4Done, cfg.step4Done
        };

        drive.enableAllAtLogicalU(marks[0]);
        double currentU = marks[0];
        int step = 0;
        String warning = "";

        Gamepad prev = new Gamepad(), curr = new Gamepad();
        HoldRepeater repeatLeft = new HoldRepeater(), repeatRight = new HoldRepeater();
        waitButtonRelease();
        prev.copy(gamepad1);

        boolean needAutoMove = true;
        double lastLoop = Maths.time();
        while (active() && step < 5) {
            if (needAutoMove) {
                double initU = recorded[step] ? marks[step] : approxLandmarkU(step, marks);
                double targetU = Maths.clip(initU, uMin, uMax);
                double moveSec = Maths.clip(Math.abs(targetU - currentU) / 0.42, 0.25, 1.40);
                if (!smoothMoveLogicalU(drive, currentU, targetU, moveSec, names[step])) return -1;
                currentU = targetU;
                needAutoMove = false;
                lastLoop = Maths.time();
                prev.copy(gamepad1);
            }

            double now = Maths.time();
            double dt = Maths.clip(now - lastLoop, 0.005, 0.10);
            lastLoop = now;
            curr.copy(gamepad1);
            if (pressed(curr.b, prev.b)) return -1;
            if (pressed(curr.left_stick_button, prev.left_stick_button)) return 0;

            if (pressed(curr.x, prev.x) && step > 0) {
                step--;
                needAutoMove = true;
                warning = "";
                prev.copy(curr);
                continue;
            }
            if (pressed(curr.y, prev.y)) {
                double approxU = Maths.clip(approxLandmarkU(step, marks), uMin, uMax);
                double moveSec = Maths.clip(Math.abs(approxU - currentU) / 0.42, 0.20, 1.20);
                if (!smoothMoveLogicalU(drive, currentU, approxU, moveSec, names[step] + " 回理论初值")) return -1;
                currentU = approxU;
                prev.copy(curr);
                continue;
            }

            double deltaU = 0.0;
            if (repeatLeft.step(curr.dpad_left, now)) deltaU += 0.001;
            if (repeatRight.step(curr.dpad_right, now)) deltaU -= 0.001;
            if (pressed(curr.left_bumper, prev.left_bumper)) deltaU += 0.005;
            if (pressed(curr.right_bumper, prev.right_bumper)) deltaU -= 0.005;
            double stick = Maths.deadband(-curr.right_stick_x);
            if (stick != 0.0) deltaU += stick * 0.14 * dt;
            if (deltaU != 0.0) {
                currentU = Maths.clip(currentU + deltaU, uMin, uMax);
                drive.writeSynchronized(currentU);
                warning = "";
            }

            if (pressed(curr.a, prev.a)) {
                String check = validateLandmark(step, currentU, marks);
                if (check == null) {
                    marks[step] = currentU;
                    recorded[step] = true;
                    warning = "";
                    step++;
                    needAutoMove = step < 5;
                    prev.copy(curr);
                    continue;
                }
                warning = check;
            }

            telemetry.addLine("【第 4/5 步】五点标定（0.50 = 正前 | 已加载旧值可微调）");
            telemetry.addData("当前标定点", "%s (旧值 %+.4f)", names[step], marks[step]);
            telemetry.addData("同步偏移 u / 约估转角", "%+.4f  (约 %+.1f° 相对正前)",
                    currentU, currentU * RobotConfig.TURRET_FULL_STROKE_DEG);
            if (!warning.isEmpty()) telemetry.addLine(warning);
            telemetry.addData("各舵机输出", Arrays.toString(formatPositions(drive.lastPositions())));
            telemetry.addLine("左/右 ±0.001 (左加/右减) | LB/RB ±0.005 | 右摇杆连续微调");
            telemetry.addLine("A 确认保存并转下一点 | Y 回理论计算值 | X 上一点 | L3 回菜单 | B 退出");
            telemetry.update();
            tickLights();
            prev.copy(curr);
            sleep(15);
        }

        if (step < 5) return -1;
        cfg.uFront = marks[0];
        cfg.uRearLeft = marks[1];
        cfg.uLeftLimit = marks[2];
        cfg.uRearRight = marks[3];
        cfg.uRightLimit = marks[4];
        smoothMoveLogicalU(drive, currentU, cfg.uFront, 0.70, "返回正前中位");
        waitSeconds(0.25);
        return 1;
    }

    /** Step 5: Live 420-deg rotation test with 80% speed cap and 0.30s accel/brake/reversal velocity ramp. */
    private void runStep5RotationTest(TurretServoDrive drive, TurretServoConfig cfg) throws InterruptedException {
        double minPhi = cfg.phiRightMinRad() + RobotConfig.TURRET_MARGIN;
        double maxPhi = cfg.phiLeftMaxRad() - RobotConfig.TURRET_MARGIN;
        if (minPhi >= maxPhi) {
            minPhi = cfg.phiRightMinRad();
            maxPhi = cfg.phiLeftMaxRad();
        }
        double phi = 0.0;
        double rawTargetPhi = 0.0;
        boolean manualSlewing = false;
        boolean rewindBoost = false;
        VelocityRampLimiter limiter = new VelocityRampLimiter();
        limiter.reset(phi);
        drive.enableAllAtLogicalU(cfg.phiToLogicalU(phi));
        boolean energized = true;

        Gamepad prev = new Gamepad(), curr = new Gamepad();
        waitButtonRelease();
        prev.copy(gamepad1);
        double lastLoop = Maths.time();

        while (active()) {
            double now = Maths.time();
            double dt = Maths.clip(now - lastLoop, 0.005, 0.10);
            lastLoop = now;
            curr.copy(gamepad1);

            if (pressed(curr.b, prev.b) || pressed(curr.left_stick_button, prev.left_stick_button)) {
                drive.disableAll();
                return;
            }
            if (pressed(curr.right_stick_button, prev.right_stick_button)) {
                energized = !energized;
                if (energized) {
                    limiter.reset(phi);
                    manualSlewing = false;
                    rewindBoost = false;
                    drive.enableAllAtLogicalU(cfg.phiToLogicalU(phi));
                } else {
                    limiter.reset(phi);
                    manualSlewing = false;
                    rewindBoost = false;
                    drive.disableAll();
                }
            }

            if (energized) {
                if (pressed(curr.a, prev.a)) {
                    rawTargetPhi = 0.0;
                    manualSlewing = false;
                    rewindBoost = Math.abs(rawTargetPhi - phi) > Math.PI;
                } else if (pressed(curr.x, prev.x)) {
                    rawTargetPhi = Maths.clip(Math.PI, minPhi, maxPhi);
                    manualSlewing = false;
                    rewindBoost = Math.abs(rawTargetPhi - phi) > Math.PI;
                } else if (pressed(curr.y, prev.y)) {
                    rawTargetPhi = Maths.clip(-Math.PI, minPhi, maxPhi);
                    manualSlewing = false;
                    rewindBoost = Math.abs(rawTargetPhi - phi) > Math.PI;
                } else if (pressed(curr.left_bumper, prev.left_bumper)) {
                    rawTargetPhi = Maths.clip(rawTargetPhi + Math.toRadians(90.0), minPhi, maxPhi);
                    manualSlewing = false;
                    rewindBoost = Math.abs(rawTargetPhi - phi) > Math.PI;
                } else if (pressed(curr.right_bumper, prev.right_bumper)) {
                    rawTargetPhi = Maths.clip(rawTargetPhi - Math.toRadians(90.0), minPhi, maxPhi);
                    manualSlewing = false;
                    rewindBoost = Math.abs(rawTargetPhi - phi) > Math.PI;
                } else if (pressed(curr.dpad_up, prev.dpad_up)) {
                    rawTargetPhi = maxPhi;
                    manualSlewing = false;
                    rewindBoost = Math.abs(rawTargetPhi - phi) > Math.PI;
                } else if (pressed(curr.dpad_down, prev.dpad_down)) {
                    rawTargetPhi = minPhi;
                    manualSlewing = false;
                    rewindBoost = Math.abs(rawTargetPhi - phi) > Math.PI;
                }

                double stick = Maths.deadband(-curr.right_stick_x);
                double dpad = (curr.dpad_left ? 1.0 : 0.0) - (curr.dpad_right ? 1.0 : 0.0);
                double slewCmd = stick != 0.0 ? stick : 0.45 * dpad;
                if (slewCmd != 0.0) {
                    manualSlewing = true;
                    rewindBoost = false;
                    phi = limiter.trackVelocity(slewCmd * RobotConfig.turretMaxSpeedRadPerSec(), dt, minPhi, maxPhi);
                    rawTargetPhi = phi;
                } else if (manualSlewing) {
                    rewindBoost = false;
                    phi = limiter.trackVelocity(0.0, dt, minPhi, maxPhi);
                    rawTargetPhi = phi;
                    if (!limiter.isMoving()) manualSlewing = false;
                } else {
                    double maxSpeed = rewindBoost
                            ? RobotConfig.turretRewindMaxSpeedRadPerSec()
                            : RobotConfig.turretMaxSpeedRadPerSec();
                    phi = limiter.trackPosition(rawTargetPhi, 0.0, dt, minPhi, maxPhi,
                            maxSpeed, RobotConfig.TURRET_SPEED_RAMP_SECONDS);
                    if (!limiter.isRamping()) rewindBoost = false;
                }
                drive.writeSynchronized(cfg.phiToLogicalU(phi));
            }

            telemetry.addLine(String.format(Locale.ROOT,
                    "【第 5/5 步】420° 云台旋转测试（常规 %.0f%% / 回转 %.0f%% + %.0fms 斜坡）",
                    100.0 * RobotConfig.TURRET_MAX_SPEED_RATIO,
                    100.0 * RobotConfig.TURRET_REWIND_SPEED_RATIO,
                    1000.0 * RobotConfig.TURRET_SPEED_RAMP_SECONDS));
            telemetry.addData("状态 / 机械角(相对正前) / 目标 / 速度", "%s | φ=%+.1f° → %+.1f° | %+.0f°/s%s",
                    energized ? "使能" : "已脱力",
                    Math.toDegrees(phi), Math.toDegrees(rawTargetPhi),
                    Math.toDegrees(limiter.velocity()),
                    rewindBoost && limiter.isRamping() ? " [回转满速]" : (limiter.isRamping() ? " [斜坡中]" : ""));
            telemetry.addData("炮口相对车头 / 逻辑 u", "%+.1f° | 行程 %.1f° .. %.1f° | u=%+.4f",
                    Math.toDegrees(Maths.wrap(phi)),
                    Math.toDegrees(minPhi), Math.toDegrees(maxPhi), drive.lastLogicalU());
            telemetry.addData("各舵机输出", Arrays.toString(formatPositions(drive.lastPositions())));
            telemetry.addLine("右摇杆横 / 左右键：连续旋转(松手刹车斜坡) | LB/RB：±90°跳变 | A：回正前0°");
            telemetry.addLine("X：偏左正后+180° | Y：偏右正后-180° | 上/下：最左/最右极限 | R3：脱力 | L3/B：返回菜单");
            telemetry.update();
            tickLights();
            prev.copy(curr);
            sleep(15);
        }
    }

    private static double approxLandmarkU(int step, double[] marks) {
        switch (step) {
            case 0:
                return 0.0;
            case 1:
                return marks[0] + 180.0 / RobotConfig.TURRET_FULL_STROKE_DEG;
            case 2:
                double leftScale = Math.max(0.12, marks[1] - marks[0]);
                return marks[1] + leftScale * (30.0 / 180.0);
            case 3:
                return marks[0] - Math.max(0.12, marks[1] - marks[0]);
            case 4:
                double rightScale = Math.max(0.12, marks[0] - marks[3]);
                return marks[3] - rightScale * (30.0 / 180.0);
            default:
                return 0.0;
        }
    }

    private static String validateLandmark(int step, double u, double[] marks) {
        switch (step) {
            case 0:
                return Math.abs(u) <= 0.15 ? null : "正前偏移超出 ±0.15，请核对中位";
            case 1:
                return u > marks[0] + 0.12 ? null : "偏左正后应明显大于正前 (> +0.12)";
            case 2:
                return u > marks[1] + 0.005 ? null : "最左极限应大于偏左正后 (+0.005 以上)";
            case 3:
                return u < marks[0] - 0.12 ? null : "偏右正后应明显小于正前 (< -0.12)";
            case 4:
                return u < marks[3] - 0.005 ? null : "最右极限应小于偏右正后 (-0.005 以下)";
            default:
                return null;
        }
    }

    private static void syncServoCalibsIntoConfig(TurretServoConfig cfg, TurretServoDrive drive,
                                                  double[] leftTouch, double[] rightTouch,
                                                  double[] centerPos, double[] backlash, int[] polarity) {
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            cfg.servos[i].enabled = drive.isConfigured(i);
            cfg.servos[i].centerPos = centerPos[i];
            cfg.servos[i].leftTouchPos = Double.isFinite(leftTouch[i]) ? leftTouch[i] : centerPos[i];
            cfg.servos[i].rightTouchPos = Double.isFinite(rightTouch[i]) ? rightTouch[i] : centerPos[i];
            cfg.servos[i].backlashPos = backlash[i];
            cfg.servos[i].polarity = polarity[i];
        }
    }

    private boolean playPolarityPulse(TurretServoDrive drive, int idx, double center, double delta)
            throws InterruptedException {
        if (!smoothMoveSingle(drive, idx, center, center + delta, 0.65)) return false;
        if (!waitSeconds(0.30)) return false;
        return smoothMoveSingle(drive, idx, center + delta, center, 0.65);
    }

    private boolean smoothMoveSingle(TurretServoDrive drive, int idx, double from, double to, double sec)
            throws InterruptedException {
        double start = Maths.time();
        while (active()) {
            double s = Maths.clip((Maths.time() - start) / sec, 0.0, 1.0);
            double alpha = 0.5 * (1.0 - Math.cos(Math.PI * s));
            drive.writeSingleRawPosition(idx, from + alpha * (to - from));
            telemetry.addData("第 3 步演示", "%s → %.4f", RobotConfig.TURRET_SERVOS[idx],
                    from + alpha * (to - from));
            telemetry.update();
            tickLights();
            if (s >= 1.0) return true;
            sleep(15);
        }
        return false;
    }

    private boolean smoothMoveLogicalU(TurretServoDrive drive, double fromU, double toU, double sec, String label)
            throws InterruptedException {
        double lo = Math.min(fromU, toU) - 0.05;
        double hi = Math.max(fromU, toU) + 0.05;
        double vMaxU = RobotConfig.turretMaxLogicalUSpeed();
        double rampSec = RobotConfig.TURRET_SPEED_RAMP_SECONDS;
        VelocityRampLimiter limiter = new VelocityRampLimiter();
        limiter.reset(fromU);
        double last = Maths.time();
        while (active()) {
            double now = Maths.time();
            double dt = Maths.clip(now - last, 0.005, 0.05);
            last = now;
            double u = limiter.trackPosition(toU, 0.0, dt, lo, hi, vMaxU, rampSec);
            drive.writeSynchronized(u);
            telemetry.addLine("【第 4/5 步】正在限速斜坡移至目标位置...");
            telemetry.addData("目标", "%s (u=%+.4f)", label, u);
            telemetry.update();
            tickLights();
            if (Math.abs(u - toU) <= 1e-4 && Math.abs(limiter.velocity()) <= 1e-3) return true;
            sleep(15);
        }
        return false;
    }

    private boolean waitSeconds(double seconds) throws InterruptedException {
        double until = Maths.time() + seconds;
        while (active() && Maths.time() < until) {
            tickLights();
            sleep(15);
        }
        return active();
    }

    private void waitButtonRelease() throws InterruptedException {
        while (active() && (gamepad1.a || gamepad1.b || gamepad1.x || gamepad1.y
                || gamepad1.dpad_left || gamepad1.dpad_right || gamepad1.dpad_up || gamepad1.dpad_down
                || gamepad1.left_stick_button || gamepad1.right_stick_button)) {
            tickLights();
            sleep(15);
        }
    }

    private boolean active() {
        return opModeIsActive() && !motionAborted();
    }

    private static boolean pressed(boolean curr, boolean prev) {
        return curr && !prev;
    }

    private static void applyStep2DriveMode(TurretServoDrive drive, int activeIdx, double[] rawPos, boolean otherFree) {
        if (otherFree) drive.enableSingleAt(activeIdx, rawPos[activeIdx]);
        else drive.holdRawPositionsExcept(activeIdx, rawPos);
    }

    private static void updateCenter(int idx, double[] leftTouch, double[] rightTouch,
                                     double[] centerPos, double[] backlash) {
        if (Double.isFinite(leftTouch[idx]) && Double.isFinite(rightTouch[idx])) {
            centerPos[idx] = 0.5 * (leftTouch[idx] + rightTouch[idx]);
            backlash[idx] = Math.abs(rightTouch[idx] - leftTouch[idx]);
        }
    }

    private static String missingTouchList(TurretServoDrive drive, double[] leftTouch, double[] rightTouch) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (!drive.isConfigured(i)) continue;
            if (!Double.isFinite(leftTouch[i]) || !Double.isFinite(rightTouch[i])) {
                if (sb.length() > 0) sb.append(", ");
                sb.append(RobotConfig.TURRET_SERVOS[i]);
            }
        }
        return sb.toString();
    }

    private static int firstConfiguredIndex(TurretServoDrive drive) {
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (drive.isConfigured(i)) return i;
        }
        return 0;
    }

    private static int nextConfiguredIndex(TurretServoDrive drive, int current, int dir) {
        int idx = current;
        for (int k = 0; k < TurretServoConfig.COUNT; k++) {
            idx = (idx + dir + TurretServoConfig.COUNT) % TurretServoConfig.COUNT;
            if (drive.isConfigured(idx)) return idx;
        }
        return current;
    }

    private void showAllServosLine(TurretServoDrive drive, double[] rawPos, int activeIdx) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (i > 0) sb.append(" | ");
            String tag = RobotConfig.TURRET_SERVOS[i];
            if (!drive.isConfigured(i)) {
                sb.append(tag).append(":未接");
            } else {
                String p = String.format(Locale.ROOT, "%.3f", rawPos[i]);
                sb.append(i == activeIdx ? "[" + tag + ":" + p + "]" : tag + ":" + p);
            }
        }
        telemetry.addData("四路状态", sb.toString());
    }

    private static String[] formatPositions(double[] pos) {
        String[] out = new String[pos.length];
        for (int i = 0; i < pos.length; i++) {
            out[i] = String.format(Locale.ROOT, "%s:%.4f", RobotConfig.TURRET_SERVOS[i], pos[i]);
        }
        return out;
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
