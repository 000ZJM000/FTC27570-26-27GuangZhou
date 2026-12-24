package org.firstinspires.ftc.teamcode.biobuzz.calibration;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.calibration.CalibrationOp.Measurements;
import org.firstinspires.ftc.teamcode.biobuzz.calibration.FlywheelSysIdOptimizer.OptResult;
import org.firstinspires.ftc.teamcode.biobuzz.calibration.FlywheelSysIdOptimizer.PlantModel;
import org.firstinspires.ftc.teamcode.biobuzz.calibration.FlywheelSysIdOptimizer.Sample;
import org.firstinspires.ftc.teamcode.biobuzz.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths.LeastSquares;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "04 飞轮校准 12V前馈·PID·回速", group = "BIOBUZZ 自测")
public final class FlywheelCalibration extends CalibrationOp {
    private static final double[] VOLTAGE_LEVELS = {3.0, 4.5, 6.0, 7.2, 8.4, 9.6, 10.8, 12.0};
    private static final double[] VERIFY_RATIOS = {0.35, 0.48, 0.60, 0.72, 0.83, 0.92};
    private static final double[] POSITIONING_PID = {2.2, 1.6, 0.005};
    private static final int MIN_ENCODER_DELTA_TICKS = 10;
    private static final int TARGET_PULSE_DELTA_TICKS = 60;

    private final List<String> recoveries = new ArrayList<>();
    private double curveLimit;
    private String directionSummary = "沿用已有转向与编码器映射";
    private String modelSummary = "沿用已有曲线";
    private String sysIdSummary = "未运行";
    private String pidSummary = "未运行";

    @Override String intro() {
        return "完成方向、每转计数、12V 前馈曲线+闭环校验、主控端物理模型 SysId 与 PID 寻优、三球回速实测。";
    }

    @Override void calibrate() throws InterruptedException {
        Flywheel wheel = new Flywheel(hardwareMap, store, battery);
        try {
            if (confirm("A 从手转识别开始全套校准；B 沿用已有方向和每转计数。")) {
                if (!calibrateDirection(wheel)) return;
                wheel = new Flywheel(hardwareMap, store, battery);
                if (wheel.ticksPerRev <= 0 || confirm("A 重测每转计数，B 使用当前 RPM 比例。")) {
                    if (!calibrateScale(wheel)) return;
                }
                wheel = new Flywheel(hardwareMap, store, battery);
            }
            if (confirm("确认供弹通道为空、手已移开。A 开始 8 档电压扫描（3V–12V）+ 闭环前馈校验；B 跳过直接进模型/PID/回速。")) {
                if (!fitModel(wheel, battery)) return;
                wheel = new Flywheel(hardwareMap, store, battery);
            }
            if (!wheel.rpmCalibrated()) {
                telemetry.log().add("缺少 RPM 比例或电压曲线。");
                return;
            }
            curveLimit = wheel.maxTargetRpm();
            if (confirm("确认供弹通道为空。A 在 Control Hub 执行物理模型辨识与数字孪生 PID 寻优（约12秒）；B 跳过保持当前 PID。")) {
                if (tunePid(wheel)) {
                    wheel = new Flywheel(hardwareMap, store, battery);
                }
            }
            if (!active() || wheel.faulted()) return;
            if (wheel.hasBlocker() && confirm("可装入最多三颗球，移开手并朝向得分区。A 开始三球回速实测，B 结束。")) {
                testRecovery(wheel);
            }
        } finally {
            wheel.stop();
        }
    }

    @Override void showResults() {
        telemetry.addData("转向与编码器", directionSummary);
        telemetry.addData("飞轮前馈", modelSummary);
        telemetry.addData("物理模型辨识", sysIdSummary);
        telemetry.addData("飞轮 PID", pidSummary);
        if (curveLimit > 0) telemetry.addData("目标上限", "%.0f RPM", curveLimit);
        for (String recovery : recoveries) telemetry.addLine(recovery);
    }

    private boolean active() { return opModeIsActive() && !motionAborted(); }

    public static final class DirectionAnalysis {
        public final boolean valid;
        public final String error;
        public final boolean coupled;
        public final int m7EncPort;
        public final int m8EncPort;
        public final int refPort;
        public final int m7PulseSign;
        public final int m8PulseSign;

        private DirectionAnalysis(boolean valid, String error, boolean coupled,
                                  int m7EncPort, int m8EncPort, int refPort,
                                  int m7PulseSign, int m8PulseSign) {
            this.valid = valid;
            this.error = error;
            this.coupled = coupled;
            this.m7EncPort = m7EncPort;
            this.m8EncPort = m8EncPort;
            this.refPort = refPort;
            this.m7PulseSign = m7PulseSign;
            this.m8PulseSign = m8PulseSign;
        }

        public static DirectionAnalysis error(String msg) {
            return new DirectionAnalysis(false, msg, false, 7, 8, 8, 0, 0);
        }

        public static DirectionAnalysis ok(boolean coupled, int m7EncPort, int m8EncPort,
                                           int refPort, int m7PulseSign, int m8PulseSign) {
            return new DirectionAnalysis(true, null, coupled, m7EncPort, m8EncPort, refPort, m7PulseSign, m8PulseSign);
        }
    }

    /**
     * Pure-Java classifier that identifies which encoder port (7 vs 8) corresponds to m-7 and m-8
     * (straight, swapped, or coupled) and captures the raw +power encoder polarity sign for each motor.
     */
    public static DirectionAnalysis analyzeEncoderMapping(int d7FromM7, int d8FromM7, int d7FromM8, int d8FromM8) {
        int a77 = Math.abs(d7FromM7), a87 = Math.abs(d8FromM7);
        int a78 = Math.abs(d7FromM8), a88 = Math.abs(d8FromM8);
        int maxM7 = Math.max(a77, a87), maxM8 = Math.max(a78, a88);
        if (maxM7 < MIN_ENCODER_DELTA_TICKS) {
            return DirectionAnalysis.error("轻推 m-7 时口 7 与口 8 编码器均无计数，请检查电机或编码器线");
        }
        if (maxM8 < MIN_ENCODER_DELTA_TICKS) {
            return DirectionAnalysis.error("轻推 m-8 时口 7 与口 8 编码器均无计数，请检查电机或编码器线");
        }
        int minM7 = Math.min(a77, a87), minM8 = Math.min(a78, a88);
        boolean isolatedM7 = minM7 <= 0.25 * maxM7;
        boolean isolatedM8 = minM8 <= 0.25 * maxM8;
        int domM7 = a77 >= a87 ? 7 : 8;
        int domM8 = a78 >= a88 ? 7 : 8;

        if (isolatedM7 && isolatedM8 && domM7 != domM8) {
            int p7 = Integer.signum(domM7 == 7 ? d7FromM7 : d8FromM7);
            int p8 = Integer.signum(domM8 == 7 ? d7FromM8 : d8FromM8);
            return DirectionAnalysis.ok(false, domM7, domM8, domM8, p7, p8);
        }

        int refPort = (a87 >= MIN_ENCODER_DELTA_TICKS && a88 >= MIN_ENCODER_DELTA_TICKS) ? 8
                : (a77 >= MIN_ENCODER_DELTA_TICKS && a78 >= MIN_ENCODER_DELTA_TICKS) ? 7 : 0;
        if (refPort != 0) {
            boolean bothPortsActive = a77 >= MIN_ENCODER_DELTA_TICKS && a78 >= MIN_ENCODER_DELTA_TICKS
                    && a87 >= MIN_ENCODER_DELTA_TICKS && a88 >= MIN_ENCODER_DELTA_TICKS;
            int m7Port = bothPortsActive ? 7 : refPort;
            int m8Port = bothPortsActive ? 8 : refPort;
            int p7 = Integer.signum(refPort == 8 ? d8FromM7 : d7FromM7);
            int p8 = Integer.signum(refPort == 8 ? d8FromM8 : d7FromM8);
            return DirectionAnalysis.ok(true, m7Port, m8Port, refPort, p7, p8);
        }

        if (domM7 != domM8) {
            int p7 = Integer.signum(domM7 == 7 ? d7FromM7 : d8FromM7);
            int p8 = Integer.signum(domM8 == 7 ? d7FromM8 : d8FromM8);
            return DirectionAnalysis.ok(false, domM7, domM8, domM8, p7, p8);
        }
        return DirectionAnalysis.error("无法区分 m-7 与 m-8 的编码器归属，请检查编码器接线");
    }

    /** Combines raw +FORWARD pulse sign and shooting hand-spin sign into motor Direction (+1 FORWARD / -1 REVERSE). */
    public static int computeMotorDirSign(int pulseEncSign, int handEncSign) {
        return pulseEncSign * handEncSign;
    }

    private boolean calibrateDirection(Flywheel wheel) throws InterruptedException {
        wheel.prepareRawDirectionTest();
        if (!confirm("请确保通道清空、手已移开。A 自动轻推 m-7 与 m-8 识别对应编码器口与电相极性；B 取消。")) {
            return false;
        }
        int[] dM7 = pulseAndMeasureMotor(wheel, true);
        if (dM7 == null) return false;
        int[] dM8 = pulseAndMeasureMotor(wheel, false);
        if (dM8 == null) return false;

        DirectionAnalysis analysis = analyzeEncoderMapping(dM7[0], dM7[1], dM8[0], dM8[1]);
        if (!analysis.valid) {
            directionSummary = analysis.error;
            telemetry.log().add("%s", analysis.error);
            RobotLog.ww("BioBuzzCalibration", "Flywheel encoder detect failed: dM7=[%d,%d] dM8=[%d,%d] err=%s",
                    dM7[0], dM7[1], dM8[0], dM8[1], analysis.error);
            return false;
        }

        String mappingLabel = analysis.coupled
                ? (analysis.m7EncPort == analysis.m8EncPort
                        ? "同轴联动 (基准口" + analysis.refPort + ")"
                        : "同轴联动 (口7/口8，基准口" + analysis.refPort + ")")
                : (analysis.m7EncPort == 8
                        ? "检测到交叉反插：m-7→口8 / m-8→口7"
                        : "检测到直连：m-7→口7 / m-8→口8");
        telemetry.log().add("编码器自动识别：%s (极性 m-7:%+d / m-8:%+d)",
                mappingLabel, analysis.m7PulseSign, analysis.m8PulseSign);
        RobotLog.ii("BioBuzzCalibration", "Flywheel encoder mapping: coupled=%b m7->%d(%+d) m8->%d(%+d)",
                analysis.coupled, analysis.m7EncPort, analysis.m7PulseSign, analysis.m8EncPort, analysis.m8PulseSign);

        int m7HandSign, m8HandSign;
        if (analysis.coupled) {
            int handSign = readCoupledHandDirection(wheel, analysis.refPort, mappingLabel);
            if (handSign == 0) return false;
            m7HandSign = handSign;
            m8HandSign = handSign;
        } else {
            int[] handSigns = readIndependentHandDirections(wheel, analysis, mappingLabel);
            if (handSigns == null) return false;
            m7HandSign = handSigns[0];
            m8HandSign = handSigns[1];
        }

        int m7DirSign = computeMotorDirSign(analysis.m7PulseSign, m7HandSign);
        int m8DirSign = computeMotorDirSign(analysis.m8PulseSign, m8HandSign);
        boolean savedDir = opModeIsActive() && save(CalibrationStore.FLYWHEEL_DIRECTIONS, m7DirSign, m8DirSign);
        boolean savedEnc = opModeIsActive() && save(CalibrationStore.FLYWHEEL_ENCODERS,
                analysis.m7EncPort, analysis.m8EncPort, analysis.coupled ? 1 : 0);
        if (!savedDir || !savedEnc) {
            directionSummary = "转向或编码器映射保存失败";
            return false;
        }
        directionSummary = String.format(Locale.ROOT, "%s | m-7 %s / m-8 %s",
                mappingLabel,
                m7DirSign > 0 ? Direction.FORWARD : Direction.REVERSE,
                m8DirSign > 0 ? Direction.FORWARD : Direction.REVERSE);
        telemetry.log().add("飞轮标定完成：%s", directionSummary);

        Flywheel verified = new Flywheel(hardwareMap, store, battery);
        if (confirm("已保存转向与编码器映射（" + directionSummary + "）。手移开通道，A 低速轻转核对出球方向；B 跳过。")) {
            try {
                runFor(0.65, (t, dt) -> {
                    verified.sample();
                    if (verified.faulted()) return false;
                    verified.powerVolts(3.8, dt);
                    show("低速方向核对（贴弹道面应朝出球口转）",
                            "m-7 %s / m-8 %s | %.0f ticks/s",
                            verified.leftDirection(), verified.encoderDirection(), verified.speed);
                    return true;
                });
            } finally {
                verified.stop();
            }
        }
        return true;
    }

    private int[] pulseAndMeasureMotor(Flywheel wheel, boolean isM7) throws InterruptedException {
        if (!waitFlywheelStill(wheel, 1.2)) return null;
        int start7 = wheel.rawPort7Ticks();
        int start8 = wheel.rawPort8Ticks();
        String name = isM7 ? RobotConfig.FLYWHEEL_LEFT : RobotConfig.FLYWHEEL_ENCODER_MOTOR;
        try {
            runFor(0.75, (t, dt) -> {
                double p = Math.min(0.45, 0.20 + 0.50 * t);
                wheel.pulseRawMotor(isM7, p);
                int d7 = wheel.rawPort7Ticks() - start7;
                int d8 = wheel.rawPort8Ticks() - start8;
                show("自动识别编码器与极性 · 轻推 " + name,
                        "口7变化 %+d | 口8变化 %+d ticks", d7, d8);
                return !(t >= 0.08 && Math.max(Math.abs(d7), Math.abs(d8)) >= TARGET_PULSE_DELTA_TICKS);
            });
        } finally {
            wheel.pulseRawMotor(isM7, 0.0);
        }
        if (!active()) return null;
        waitFlywheelStill(wheel, 1.0);
        return new int[]{wheel.rawPort7Ticks() - start7, wheel.rawPort8Ticks() - start8};
    }

    private boolean waitFlywheelStill(Flywheel wheel, double timeout) throws InterruptedException {
        double[] quiet = {0.0};
        runFor(timeout, (t, dt) -> {
            double v7 = Math.abs(wheel.rawPort7Velocity());
            double v8 = Math.abs(wheel.rawPort8Velocity());
            if (v7 <= 20.0 && v8 <= 20.0) quiet[0] += dt;
            else quiet[0] = 0.0;
            show("等待飞轮停稳", "口7 %.0f / 口8 %.0f ticks/s", v7, v8);
            return quiet[0] < 0.12;
        });
        return active();
    }

    private static int rawTicksByPort(Flywheel wheel, int port) {
        return port == 7 ? wheel.rawPort7Ticks() : wheel.rawPort8Ticks();
    }

    private int readCoupledHandDirection(Flywheel wheel, int refPort, String mappingLabel) throws InterruptedException {
        if (!confirm(mappingLabel + "。轮子完全停稳后按 A 记起点，随后沿出球方向手拨 2 次确认。")) return 0;
        int prev = rawTicksByPort(wheel, refPort);
        int firstSign = 0;
        while (true) {
            String prompt = firstSign == 0
                    ? "【第 1 次手拨】沿出球方向拨动飞轮 2–3 圈（贴近弹道面朝出球口转），停稳后按 A。"
                    : "【第 2 次确认】保持同一出球方向再拨 2–3 圈，停稳后按 A。";
            if (!confirm(prompt)) return 0;
            waitFlywheelStill(wheel, 0.6);
            int curr = rawTicksByPort(wheel, refPort);
            int delta = curr - prev;
            prev = curr;
            if (Math.abs(delta) < MIN_ENCODER_DELTA_TICKS) {
                telemetry.log().add("编码器变化太小（%+d），请多拨几圈停稳后再按 A。", delta);
                continue;
            }
            int sign = Integer.signum(delta);
            if (firstSign == 0) {
                firstSign = sign;
                telemetry.log().add("已记录第 1 次（%+d ticks），请沿同一方向再拨一次。", delta);
            } else if (firstSign == sign) {
                return sign;
            } else {
                telemetry.log().add("两次手拨方向不一致！已以本次作为第 1 次，请沿出球方向再拨一次。");
                firstSign = sign;
            }
        }
    }

    private int[] readIndependentHandDirections(Flywheel wheel, DirectionAnalysis analysis, String mappingLabel)
            throws InterruptedException {
        if (!confirm(mappingLabel + "。两轮完全停稳后按 A 记起点，之后每轮沿出球方向各手拨 2 次确认。")) return null;
        int prev7 = wheel.rawPort7Ticks();
        int prev8 = wheel.rawPort8Ticks();
        int m7HandSign = 0, m8HandSign = 0;
        int pendingMotor = 0, firstSign = 0;

        while (m7HandSign == 0 || m8HandSign == 0) {
            String todo = m7HandSign == 0 && m8HandSign == 0 ? "任意一个未标定飞轮 (m-7 或 m-8)"
                    : (m7HandSign == 0 ? "m-7 所在飞轮" : "m-8 所在飞轮");
            String prompt = pendingMotor == 0
                    ? "【第 1 次手拨】沿出球方向拨动" + todo + " 2–3 圈，停稳后按 A（自动识别是哪颗电机）。"
                    : String.format(Locale.ROOT, "【第 2 次确认】已识别刚刚是 m-%d，请沿同一出球方向再拨同一轮 2–3 圈，停稳后按 A。", pendingMotor);
            if (!confirm(prompt)) return null;
            waitFlywheelStill(wheel, 0.6);

            int c7 = wheel.rawPort7Ticks(), c8 = wheel.rawPort8Ticks();
            int d7 = c7 - prev7, d8 = c8 - prev8;
            prev7 = c7;
            prev8 = c8;

            int dForM7 = analysis.m7EncPort == 7 ? d7 : d8;
            int dForM8 = analysis.m8EncPort == 7 ? d7 : d8;
            if (Math.max(Math.abs(dForM7), Math.abs(dForM8)) < MIN_ENCODER_DELTA_TICKS) {
                telemetry.log().add("两路编码器均变化太小（m-7:%+d / m-8:%+d），请多拨几圈停稳后再按 A。", dForM7, dForM8);
                continue;
            }
            int movedMotor = Math.abs(dForM7) >= Math.abs(dForM8) ? 7 : 8;
            int delta = movedMotor == 7 ? dForM7 : dForM8;
            int sign = Integer.signum(delta);

            if ((movedMotor == 7 && m7HandSign != 0) || (movedMotor == 8 && m8HandSign != 0)) {
                telemetry.log().add("m-%d 已完成两次确认，请改拨另一个未标定的飞轮。", movedMotor);
                pendingMotor = 0;
                firstSign = 0;
                continue;
            }

            if (pendingMotor == 0 || pendingMotor != movedMotor) {
                pendingMotor = movedMotor;
                firstSign = sign;
                telemetry.log().add("识别到 m-%d 第 1 次手拨（%+d ticks），请同向再拨一次同一轮。", movedMotor, delta);
            } else if (sign == firstSign) {
                if (movedMotor == 7) m7HandSign = sign;
                else m8HandSign = sign;
                telemetry.log().add("m-%d 两次出球方向一致，已确认！", movedMotor);
                pendingMotor = 0;
                firstSign = 0;
            } else {
                telemetry.log().add("m-%d 两次手拨方向不一致！已将本次记为第 1 次，请沿出球方向再拨一次。", movedMotor);
                firstSign = sign;
            }
        }
        return new int[]{m7HandSign, m8HandSign};
    }

    private boolean calibrateScale(Flywheel wheel) throws InterruptedException {
        Measurements scales = new Measurements();
        for (int pass = 0; pass < 4 && opModeIsActive(); pass++) {
            int turns = pass % 2 == 0 ? 5 : 3;
            if (!confirm("标记已对齐？A 记下起点。")) break;
            int from7 = wheel.leftTicks();
            int from8 = wheel.ticks();
            if (!confirm("沿同一方向用手转飞轮整 " + turns + " 圈，停在标记位置后按 A。")) break;
            double obs = Math.max(Math.abs(wheel.ticks() - from8), Math.abs(wheel.leftTicks() - from7)) / (double) turns;
            if (obs >= 1 && obs <= 500000) scales.add(obs);
            else telemetry.log().add("编码器变化无效，检查接线后继续。");
            if (scales.size() >= 2 && scales.relativeSpread() <= 0.04) {
                if (!save(CalibrationStore.FLYWHEEL_SCALE, scales.median())) return false;
                telemetry.log().add("每飞轮转 %.1f ticks", scales.median());
                return true;
            }
        }
        telemetry.log().add("RPM 比例缺少一致样本，本轮结束。");
        return false;
    }

    private boolean fitModel(Flywheel wheel, BatteryVoltage battery) throws InterruptedException {
        List<double[]> points = new ArrayList<>();
        try {
            for (double volts : VOLTAGE_LEVELS) {
                if (!active() || wheel.faulted()) return false;
                double[] row = measurePlateau(wheel, battery, volts);
                if (row != null && (points.isEmpty() || row[1] - points.get(points.size() - 1)[1] > 0.10)) {
                    points.add(row);
                    telemetry.log().add("%.2f V → %.0f ticks/s", row[1], row[0]);
                    RobotLog.ii("BioBuzzCalibration", "Flywheel FF open-loop %.2f V -> %.0f ticks/s", row[1], row[0]);
                }
            }
        } finally {
            wheel.stop();
        }
        if (!active() || wheel.faulted()) return false;
        double highestVolts = points.isEmpty() ? 0 : points.get(points.size() - 1)[1];
        double highestSpeed = points.isEmpty() ? 0 : points.get(points.size() - 1)[0];
        if (points.size() < 4 || highestVolts < 7.5 || highestSpeed <= 20) {
            telemetry.log().add("有效稳态点不足（%d 组，最高 %.2f V / %.0f ticks/s）。检查编码器及电压后重测，保留旧曲线。",
                    points.size(), highestVolts, highestSpeed);
            RobotLog.ww("BioBuzzCalibration", "Flywheel FF insufficient points: count=%d maxV=%.2f maxSpd=%.0f",
                    points.size(), highestVolts, highestSpeed);
            return false;
        }
        double ref = highestSpeed;
        if (points.get(0)[0] > 0.92 * ref) {
            telemetry.log().add("最低与最高档的稳态转速过于接近（%.0f vs %.0f ticks/s），保留旧前馈曲线。",
                    points.get(0)[0], ref);
            RobotLog.ww("BioBuzzCalibration", "Flywheel FF span too narrow: minSpd=%.0f maxSpd=%.0f",
                    points.get(0)[0], ref);
            return false;
        }
        double[] initialCurve = fitCurve(points, ref, true);
        if (!Flywheel.validModel(initialCurve)) initialCurve = fitCurve(points, ref, false);
        if (!Flywheel.validModel(initialCurve)) {
            telemetry.log().add("曲线拟合无效，保留旧曲线。");
            return false;
        }
        double[] refined = wheel.ticksPerRev > 0
                ? refineFeedforward(wheel, points, initialCurve)
                : initialCurve;
        if (refined == null || !active() || wheel.faulted()) return false;
        if (!save(CalibrationStore.FLYWHEEL_VOLTAGE_MODEL, refined)) return false;
        RobotLog.ii("BioBuzzCalibration",
                "Flywheel FF saved: ref=%.1f kS=%.3f V kV=%.3f V kQ=%.3f V (%s)",
                refined[0], refined[1], refined[2], refined[3], modelSummary);
        return true;
    }

    private double[] refineFeedforward(Flywheel wheel, List<double[]> openLoopPoints, double[] initialCurve)
            throws InterruptedException {
        double[] savedModel = wheel.voltageModel();
        double[] savedPid = wheel.pidGains();
        List<double[]> combined = new ArrayList<>(openLoopPoints);
        List<double[]> verifySamples = new ArrayList<>();
        try {
            wheel.stop();
            wheel.setVoltageModel(initialCurve);
            wheel.setPidGains(new double[]{2.4, 2.2, 0.0});
            double maxRpm = wheel.maxTargetRpmAtBattery();
            double previousTarget = 0;
            for (double ratio : VERIFY_RATIOS) {
                if (!active() || wheel.faulted()) return null;
                double targetRpm = Math.min(0.92 * maxRpm, Math.max(1200.0, ratio * maxRpm));
                if (targetRpm - previousTarget < 120.0) continue;
                previousTarget = targetRpm;
                double[] accum = new double[3]; // [holdTime, speedSum, voltsSum]
                Measurements tailSpeeds = new Measurements();
                Measurements tailVolts = new Measurements();
                runFor(3.2, (t, dt) -> {
                    wheel.sample();
                    if (wheel.faulted()) return false;
                    wheel.requestRpm(targetRpm);
                    double rpm = wheel.rpm();
                    double errRpm = Math.abs(rpm - targetRpm);
                    if (t >= 0.85) {
                        if (errRpm <= Math.max(55.0, 0.025 * targetRpm)) {
                            accum[0] += dt;
                            accum[1] += wheel.speed * dt;
                            accum[2] += wheel.deliveredVolts() * dt;
                        } else if (errRpm > Math.max(110.0, 0.055 * targetRpm)) {
                            accum[0] = accum[1] = accum[2] = 0;
                        }
                    }
                    if (t >= 2.00 && wheel.speed > 10 && wheel.deliveredVolts() >= 1.0) {
                        tailSpeeds.add(wheel.speed);
                        tailVolts.add(wheel.deliveredVolts());
                    }
                    show("飞轮闭环前馈校验", "目标 %.0f / 实际 %.0f RPM / %.2f V",
                            targetRpm, rpm, wheel.deliveredVolts());
                    return accum[0] < 0.55;
                });
                if (!active() || wheel.faulted()) return null;
                double avgSpeed = Double.NaN, avgVolts = Double.NaN;
                if (accum[0] >= 0.55) {
                    avgSpeed = accum[1] / accum[0];
                    avgVolts = accum[2] / accum[0];
                } else if (tailSpeeds.size() >= 5 && tailVolts.size() >= 5) {
                    double medSpeed = tailSpeeds.median();
                    double medVolts = tailVolts.median();
                    double medRpm = medSpeed * 60.0 / wheel.ticksPerRev;
                    if (Math.abs(medRpm - targetRpm) <= Math.max(150.0, 0.08 * targetRpm) && medVolts >= 1.0) {
                        avgSpeed = medSpeed;
                        avgVolts = medVolts;
                        RobotLog.ii("BioBuzzCalibration",
                                "Flywheel FF verify %.0f RPM tail-median fallback -> %.0f ticks/s at %.2f V",
                                targetRpm, avgSpeed, avgVolts);
                    }
                }
                if (Double.isFinite(avgSpeed) && Double.isFinite(avgVolts)) {
                    combined.add(new double[]{avgSpeed, avgVolts, 4.0});
                    verifySamples.add(new double[]{avgSpeed, avgVolts});
                    RobotLog.ii("BioBuzzCalibration",
                            "Flywheel FF verify %.0f RPM -> steady %.0f ticks/s at %.2f V",
                            targetRpm, avgSpeed, avgVolts);
                }
            }
        } finally {
            wheel.stop();
            if (savedModel != null) wheel.setVoltageModel(savedModel);
            wheel.setPidGains(savedPid);
        }

        double[] finalCurve = initialCurve;
        String fitSource = "仅开环";
        double ref = initialCurve[0];
        for (double[] row : combined) ref = Math.max(ref, row[0]);
        if (verifySamples.size() >= 4) {
            double[] direct = fitCurve(verifySamples, ref, true);
            if (!Flywheel.validModel(direct)) direct = fitCurve(verifySamples, ref, false);
            if (Flywheel.validModel(direct)) {
                finalCurve = direct;
                fitSource = "闭环直拟";
            }
        }
        if ("仅开环".equals(fitSource) && verifySamples.size() >= 2) {
            double[] refitted = fitCurve(combined, ref, true);
            if (!Flywheel.validModel(refitted)) refitted = fitCurve(combined, ref, false);
            if (Flywheel.validModel(refitted)) {
                finalCurve = refitted;
                fitSource = "联合拟合";
            }
        }

        if (verifySamples.isEmpty()) {
            modelSummary = String.format(Locale.ROOT,
                    "已保存 kS=%.2f V, kV=%.2f V, kQ=%.2f V（仅开环）",
                    finalCurve[1], finalCurve[2], finalCurve[3]);
            return finalCurve;
        }

        double maxVoltsErr = 0, sqVoltsErr = 0, maxRpmErr = 0;
        for (double[] sample : verifySamples) {
            double spd = sample[0], actualV = sample[1];
            double rate = spd / finalCurve[0];
            double predV = finalCurve[1] + rate * (finalCurve[2] + rate * finalCurve[3]);
            double errV = Math.abs(actualV - predV);
            maxVoltsErr = Math.max(maxVoltsErr, errV);
            sqVoltsErr += errV * errV;
            double dVdRate = Math.max(0.5, finalCurve[2] + 2.0 * finalCurve[3] * rate);
            double rpmPerRate = finalCurve[0] * 60.0 / wheel.ticksPerRev;
            maxRpmErr = Math.max(maxRpmErr, errV * rpmPerRate / dVdRate);
        }
        double rmsVoltsErr = Math.sqrt(sqVoltsErr / verifySamples.size());
        modelSummary = String.format(Locale.ROOT,
                "已保存（%s）kS=%.2f V, kV=%.2f V, kQ=%.2f V | 闭环残差 RMS %.2f V / max %.2f V (约 ±%.0f RPM)",
                fitSource, finalCurve[1], finalCurve[2], finalCurve[3], rmsVoltsErr, maxVoltsErr, maxRpmErr);
        telemetry.log().add("%s", modelSummary);
        return finalCurve;
    }

    private static double[] fitCurve(List<double[]> points, double ref, boolean quadratic) {
        LeastSquares fit = new LeastSquares(quadratic ? new double[]{1e-6, 1e-6, 0.001}
                : new double[]{1e-6, 1e-6}, null);
        for (double[] point : points) {
            double rate = point[0] / ref;
            double weight = point.length >= 3 ? point[2] : 1.0;
            fit.add(quadratic ? new double[]{1, rate, rate * rate} : new double[]{1, rate}, point[1], weight);
        }
        double[] values = fit.solve();
        return values == null ? null : new double[]{ref, Math.max(0, values[0]), values[1], quadratic ? values[2] : 0};
    }

    private double[] measurePlateau(Flywheel wheel, BatteryVoltage battery, double volts) throws InterruptedException {
        final double minSettle = (volts == VOLTAGE_LEVELS[0]) ? 1.50 : 1.00;
        final double windowDuration = 0.45;
        final double maxDuration = 4.6;
        final double tailStart = 2.8;
        final double[] bin = {0, 0, 0};
        final double[] prevMean = {Double.NaN, Double.NaN};
        final double[] steady = {Double.NaN, Double.NaN};
        final boolean[] stalledLow = {false};
        final Measurements tailSpeeds = new Measurements();
        final Measurements tailVolts = new Measurements();

        runFor(maxDuration, (t, dt) -> {
            wheel.sample();
            if (wheel.faulted()) return false;
            wheel.powerVolts(volts, dt);
            double delivered = wheel.deliveredVolts();
            if (t >= 1.5 && volts == VOLTAGE_LEVELS[0] && wheel.speed <= 10) {
                stalledLow[0] = true;
                return false;
            }
            if (t >= minSettle && wheel.speed > 10 && delivered >= 1.0) {
                bin[0] += dt;
                bin[1] += wheel.speed * dt;
                bin[2] += delivered * dt;
                if (bin[0] >= windowDuration) {
                    double meanSpeed = bin[1] / bin[0];
                    double meanVolts = bin[2] / bin[0];
                    if (Double.isFinite(prevMean[0])
                            && Math.abs(meanSpeed - prevMean[0]) <= Math.max(10.0, 0.012 * Math.max(meanSpeed, prevMean[0]))
                            && Math.abs(meanVolts - prevMean[1]) <= 0.30) {
                        steady[0] = meanSpeed;
                        steady[1] = meanVolts;
                        return false;
                    }
                    prevMean[0] = meanSpeed;
                    prevMean[1] = meanVolts;
                    bin[0] = bin[1] = bin[2] = 0;
                }
            }
            if (t >= tailStart && wheel.speed > 10 && delivered >= 1.0) {
                tailSpeeds.add(wheel.speed);
                tailVolts.add(delivered);
            }
            show("飞轮空载曲线", "%.1f V / 实际 %.2f V / %.0f ticks/s", volts, delivered, wheel.speed);
            return true;
        });

        if (!active() || wheel.faulted() || stalledLow[0]) return null;
        if (Double.isFinite(steady[0]) && Double.isFinite(steady[1])) {
            return new double[]{steady[0], steady[1], 1.0};
        }
        if (tailSpeeds.size() >= 5 && tailVolts.size() >= 5) {
            double medSpeed = tailSpeeds.median();
            double medVolts = tailVolts.median();
            if (medSpeed > 10 && medVolts >= 1.0) {
                RobotLog.ii("BioBuzzCalibration",
                        "Flywheel FF open-loop %.1f V tail-median fallback -> %.2f V / %.0f ticks/s (%d samples)",
                        volts, medVolts, medSpeed, tailSpeeds.size());
                return new double[]{medSpeed, medVolts, 1.0};
            }
        }
        return null;
    }

    /** On-Control-Hub physical-model SysId + digital-twin PID solver + 1 real verification pass. */
    private boolean tunePid(Flywheel wheel) throws InterruptedException {
        double[] original = wheel.pidGains();
        double[] voltageModel = wheel.voltageModel();
        if (voltageModel == null) {
            pidSummary = "缺少 12V 前馈曲线，无法辨识";
            return false;
        }
        List<Sample> step1 = new ArrayList<>();
        List<Sample> coast = new ArrayList<>();
        List<Sample> step2 = new ArrayList<>();
        boolean saved = false;
        try {
            wheel.stop();
            // 1. Pre-spin smoothly to 5.0V steady baseline (include tail 0.25s in step1 so step edge is captured)
            runFor(1.6, (t, dt) -> {
                wheel.sample();
                if (wheel.faulted()) return false;
                wheel.powerVolts(5.0, dt);
                if (t >= 1.35) step1.add(new Sample(t - 1.6, wheel.deliveredVolts(), wheel.speed));
                show("飞轮 SysId · 基线预热 5V", "%.0f RPM / %.2f V", wheel.rpm(), wheel.deliveredVolts());
                return true;
            });
            if (!active() || wheel.faulted()) return false;

            // 2. Step 1: 5V -> 11V direct step
            runFor(1.2, (t, dt) -> {
                wheel.sample();
                if (wheel.faulted()) return false;
                wheel.directVolts(11.0);
                step1.add(new Sample(t, wheel.deliveredVolts(), wheel.speed));
                show("飞轮 SysId · 阶跃激励 11V", "%.0f RPM / %.2f V", wheel.rpm(), wheel.deliveredVolts());
                return true;
            });
            if (!active() || wheel.faulted()) return false;

            // 3. Coast: FLOAT 0V for 1.0s (include tail 0.25s in step2 so step edge is captured)
            runFor(1.0, (t, dt) -> {
                wheel.sample();
                if (wheel.faulted()) return false;
                wheel.pulseCoast();
                coast.add(new Sample(t, 0.0, wheel.speed));
                if (t >= 0.75) step2.add(new Sample(t - 1.0, 0.0, wheel.speed));
                show("飞轮 SysId · 自由滑行辨识阻尼", "%.0f RPM", wheel.rpm());
                return true;
            });
            if (!active() || wheel.faulted()) return false;

            // 4. Step 2: Re-accelerate at 10.5V
            runFor(1.1, (t, dt) -> {
                wheel.sample();
                if (wheel.faulted()) return false;
                wheel.directVolts(10.5);
                step2.add(new Sample(t, wheel.deliveredVolts(), wheel.speed));
                show("飞轮 SysId · 二次激励 10.5V", "%.0f RPM / %.2f V", wheel.rpm(), wheel.deliveredVolts());
                return true;
            });
            wheel.stop();
            if (!active() || wheel.faulted()) return false;

            telemetry.addLine("正在主控端辨识飞轮惯量与延迟并寻优 PID...");
            telemetry.update();

            PlantModel plant = FlywheelSysIdOptimizer.identify(voltageModel, wheel.ticksPerRev, step1, coast, step2);
            sysIdSummary = String.format(Locale.ROOT,
                    "kA=%.2f V·s | 延迟 %.0f ms | 滑行 c0=%.2f, c1=%.2f | R²=%.3f (%.0f RPM)",
                    plant.kA, 1000.0 * plant.delaySec, plant.coastC0, plant.coastC1, plant.fitR2, plant.fitRmseRpm);
            telemetry.log().add("SysId: %s", sysIdSummary);
            RobotLog.ii("BioBuzzCalibration", "Flywheel SysId: %s", sysIdSummary);

            if (!Double.isFinite(plant.fitR2) || plant.fitR2 < 0.70) {
                pidSummary = "模型拟合度 R² 过低 (" + String.format(Locale.ROOT, "%.3f", plant.fitR2) + ")，保留原 PID";
                return false;
            }

            long optStart = System.nanoTime();
            OptResult opt = FlywheelSysIdOptimizer.optimizePid(plant, wheel.ticksPerRev);
            long optMs = (System.nanoTime() - optStart) / 1_000_000L;
            double[] candidate = opt.gains;

            // 5. Real-robot single closed-loop verification of candidate PID
            double[] realVerify = verifyRealClosedLoop(wheel, candidate);
            if (!active() || wheel.faulted()) return false;

            String realText = Double.isFinite(realVerify[0])
                    ? String.format(Locale.ROOT, "实测超调 +%.0f RPM | 掉速恢复约 %.2f s | 稳态误差 %.0f RPM",
                    realVerify[0], realVerify[1], realVerify[2])
                    : "实测未完成";
            String simText = String.format(Locale.ROOT, "孪生仿真停稳 %.2f s | 超调 %.1f%% | 稳态 ±%.0f RPM (%d ms)",
                    opt.simSettleSec, opt.simOvershootPct, opt.simSteadyRpm, optMs);

            boolean accept = confirm("对比旧值与模型寻优 PID。A 保存新 12V PID，B 保留原 PID。", () -> {
                telemetry.addData("物理模型", sysIdSummary);
                telemetry.addData("原 PID P / I / D", "%.3f / %.3f / %.3f", original[0], original[1], original[2]);
                telemetry.addData("新 PID P / I / D", "%.3f / %.3f / %.3f", candidate[0], candidate[1], candidate[2]);
                telemetry.addData("模型仿真", simText);
                telemetry.addData("真机复测", realText);
            });
            if (!accept) {
                pidSummary = "用户选择保留原 PID";
                return false;
            }
            saved = active() && save(CalibrationStore.FLYWHEEL_VOLTAGE_PID, candidate);
            pidSummary = saved
                    ? String.format(Locale.ROOT, "已保存 P/I/D %.3f / %.3f / %.3f | %s",
                    candidate[0], candidate[1], candidate[2], realText)
                    : "PID 写入失败";
            telemetry.log().add("%s", pidSummary);
            RobotLog.ii("BioBuzzCalibration", "Flywheel PID saved=%b: %s", saved, pidSummary);
            return saved;
        } finally {
            wheel.stop();
            if (!saved) wheel.setPidGains(original);
        }
    }

    /** Executes one real closed-loop step + drop recovery pass to verify candidate gains. */
    private double[] verifyRealClosedLoop(Flywheel wheel, double[] gains) throws InterruptedException {
        double maxRpm = wheel.maxTargetRpmAtBattery();
        if (maxRpm < 1600.0) return new double[]{Double.NaN, Double.NaN, Double.NaN};
        double baseRpm = Math.max(1100.0, 0.58 * maxRpm);
        double highRpm = Math.min(0.92 * maxRpm, 0.72 * maxRpm);
        if (highRpm - baseRpm < 150.0) return new double[]{Double.NaN, Double.NaN, Double.NaN};

        try {
            wheel.setRecoveryBoostEnabled(false);
            wheel.setPidGains(POSITIONING_PID);
            double[] hold = {0};
            runFor(3.0, (t, dt) -> {
                wheel.sample();
                if (wheel.faulted()) return false;
                wheel.requestRpm(baseRpm);
                if (Math.abs(wheel.rpm() - baseRpm) <= Math.max(70.0, 0.035 * baseRpm)) hold[0] += dt;
                else hold[0] = 0.0;
                show("PID 真机复测 · 预热", "目标 %.0f / 当前 %.0f RPM", baseRpm, wheel.rpm());
                return hold[0] < 0.20;
            });
            if (!active() || wheel.faulted()) return new double[]{Double.NaN, Double.NaN, Double.NaN};

            wheel.setPidGains(gains);
            double[] stepStats = {0.0, 0.0, 0.0}; // [maxOverRpm, tailTime, tailAbsErrSum]
            runFor(1.8, (t, dt) -> {
                wheel.sample();
                if (wheel.faulted()) return false;
                wheel.requestRpm(highRpm);
                double rpm = wheel.rpm();
                stepStats[0] = Math.max(stepStats[0], rpm - highRpm);
                if (t >= 1.2) {
                    stepStats[1] += dt;
                    stepStats[2] += Math.abs(rpm - highRpm) * dt;
                }
                show("PID 真机复测 · 阶跃", "目标 %.0f / 当前 %.0f RPM / %.2f V", highRpm, rpm, wheel.deliveredVolts());
                return true;
            });
            if (!active() || wheel.faulted()) return new double[]{Double.NaN, Double.NaN, Double.NaN};

            double dropTarget = highRpm - Maths.clip(0.08 * highRpm, 170.0, 260.0);
            runFor(0.55, (t, dt) -> {
                wheel.sample();
                if (wheel.faulted()) return false;
                wheel.pulseCoast();
                show("PID 真机复测 · 模拟掉速", "%.0f / 目标 %.0f RPM", wheel.rpm(), highRpm);
                return wheel.rpm() > dropTarget;
            });
            if (!active() || wheel.faulted()) return new double[]{Double.NaN, Double.NaN, Double.NaN};

            double[] rec = {0.0, 1.8, 0.0}; // [quietTime, settleSec, doneFlag]
            runFor(1.8, (t, dt) -> {
                wheel.sample();
                if (wheel.faulted()) return false;
                wheel.requestRpm(highRpm);
                double rpm = wheel.rpm();
                stepStats[0] = Math.max(stepStats[0], rpm - highRpm);
                if (Math.abs(rpm - highRpm) <= Math.max(60.0, 0.025 * highRpm)) {
                    rec[0] += dt;
                    if (rec[2] == 0.0 && rec[0] >= 0.15) {
                        rec[1] = Math.max(0.0, t - 0.15);
                        rec[2] = 1.0;
                    }
                } else {
                    rec[0] = 0.0;
                }
                show("PID 真机复测 · 掉速恢复", "目标 %.0f / 当前 %.0f RPM", highRpm, rpm);
                return rec[2] == 0.0;
            });
            double steadyErr = stepStats[1] > 0.05 ? stepStats[2] / stepStats[1] : Math.abs(wheel.rpm() - highRpm);
            return new double[]{stepStats[0], rec[1], steadyErr};
        } finally {
            wheel.setRecoveryBoostEnabled(true);
            wheel.stop();
        }
    }

    private void testRecovery(Flywheel wheel) throws InterruptedException {
        Intake intake = new Intake(hardwareMap, battery);
        intake.setIdleReverseEnabled(false);
        intake.setChuteIdleEnabled(false);
        double target = Math.min(RobotConfig.FLYWHEEL_TARGET_RPM, 0.96 * wheel.maxTargetRpmAtBattery());
        double[] drop = {Double.NaN, 0};
        boolean[] feeding = {false};
        try {
            runFor(15, (time, dt) -> {
                wheel.sample();
                if (wheel.faulted()) return false;
                wheel.requestRpm(target);
                double rpm = wheel.rpm();
                boolean held = gamepad1.right_trigger > 0.10;
                boolean ready = Math.abs(rpm - target) <= 0.05 * target;
                show("三球回速测试，停稳后按住 RT，B 停止", "%.0f / %.0f RPM，已恢复 %d 球", rpm, target, recoveries.size());
                if (feeding[0] && !held) return false;
                if (!feeding[0] && (!held || !ready || !intake.readyToFeed())) return true;
                if (!wheel.feed(true)) return false;
                intake.set(false, held, true, false);
                feeding[0] = true;
                if (!Double.isFinite(drop[0]) && rpm < 0.95 * target) {
                    drop[0] = time;
                    drop[1] = rpm;
                } else if (Double.isFinite(drop[0])) {
                    drop[1] = Math.min(drop[1], rpm);
                    if (ready || rpm > target) {
                        recordRecovery(drop[1], 1000 * (time - drop[0]));
                        drop[0] = Double.NaN;
                    }
                }
                return recoveries.size() < 3;
            });
            if (Double.isFinite(drop[0])) recordRecovery(drop[1], -1);
            if (recoveries.isEmpty()) telemetry.log().add("未检测到超过 5% 的掉速事件。");
        } finally {
            wheel.stop();
            intake.stop();
        }
    }

    private void recordRecovery(double minimum, double millis) {
        String value = String.format(Locale.ROOT, "第 %d 次掉速：最低 %.0f RPM，%s",
                recoveries.size() + 1, minimum, millis < 0 ? "结束时未恢复" : String.format(Locale.ROOT, "%.0f ms 恢复", millis));
        recoveries.add(value);
        telemetry.log().add("%s", value);
    }
}
