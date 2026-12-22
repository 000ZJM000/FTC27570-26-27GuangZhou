package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.biobuzz.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.biobuzz.core.ControlLoop;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.localization.PinpointPose;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Drive;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Drive.TurnLinearity;

import java.util.Locale;

/**
 * Pure field-centric (headless) drivetrain test OpMode.
 * Only initializes chassis motors m-1..m-4 (plus optional Pinpoint / Hub IMU for heading),
 * without touching turret, intake, flywheel, blocker, task servos, or LEDs.
 */
@TeleOp(name = "纯无头底盘测试 (仅m1-m4)", group = "BIOBUZZ 诊断")
public final class PureHeadlessDriveOp extends LinearOpMode {
    private static final double[] SPEED_CAPS = {0.50, 0.75, 1.00};

    private enum HeadingSource { PINPOINT, HUB_IMU }

    @Override public void runOpMode() throws InterruptedException {
        CalibrationStore store = new CalibrationStore(hardwareMap.appContext);
        TurnLinearity turnLinearity = TurnLinearity.load(store);
        BatteryVoltage battery = new BatteryVoltage(hardwareMap);

        // Initialize ONLY m-1..m-4 drive motors + optional heading sensors
        Drive drive = new Drive(hardwareMap);
        PinpointPose pinpoint = new PinpointPose(hardwareMap, battery);
        boolean hasPinpoint = pinpoint.startImu();
        IMU hubImu = hardwareMap.tryGet(IMU.class, "imu");
        boolean hubMountDefault = true; // RobotConfig: Logo BACKWARD / USB UP
        boolean hasHubImu = initHubImu(hubImu, hubMountDefault);

        HeadingSource source = hasPinpoint ? HeadingSource.PINPOINT : HeadingSource.HUB_IMU;
        boolean headless = true;
        boolean useTurnLinearity = turnLinearity.calibrated();
        int speedIdx = 2; // default 100%
        double driverYawZero = 0.0;

        boolean lastHubYawInit = false;
        double lastHubYawRaw = 0.0;
        double hubYawUnwrapped = 0.0;

        try (ControlLoop loop = new ControlLoop(hardwareMap)) {
            while (opModeInInit()) {
                double now = loop.beginFrame();
                battery.update(now);
                pinpoint.update();
                if (pinpoint.headingValid && !pinpoint.headingUsable()) {
                    pinpoint.anchor(0, 0, 0);
                }
                telemetry.addLine("纯无头测试：仅初始化底盘 m-1..m-4（不初始化云台/飞轮/吸球/尾灯）");
                telemetry.addData("Pinpoint", hasPinpoint ? pinpoint.status : "未配置");
                telemetry.addData("Hub 内置 IMU", hasHubImu ? "就绪 (" + mountLabel(hubMountDefault) + ")" : "不可用");
                telemetry.addData("07 转向线性映射", turnLinearity.summary());
                telemetry.addData("电压", battery.measured() ? String.format(Locale.ROOT, "%.2f V", battery.volts()) : "等待读数");
                telemetry.addLine("保持车身静止等待 IMU 校零后按 START");
                telemetry.update();
                sleep(25);
            }
            if (isStopRequested()) return;

            boolean lastA = gamepad1.a, lastB = gamepad1.b, lastX = gamepad1.x, lastY = gamepad1.y;
            boolean lastUp = gamepad1.dpad_up, lastDown = gamepad1.dpad_down;
            boolean lastLeft = gamepad1.dpad_left, lastRight = gamepad1.dpad_right;
            double nextDisplay = 0.0;
            double previous = Maths.time();
            double loopHz = 0.0;

            while (opModeIsActive()) {
                double now = loop.beginFrame();
                double dt = now - previous;
                if (dt > 0) loopHz += 0.1 * (1.0 / dt - loopHz);
                previous = now;
                battery.update(now);

                if (hasPinpoint) {
                    pinpoint.update();
                    if (pinpoint.headingValid && !pinpoint.headingUsable()) {
                        pinpoint.anchor(0, 0, 0);
                    }
                }

                // Auto-switch if active source unavailable
                boolean pinpointOk = hasPinpoint && pinpoint.headingUsable();
                if (source == HeadingSource.PINPOINT && !pinpointOk && hasHubImu) {
                    source = HeadingSource.HUB_IMU;
                } else if (source == HeadingSource.HUB_IMU && !hasHubImu && pinpointOk) {
                    source = HeadingSource.PINPOINT;
                }

                // Read Hub IMU continuously so heading stays unwrapped
                double hubRate = 0.0;
                if (hasHubImu) {
                    try {
                        double raw = hubImu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                        hubRate = hubImu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;
                        if (Double.isFinite(raw)) {
                            if (!lastHubYawInit) {
                                hubYawUnwrapped = raw;
                                lastHubYawRaw = raw;
                                lastHubYawInit = true;
                            } else {
                                hubYawUnwrapped += Maths.wrap(raw - lastHubYawRaw);
                                lastHubYawRaw = raw;
                            }
                        }
                    } catch (RuntimeException ignored) {
                        hasHubImu = false;
                    }
                }

                // Button edge handling
                boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
                boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
                boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;

                if (x && !lastX) headless = !headless;
                if (y && !lastY) useTurnLinearity = !useTurnLinearity;
                if (left && !lastLeft) speedIdx = (speedIdx + SPEED_CAPS.length - 1) % SPEED_CAPS.length;
                if (right && !lastRight) speedIdx = (speedIdx + 1) % SPEED_CAPS.length;
                if (up && !lastUp && hasPinpoint && hasHubImu) {
                    source = (source == HeadingSource.PINPOINT) ? HeadingSource.HUB_IMU : HeadingSource.PINPOINT;
                    driverYawZero = (source == HeadingSource.PINPOINT && pinpointOk) ? pinpoint.heading : hubYawUnwrapped;
                }
                if (down && !lastDown && hubImu != null) {
                    hubMountDefault = !hubMountDefault;
                    hasHubImu = initHubImu(hubImu, hubMountDefault);
                    lastHubYawInit = false;
                    hubYawUnwrapped = 0.0;
                    if (source == HeadingSource.HUB_IMU) driverYawZero = 0.0;
                }

                boolean activeHeadingValid = (source == HeadingSource.PINPOINT) ? pinpointOk : hasHubImu;
                double currentHeading = (source == HeadingSource.PINPOINT) ? pinpoint.heading : hubYawUnwrapped;
                double currentYawRate = (source == HeadingSource.PINPOINT) ? pinpoint.yawRate : hubRate;

                if (a && !lastA && activeHeadingValid) {
                    driverYawZero = currentHeading;
                    gamepad1.rumble(100);
                }
                if (b && !lastB) {
                    if (source == HeadingSource.PINPOINT && hasPinpoint) {
                        pinpoint.startImu();
                        driverYawZero = 0.0;
                    } else if (hasHubImu) {
                        hubImu.resetYaw();
                        lastHubYawInit = false;
                        hubYawUnwrapped = 0.0;
                        driverYawZero = 0.0;
                    }
                    gamepad1.rumble(120);
                }

                lastA = a;
                lastB = b;
                lastX = x;
                lastY = y;
                lastUp = up;
                lastDown = down;
                lastLeft = left;
                lastRight = right;

                double f = Maths.deadband(-gamepad1.left_stick_y);
                double l = Maths.deadband(-gamepad1.left_stick_x);
                double rawTurn = Maths.deadband(-gamepad1.right_stick_x);
                double limit = SPEED_CAPS[speedIdx];
                double turnLimit = Math.min(limit, Maths.clip(RobotConfig.DRIVE_TURN_MAX_POWER, 0.10, 1.0));
                double turn = (useTurnLinearity && turnLinearity.calibrated())
                        ? turnLinearity.mapDuty(rawTurn, f, l, battery, turnLimit)
                        : Maths.clip(rawTurn, -1.0, 1.0) * turnLimit;

                double effectiveTurn;
                boolean actuallyHeadless = headless && activeHeadingValid;
                if (actuallyHeadless) {
                    effectiveTurn = drive.field(f, l, turn, currentHeading - driverYawZero, limit);
                } else {
                    effectiveTurn = drive.robot(f, l, turn, limit);
                }

                if (now >= nextDisplay) {
                    nextDisplay = now + 0.12;
                    telemetry.addData("模式", actuallyHeadless ? "无头模式 (Field-Centric)"
                            : (headless ? "等待航向，暂回退车头模式" : "车头模式 (Robot-Centric)"));
                    telemetry.addData("航向来源", "%s (%s)",
                            source == HeadingSource.PINPOINT ? "Pinpoint" : "Hub IMU " + mountLabel(hubMountDefault),
                            activeHeadingValid ? "有效" : "未就绪");
                    telemetry.addData("相对无头零点 / 原始航向 / 角速度", "%+.1f° / %+.1f° / %+.0f°/s",
                            Math.toDegrees(Maths.wrap(currentHeading - driverYawZero)),
                            Math.toDegrees(Maths.wrap(currentHeading)),
                            Math.toDegrees(currentYawRate));
                    telemetry.addData("功率上限 / 转向映射", "%.0f%% | %s | %.0f Hz",
                            100 * limit,
                            (useTurnLinearity && turnLinearity.calibrated()) ? "07线性已开启" : "直通",
                            loopHz);
                    telemetry.addData("摇杆 前/左/转(实发)", "%+.2f / %+.2f / %+.2f (%+.2f)",
                            f, l, rawTurn, effectiveTurn);
                    if (battery.measured()) telemetry.addData("电压", "%.2f V", battery.volts());
                    telemetry.addLine("左摇杆平移 | 右摇杆旋转 | A 无头正前归零 | B 重校航向源 | X 切无头/车头");
                    telemetry.addLine("Y 切07映射 | 左右切限速(50/75/100%) | 上切Pinpoint/IMU | 下切Hub安装方向");
                    telemetry.update();
                }
            }
        } finally {
            drive.stop();
        }
    }

    private static boolean initHubImu(IMU imu, boolean useRobotDefault) {
        if (imu == null) return false;
        try {
            LogoFacingDirection logo = useRobotDefault
                    ? (RobotConfig.HUB_IMU_LOGO_DIR != null ? RobotConfig.HUB_IMU_LOGO_DIR : RobotConfig.HUB_LOGO_FACING)
                    : LogoFacingDirection.UP;
            UsbFacingDirection usb = useRobotDefault
                    ? (RobotConfig.HUB_IMU_USB_DIR != null ? RobotConfig.HUB_IMU_USB_DIR : RobotConfig.HUB_USB_FACING)
                    : UsbFacingDirection.FORWARD;
            return imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logo, usb)));
        } catch (RuntimeException unavailable) {
            return false;
        }
    }

    private static String mountLabel(boolean useRobotDefault) {
        return useRobotDefault ? "Logo后/USB上" : "Logo上/USB前";
    }
}
