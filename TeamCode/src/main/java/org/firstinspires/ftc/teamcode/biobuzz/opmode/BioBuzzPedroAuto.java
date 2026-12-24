package org.firstinspires.ftc.teamcode.biobuzz.opmode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.biobuzz.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.biobuzz.config.PedroConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.PedroTuningResult;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotStateStorage;
import org.firstinspires.ftc.teamcode.biobuzz.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.biobuzz.core.ControlLoop;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.localization.PedroPinpointLocalizer;
import org.firstinspires.ftc.teamcode.biobuzz.localization.PinpointPose;
import org.firstinspires.ftc.teamcode.biobuzz.shooting.Aiming.AutoVolley;
import org.firstinspires.ftc.teamcode.biobuzz.shooting.Aiming.CornerAim;
import org.firstinspires.ftc.teamcode.biobuzz.shooting.Aiming.FieldTargets;
import org.firstinspires.ftc.teamcode.biobuzz.shooting.Aiming.ShotSequence;
import org.firstinspires.ftc.teamcode.biobuzz.shooting.Aiming.ShotSweep;
import org.firstinspires.ftc.teamcode.biobuzz.shooting.ShotMap;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Drive;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Intake.TaskServos;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.RearStatusLed;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;
import org.json.JSONException;

import java.io.IOException;
import java.util.function.Supplier;

@Autonomous(name = "BIOBUZZ Pedro 吸两组设三组2T", group = "BIOBUZZ")
public class BioBuzzPedroAuto extends LinearOpMode {
    enum AutoMode { TWO_GROUP_9_LEG, WAIT_SHOOT_PARK, DIRECT_PARK_FAR, DIRECT_PARK_NEAR, V2_2T4S, THREE_T5S }

    private static final double PINPOINT_PAUSE_SECONDS = 0.25;
    private static final long TIMEOUT_BRAKE_MS = 100;
    private static final long FINAL_SHOOT_WINDOW_MS = 2000L;
    private static final double MATCH_FEED_SECONDS = 1.0;
    private static final double MATCH_INTAKE_TAIL_SECONDS = 1.0;

    private enum LegResult { REACHED, TIMED_OUT, STOPPED }
    private enum Sprint { NONE, SHORT, STRAIGHT, RIGHT }

    private static final class LegActions {
        final Sprint sprint;
        final boolean shoot;
        final double frontProgress;
        final boolean lowerFront;

        LegActions(Sprint sprint, boolean shoot) {
            this(sprint, shoot, 0, false);
        }

        LegActions(Sprint sprint, boolean shoot, double frontProgress, boolean lowerFront) {
            this.sprint = sprint;
            this.shoot = shoot;
            this.frontProgress = frontProgress;
            this.lowerFront = lowerFront;
        }
    }

    private static final LegActions[] V2_2T4S_ACTIONS = {
            new LegActions(Sprint.NONE, true),
            new LegActions(Sprint.RIGHT, false),
            new LegActions(Sprint.NONE, true),
            new LegActions(Sprint.SHORT, true, 0.3, true),
            new LegActions(Sprint.SHORT, false),
            new LegActions(Sprint.NONE, true, 0.3, false),
            new LegActions(Sprint.NONE, false)
    };

    private static final LegActions[] THREE_T5S_ACTIONS = {
            new LegActions(Sprint.NONE, true),
            new LegActions(Sprint.SHORT, true, 0.8, true),
            new LegActions(Sprint.STRAIGHT, false, 0.2, false),
            new LegActions(Sprint.NONE, true),
            new LegActions(Sprint.RIGHT, false),
            new LegActions(Sprint.NONE, true),
            new LegActions(Sprint.SHORT, false, 0.2, true),
            new LegActions(Sprint.NONE, true, 0.2, false),
            new LegActions(Sprint.NONE, false)
    };

    private final AutoMode autoMode;

    public BioBuzzPedroAuto() {
        this(AutoMode.TWO_GROUP_9_LEG);
    }

    protected BioBuzzPedroAuto(AutoMode autoMode) {
        this.autoMode = autoMode;
    }

    private boolean isRouteOnlyMode() {
        return autoMode == AutoMode.DIRECT_PARK_FAR || autoMode == AutoMode.DIRECT_PARK_NEAR;
    }

    private LegActions[] matchActions() {
        switch (autoMode) {
            case V2_2T4S:
                return V2_2T4S_ACTIONS;
            case THREE_T5S:
                return THREE_T5S_ACTIONS;
            default:
                return null;
        }
    }

    private String routeAsset() {
        switch (autoMode) {
            case WAIT_SHOOT_PARK:
                return PedroRoute.WAIT_SHOOT_PARK_ASSET;
            case DIRECT_PARK_FAR:
                return PedroRoute.DIRECT_PARK_FAR_ASSET;
            case DIRECT_PARK_NEAR:
                return PedroRoute.DIRECT_PARK_NEAR_ASSET;
            case V2_2T4S:
                return PedroRoute.V2_2T4S_ASSET;
            case THREE_T5S:
                return PedroRoute.THREE_T5S_ASSET;
            default:
                return PedroRoute.ASSET;
        }
    }

    @Override public void runOpMode() throws InterruptedException {
        RobotStateStorage.clearAutoPose();
        BatteryVoltage battery = new BatteryVoltage(hardwareMap);
        PinpointPose pinpoint = new PinpointPose(hardwareMap, battery);
        RearStatusLed lights = RearStatusLed.open(hardwareMap);
        PedroDrive mecanum = null;
        Mechanisms mechanisms = null;
        String status;
        boolean routeFinishedCleanly = false;
        LegActions[] routeActions = matchActions();
        String matchName = autoMode == AutoMode.THREE_T5S ? "3T5S" : "V2-2T4S";
        try (ControlLoop loop = new ControlLoop(hardwareMap)) {
            mechanisms = new Mechanisms(hardwareMap, telemetry, battery, pinpoint, lights, routeActions != null);
            PedroRoute route = PedroRoute.load(hardwareMap.appContext.getAssets(), routeAsset());
            if (autoMode == AutoMode.TWO_GROUP_9_LEG && route.legs.size() != 9) {
                throw new JSONException("机构流程需要 9 段 PP 路径");
            }
            if (routeActions != null && route.legs.size() != routeActions.length) {
                throw new JSONException(matchName + " 机构流程需要 " + routeActions.length + " 段 PP 路径");
            }
            if (autoMode == AutoMode.WAIT_SHOOT_PARK && route.legs.size() < 2) {
                throw new JSONException("等待打预制 Park 流程至少需要 2 段 PP 路径");
            }
            if (isRouteOnlyMode() && route.legs.isEmpty()) {
                throw new JSONException("纯路径流程至少需要 1 段 PP 路径");
            }
            mecanum = new PedroDrive(hardwareMap);
            mecanum.stop(true);
            PedroPinpointLocalizer localizer = new PedroPinpointLocalizer(pinpoint);
            CalibrationStore store = new CalibrationStore(hardwareMap.appContext);
            PedroTuningResult tuning = PedroTuningResult.load(store);
            Follower follower = new Follower(localizer, mecanum, new Foresight(PedroConfig.foresightConfig(tuning)));

            boolean started = false;
            boolean initAnchored = false;
            double nextInit = 0;
            Pose firstEnd = route.legs.get(0).path.endPose();
            Pose end = route.legs.get(route.legs.size() - 1).path.endPose();
            while (opModeInInit()) {
                double now = loop.beginFrame();
                if (!started && now >= nextInit) {
                    started = pinpoint.startImu();
                    nextInit = now + 1;
                }
                localizer.sample();
                if (!initAnchored) initAnchored = PedroPinpointLocalizer.anchorRouteStart(pinpoint, route.start);
                telemetry.addData("Pinpoint", pinpoint.status);
                telemetry.addData("Hub IMU 备援", pinpoint.hubImuSummary());
                telemetry.addData("Pedro 参数来源", tuning != null ? "本机 AutoTune"
                        : store.hasJsonFile(PedroTuningResult.FILE_NAME) ? "AutoTune 文件无效，使用 RobotConfig" : "RobotConfig 默认值");
                if (tuning != null) {
                    telemetry.addData("Pedro 前向 / 横向 kP (主/次)", "%.4f / %.4f · %.4f / %.4f",
                            tuning.forwardPrimaryP, tuning.forwardSecondaryP, tuning.strafePrimaryP, tuning.strafeSecondaryP);
                    telemetry.addData("Pedro 航向 kP / 最大速度 (in/s)", "%.4f · %.1f / %.1f",
                            tuning.headingP, tuning.forwardVelocity, tuning.strafeVelocity);
                }
                telemetry.addData("FR / FL", mechanisms.frontStatus());
                telemetry.addData("尾灯 / 距离传感器", lights.statusSummary());
                telemetry.addData("射击数据", mechanisms.shotMapStatus());
                if (isRouteOnlyMode()) {
                    telemetry.addData("模式", "纯路径运行，共 %d 段，FR/FL 保持初始化位置", route.legs.size());
                } else if (routeActions != null) {
                    telemetry.addData("模式", "%s / %d 段路径", matchName, route.legs.size());
                }
                telemetry.addData("PP 等比放大", "%.1f → %.0f in (×%.4f)",
                        route.sourceFieldInches, RobotConfig.FIELD_SIZE_INCHES, route.scale);
                telemetry.addData("起点 前(X) / 右 / PP(Y) / 车头", "%.2f / %.2f / %.2f in / %.0f°",
                        route.start.x(), RobotConfig.FIELD_SIZE_INCHES - route.start.y(),
                        route.start.y(), Math.toDegrees(route.start.heading()));
                if (autoMode == AutoMode.WAIT_SHOOT_PARK) {
                    long totalWaitMs = Math.max(0L, route.legs.get(0).waitBefore + route.legs.get(0).waitAfter);
                    long preWaitMs = Math.max(0L, totalWaitMs - FINAL_SHOOT_WINDOW_MS);
                    telemetry.addData("等待 / 射击", "总等待 %.1f s（静候 %.1f s + 最后 %.1f s 射球后 Park）",
                            totalWaitMs / 1000.0, preWaitMs / 1000.0, FINAL_SHOOT_WINDOW_MS / 1000.0);
                }
                telemetry.addData("第 1 段末端车头", "%.0f°", Math.toDegrees(firstEnd.heading()));
                telemetry.addData("终点 前(X) / 右 / PP(Y) / 车头", "%.2f / %.2f / %.2f in / %.0f°",
                        end.x(), RobotConfig.FIELD_SIZE_INCHES - end.y(),
                        end.y(), Math.toDegrees(end.heading()));
                telemetry.addLine("144×144in 操作手视角 | 红=前(+X) · 蓝=右(144-Y) | 0°朝前 · 180°朝后");
                telemetry.addLine("保持底盘静止（云台 ±180° 绝对舵机无需手摆寻零）后 START");
                telemetry.update();
                lights.tick();
                sleep(25);
            }
            if (isStopRequested()) return;

            double settleDeadline = Maths.time() + 0.6;
            while (!initAnchored && opModeIsActive() && Maths.time() < settleDeadline) {
                loop.beginFrame();
                localizer.sample();
                initAnchored = PedroPinpointLocalizer.anchorRouteStart(pinpoint, route.start);
                lights.tick();
                if (!initAnchored) sleep(10);
            }
            if (!initAnchored || !pinpoint.positionValid) {
                throw new IllegalStateException("Pinpoint 定位未就绪：" + pinpoint.status);
            }
            boolean routeOnly = isRouteOnlyMode();
            mechanisms.start(!routeOnly, routeOnly);
            recordState(pinpoint, mechanisms);
            if (autoMode == AutoMode.WAIT_SHOOT_PARK) {
                status = runWaitShootPark(route, follower, mecanum, localizer, loop, pinpoint, mechanisms);
            } else if (routeActions != null) {
                status = runMatchRoute(matchName, route, routeActions, follower, mecanum, localizer,
                        loop, pinpoint, mechanisms);
            } else if (routeOnly) {
                status = runRouteOnly(route, follower, mecanum, localizer, loop, pinpoint, mechanisms);
                routeFinishedCleanly = status != null;
            } else {
                status = runTwoGroupNineLeg(route, follower, mecanum, localizer, loop, pinpoint, mechanisms);
            }
            if (status == null) return;
        } catch (IOException | JSONException | RuntimeException failure) {
            status = "自动停止：" + failure.getMessage();
        } finally {
            final PedroDrive driveToStop = mecanum;
            if (driveToStop != null) ControlLoop.safeStop("Pedro 底盘", () -> driveToStop.stop(true));
            if (mechanisms != null) mechanisms.stop();
            ControlLoop.disableAllServos(hardwareMap);
            ControlLoop.safeStop("尾灯", lights::stop);
            recordState(pinpoint, mechanisms);
        }

        if (isRouteOnlyMode() && routeFinishedCleanly) {
            telemetry.addData("自动接续", RobotStateStorage.hasAutoPose()
                    ? "已保存位姿与航向，可直接进手动" : "接续数据不完整");
            telemetry.addLine(status + "，程序已自动结束");
            telemetry.update();
            return;
        }

        while (!isStopRequested()) {
            pinpoint.update();
            lights.tick();
            recordState(pinpoint, mechanisms);
            if (pinpoint.hasPositionAnchor()) {
                telemetry.addData("Pinpoint 前 / 右 / 车头 (144in)", "%.1f / %.1f in / %+.1f°",
                        pinpoint.forwardInches(), pinpoint.rightInches(),
                        Math.toDegrees(pinpoint.heading));
            }
            telemetry.addData("Pinpoint", pinpoint.status);
            if (pinpoint.usingHubImu || pinpoint.hubFallbackEvents > 0 || pinpoint.hubImuMismatch()) {
                telemetry.addData("Hub IMU 备援", pinpoint.hubImuSummary());
            }
            telemetry.addData("自动接续", RobotStateStorage.hasAutoPose()
                    ? "已保存位姿与航向，可直接进手动" : "接续数据不完整");
            telemetry.addLine(status);
            telemetry.update();
            sleep(50);
        }
    }

    private String runMatchRoute(String matchName, PedroRoute route, LegActions[] actions,
                                 Follower follower, PedroDrive mecanum, PedroPinpointLocalizer localizer,
                                 ControlLoop loop, PinpointPose pinpoint, Mechanisms mechanisms)
            throws InterruptedException {
        int timedOut = 0;
        boolean rejoin = false;
        for (int index = 0; index < route.legs.size(); index++) {
            if (!opModeIsActive()) return null;
            PedroRoute.Leg leg = route.legs.get(index);
            LegActions action = actions[index];
            String name = String.format("%d/%d %s", index + 1, route.legs.size(), leg.name);
            Runnable frontAction = action.frontProgress > 0
                    ? () -> mechanisms.lowerFront(action.lowerFront) : null;
            LegResult result = followLeg(follower, mecanum, pinpoint, leg, name, rejoin, false,
                    loop, mechanisms, action.frontProgress, frontAction);
            if (result == LegResult.STOPPED) return null;
            rejoin = result == LegResult.TIMED_OUT;
            if (rejoin) {
                timedOut++;
                Pose target = leg.path.endPose();
                Pose measured = follower.pose();
                telemetry.log().add("%s 未到位，超时。偏差 %.2f in / %.1f°", name,
                        measured.distance(target), Math.toDegrees(Maths.wrap(target.heading() - measured.heading())));
                telemetry.update();
                if (!waitAtStop(TIMEOUT_BRAKE_MS, localizer, loop, pinpoint, mechanisms)) return null;
                if (frontAction != null) frontAction.run();
            }

            if (action.sprint != Sprint.NONE) {
                if (!runCollectionSprint(action.sprint, leg.path.endPose(), name, mecanum, localizer,
                        loop, pinpoint, mechanisms)) return null;
                rejoin = true;
            }
            if (action.shoot) {
                if (!shootWithManualTrigger(name + " 射击", localizer, loop, pinpoint, mechanisms)) return null;
            }
        }
        return timedOut == 0 ? matchName + " 完成"
                : String.format("%s 执行结束，超时跳过 %d 段", matchName, timedOut);
    }

    private boolean runCollectionSprint(Sprint sprint, Pose target, String name, PedroDrive drive,
                                         PedroPinpointLocalizer localizer, ControlLoop loop,
                                         PinpointPose pinpoint, Mechanisms mechanisms) throws InterruptedException {
        mechanisms.collect(true);
        if (sprint == Sprint.SHORT) {
            if (!sprintWithHeadingHold(new double[]{0.8}, new double[]{0.2}, 0, true, target, name + " 前冲",
                    drive, localizer, loop, pinpoint, mechanisms)) return false;
            if (!waitAtStop(200, name + " 前冲后等待", localizer, loop, pinpoint, mechanisms)) return false;
            if (!sprintWithHeadingHold(new double[]{0.3, 0.7}, new double[]{-0.15, 0.2},
                    0, true, target, name + " 后退再冲",
                    drive, localizer, loop, pinpoint, mechanisms)) return false;
            mechanisms.stopCollectingAfter(MATCH_INTAKE_TAIL_SECONDS);
            return true;
        }
        double leftPower = sprint == Sprint.RIGHT ? -0.2 : 0.0;
        return sprintWithHeadingHold(new double[]{1.5, 0.3, 0.5}, new double[]{0.4, -0.3, 0.4},
                leftPower, false, target, name, drive, localizer, loop, pinpoint, mechanisms);
    }

    private boolean sprintWithHeadingHold(double[] durations, double[] forwardPowers,
                                           double leftPower, boolean holdLateralPosition, Pose target, String name,
                                           PedroDrive drive, PedroPinpointLocalizer localizer,
                                           ControlLoop loop, PinpointPose pinpoint, Mechanisms mechanisms) {
        double started = Maths.time();
        int phase = 0;
        double phaseStarted = started;
        double phaseUntil = started + durations[0];
        double nextDisplay = started;
        double invalidSince = Double.NaN;
        double cos = Math.cos(target.heading());
        double sin = Math.sin(target.heading());
        try {
            while (opModeIsActive()) {
                double frame = loop.beginFrame();
                while (frame >= phaseUntil && phase < durations.length - 1) {
                    phase++;
                    phaseStarted = phaseUntil;
                    phaseUntil = phaseStarted + durations[phase];
                }
                if (frame >= phaseUntil) break;
                double power = forwardPowers[phase];
                double correctionBudget = 1.0 - Math.abs(power);
                boolean positionValid = localizer.sample();
                recordState(pinpoint, mechanisms);
                if (isStopRequested()) return false;
                if (!positionValid || !pinpoint.headingUsable()) {
                    drive.stop(true);
                    if (!Double.isFinite(invalidSince)) invalidSince = frame;
                    if (frame - invalidSince >= PINPOINT_PAUSE_SECONDS) {
                        throw new IllegalStateException("冲刺定位失效：" + pinpoint.status);
                    }
                    mechanisms.update(frame, true, 0, false);
                    continue;
                }
                invalidSince = Double.NaN;
                Pose measured = localizer.state().pose();
                // Project position error onto the left axis of the planned sprint line.
                double lateralError = -sin * (target.x() - measured.x()) + cos * (target.y() - measured.y());
                double headingError = Maths.wrap(target.heading() - measured.heading());
                double turn = RobotConfig.PEDRO_HEADING_P * headingError;
                double strafe;
                if (leftPower != 0) {
                    // Track the commanded lateral velocity while preserving heading.
                    double lateralVelocity = (-Math.sin(measured.heading()) * pinpoint.forwardVelocity
                            + Math.cos(measured.heading()) * pinpoint.leftVelocity) / PedroPinpointLocalizer.MM_PER_INCH;
                    double maxStrafeVelocity = Math.max(1.0, RobotConfig.PEDRO_MAX_STRAFE_VEL);
                    double velocityError = leftPower - lateralVelocity / maxStrafeVelocity;
                    strafe = Maths.clip(leftPower + Maths.clip(0.25 * velocityError, -0.05, 0.05),
                            -correctionBudget, correctionBudget);
                    double turnBudget = correctionBudget - Math.abs(strafe);
                    turn = Maths.clip(turn, -turnBudget, turnBudget);
                } else if (holdLateralPosition) {
                    strafe = RobotConfig.PEDRO_STRAFE_P * lateralError * Math.cos(headingError);
                    double correction = Math.abs(strafe) + Math.abs(turn);
                    if (correction > correctionBudget) {
                        double scale = correctionBudget / correction;
                        strafe *= scale;
                        turn *= scale;
                    }
                } else {
                    strafe = 0;
                    turn = Maths.clip(turn, -correctionBudget, correctionBudget);
                }
                // Reserve correction headroom so wheel normalization preserves forward power.
                drive.applyDrive(new DrivePowers(power, strafe, turn));
                mechanisms.update(frame, false, drive.turn, false);
                if (frame >= nextDisplay) {
                    nextDisplay = frame + 0.12;
                    telemetry.addData("冲刺", "%s (%d/%d) %.2f / %.2f s，前向 %+.2f / 横移（左正）%+.2f",
                            name, phase + 1, durations.length, frame - phaseStarted, durations[phase], power, strafe);
                    telemetry.addData("航向误差", "%+.1f°", Math.toDegrees(headingError));
                    if (holdLateralPosition) telemetry.addData("横向误差", "%+.2f in", lateralError);
                    telemetry.update();
                }
            }
            return opModeIsActive();
        } finally {
            drive.stop(true);
        }
    }

    private boolean shootWithManualTrigger(String name, PedroPinpointLocalizer localizer, ControlLoop loop,
                                           PinpointPose pinpoint, Mechanisms mechanisms) {
        if (!opModeIsActive()) return false;
        if (!Double.isFinite(mechanisms.collectionStopAt)) mechanisms.collect(false);
        double started = Maths.time();
        double nextDisplay = started;
        double feedSeconds = 0;
        double feedingSince = Double.NaN;
        boolean complete = false;
        try {
            while (opModeIsActive()) {
                double frame = loop.beginFrame();
                double delivered = feedSeconds + (Double.isFinite(feedingSince) ? frame - feedingSince : 0);
                if (delivered >= MATCH_FEED_SECONDS) {
                    complete = true;
                    break;
                }
                localizer.sample();
                recordState(pinpoint, mechanisms);
                if (isStopRequested()) return false;
                if (mechanisms.shot.isInterrupted()) mechanisms.stopFeeding();
                boolean feeding = mechanisms.update(frame, true, 0, true);
                double outputTime = Maths.time();
                if (feeding) {
                    if (!Double.isFinite(feedingSince)) feedingSince = outputTime;
                } else if (Double.isFinite(feedingSince)) {
                    feedSeconds += outputTime - feedingSince;
                    feedingSince = Double.NaN;
                }
                if (frame >= nextDisplay) {
                    nextDisplay = frame + 0.10;
                    telemetry.addData("自动射击 RT", "%s 已等待 %.2f s", name, frame - started);
                    telemetry.addData("实际供弹", "%.2f / %.2f s，%s", delivered, MATCH_FEED_SECONDS,
                            feeding ? "正在供弹" : mechanisms.shotStatus);
                    mechanisms.showStandby();
                    telemetry.update();
                }
            }
        } finally {
            mechanisms.stopFeeding();
        }
        if (complete) {
            telemetry.log().add("%s：实际供弹 %.2f 秒，完成", name, MATCH_FEED_SECONDS);
            telemetry.update();
        }
        return complete && opModeIsActive();
    }

    private String runRouteOnly(PedroRoute route, Follower follower, PedroDrive mecanum,
                                 PedroPinpointLocalizer localizer, ControlLoop loop,
                                 PinpointPose pinpoint, Mechanisms mechanisms) throws InterruptedException {
        int timedOut = 0;
        boolean rejoin = false;
        for (int index = 0; index < route.legs.size(); index++) {
            PedroRoute.Leg leg = route.legs.get(index);
            int number = index + 1;
            if (!waitAtStop(leg.waitBefore, localizer, loop, pinpoint, mechanisms)) return null;
            String name = String.format("%d/%d %s", number, route.legs.size(), leg.name);
            LegResult result = followLeg(follower, mecanum, pinpoint, leg, name, rejoin, false, loop, mechanisms);
            if (result == LegResult.STOPPED) return null;
            rejoin = result == LegResult.TIMED_OUT;
            if (rejoin) {
                timedOut++;
                Pose target = leg.path.endPose();
                Pose measured = follower.pose();
                telemetry.log().add("%s 未到位，持续低速，超时跳过底盘。偏差 %.2f in / %.1f°", name,
                        measured.distance(target), Math.toDegrees(Maths.wrap(target.heading() - measured.heading())));
                telemetry.update();
                if (!waitAtStop(TIMEOUT_BRAKE_MS, localizer, loop, pinpoint, mechanisms)) return null;
            }
            if (leg.waitAfter > 0 && !waitAtStop(leg.waitAfter, localizer, loop, pinpoint, mechanisms)) return null;
        }
        return timedOut == 0 ? "路径完成" : String.format("路线执行结束，超时跳过 %d 段", timedOut);
    }

    private String runTwoGroupNineLeg(PedroRoute route, Follower follower, PedroDrive mecanum,
                                      PedroPinpointLocalizer localizer, ControlLoop loop,
                                      PinpointPose pinpoint, Mechanisms mechanisms) throws InterruptedException {
        int timedOut = 0;
        boolean rejoin = false;
        for (int index = 0; index < route.legs.size(); index++) {
            PedroRoute.Leg leg = route.legs.get(index);
            int number = index + 1;
            if (number == 2 || number == 6) mechanisms.collect(true);
            if (number == 6) mechanisms.forceLowerFront(true);
            if (!waitAtStop(leg.waitBefore, localizer, loop, pinpoint, mechanisms)) return null;
            String name = String.format("%d/%d %s", number, route.legs.size(), leg.name);
            LegResult result = followLeg(follower, mecanum, pinpoint, leg, name, rejoin, number == 9, loop, mechanisms);
            if (result == LegResult.STOPPED) return null;
            if (number == 5) mechanisms.forceLowerFront(true);
            if (number == 7 || number == 9) mechanisms.forceLowerFront(false);
            if (number == 8) mechanisms.collect(false);
            boolean hasPush = number == 2 || number == 6;
            rejoin = result == LegResult.TIMED_OUT;
            if (rejoin) {
                timedOut++;
                Pose target = leg.path.endPose();
                Pose measured = follower.pose();
                telemetry.log().add("%s 未到位，持续低速，超时跳过底盘。偏差 %.2f in / %.1f°", name,
                        measured.distance(target), Math.toDegrees(Maths.wrap(target.heading() - measured.heading())));
                telemetry.update();
                if (!hasPush && !waitAtStop(TIMEOUT_BRAKE_MS, localizer, loop, pinpoint, mechanisms)) return null;
            }
            if (hasPush) {
                mechanisms.collect(true);
                if (number == 2) {
                    if (!driveForwardOpenLoop(RobotConfig.AUTO_LEG2_PUSH_SECONDS,
                            Math.abs(RobotConfig.AUTO_LEG2_PUSH_POWER),
                            name, mecanum, localizer, loop, pinpoint, mechanisms)) return null;
                } else {
                    int cycles = Math.max(0, RobotConfig.AUTO_LEG6_BUMP_CYCLES);
                    for (int cycle = 1; cycle <= cycles; cycle++) {
                        String cycleLabel = String.format("%s (%d/%d)", name, cycle, cycles);
                        if (!driveForwardOpenLoop(RobotConfig.AUTO_LEG6_BACK_SECONDS,
                                -Math.abs(RobotConfig.AUTO_LEG6_BUMP_POWER),
                                cycleLabel, mecanum, localizer, loop, pinpoint, mechanisms)) return null;
                        if (!driveForwardOpenLoop(RobotConfig.AUTO_LEG6_PUSH_SECONDS,
                                Math.abs(RobotConfig.AUTO_LEG6_BUMP_POWER),
                                cycleLabel, mecanum, localizer, loop, pinpoint, mechanisms)) return null;
                    }
                }
                rejoin = true;
            }
            if (number == 1 || number == 4 || number == 8) {
                if (number == 4) {
                    long delayMs = Math.round(Math.max(0.0, RobotConfig.AUTO_LEG4_SHOOT_DELAY_SECONDS) * 1000.0);
                    if (delayMs > 0 && !waitAtStop(delayMs, localizer, loop, pinpoint, mechanisms)) return null;
                }
                if (!shootAtStop(leg.waitAfter, name, localizer, loop, pinpoint, mechanisms)) return null;
            } else if (number == 2 || number == 5 || result == LegResult.REACHED || hasPush) {
                long waitMs = leg.waitAfter;
                if (number == 5) {
                    mechanisms.forceLowerFront(true);
                    long lowerSettleMs = Math.round(Math.max(0.0, RobotConfig.AUTO_FRONT_LOWER_SETTLE_SECONDS) * 1000.0);
                    waitMs = Math.max(waitMs, lowerSettleMs);
                    telemetry.log().add("路径 5 结束：放下 FR/FL（%s）", mechanisms.frontStatus());
                    telemetry.update();
                }
                if (waitMs > 0 && !waitAtStop(waitMs, localizer, loop, pinpoint, mechanisms)) return null;
            }
            if (number == 2) mechanisms.collect(false);
            if (number == 8) mechanisms.stopShooting();
        }
        return timedOut == 0 ? "路径完成" : String.format("路线执行结束，超时跳过 %d 段", timedOut);
    }

    private String runWaitShootPark(PedroRoute route, Follower follower, PedroDrive mecanum,
                                    PedroPinpointLocalizer localizer, ControlLoop loop,
                                    PinpointPose pinpoint, Mechanisms mechanisms) throws InterruptedException {
        int timedOut = 0;
        PedroRoute.Leg firstLeg = route.legs.get(0);
        String firstName = String.format("1/%d %s", route.legs.size(), firstLeg.name);
        LegResult firstResult = followLeg(follower, mecanum, pinpoint, firstLeg, firstName, false, false, loop, mechanisms);
        if (firstResult == LegResult.STOPPED) return null;
        boolean rejoin = firstResult == LegResult.TIMED_OUT;
        if (rejoin) {
            timedOut++;
            Pose target = firstLeg.path.endPose();
            Pose measured = follower.pose();
            telemetry.log().add("%s 未到位，持续低速，超时跳过底盘。偏差 %.2f in / %.1f°", firstName,
                    measured.distance(target), Math.toDegrees(Maths.wrap(target.heading() - measured.heading())));
            telemetry.update();
        }
        long totalWaitMs = Math.max(0L, firstLeg.waitBefore + firstLeg.waitAfter);
        long preWaitMs = Math.max(0L, totalWaitMs - FINAL_SHOOT_WINDOW_MS);
        if (!waitAtStop(preWaitMs, "等待发射倒计时", localizer, loop, pinpoint, mechanisms)) return null;
        if (!shootAtStop(FINAL_SHOOT_WINDOW_MS, "最后 2s 射出预制球", localizer, loop, pinpoint, mechanisms)) return null;
        mechanisms.stopShooting();

        for (int index = 1; index < route.legs.size(); index++) {
            PedroRoute.Leg leg = route.legs.get(index);
            int number = index + 1;
            if (!waitAtStop(leg.waitBefore, localizer, loop, pinpoint, mechanisms)) return null;
            String name = String.format("%d/%d %s", number, route.legs.size(), leg.name);
            boolean park = index == route.legs.size() - 1;
            LegResult result = followLeg(follower, mecanum, pinpoint, leg, name, rejoin, park, loop, mechanisms);
            if (result == LegResult.STOPPED) return null;
            rejoin = result == LegResult.TIMED_OUT;
            if (rejoin) {
                timedOut++;
                Pose target = leg.path.endPose();
                Pose measured = follower.pose();
                telemetry.log().add("%s 未到位，持续低速，超时跳过底盘。偏差 %.2f in / %.1f°", name,
                        measured.distance(target), Math.toDegrees(Maths.wrap(target.heading() - measured.heading())));
                telemetry.update();
            }
            if (leg.waitAfter > 0 && !waitAtStop(leg.waitAfter, localizer, loop, pinpoint, mechanisms)) return null;
        }
        return timedOut == 0 ? "路径完成" : String.format("路线执行结束，超时跳过 %d 段", timedOut);
    }

    private static void recordState(PinpointPose pinpoint, Mechanisms mechanisms) {
        if (pinpoint != null && pinpoint.headingUsable()) {
            if (pinpoint.hasPositionAnchor()) {
                RobotStateStorage.recordAutoPose(pinpoint.forward, pinpoint.left, pinpoint.heading);
            } else if (RobotStateStorage.hasAutoPose()) {
                RobotStateStorage.recordAutoPose(RobotStateStorage.autoForwardMm,
                        RobotStateStorage.autoLeftMm, pinpoint.heading);
            }
            if (RobotStateStorage.hasAutoPose()) {
                RobotStateStorage.autoHubImu = pinpoint.captureHubImuHandoff();
            }
        }
        if (mechanisms != null && mechanisms.hasTurretPhi()) {
            RobotStateStorage.recordTurretPhi(mechanisms.turretPhi());
        }
    }

    private boolean waitAtStop(long millis, PedroPinpointLocalizer localizer, ControlLoop loop,
                               PinpointPose pinpoint, Mechanisms mechanisms) throws InterruptedException {
        return waitAtStop(millis, null, localizer, loop, pinpoint, mechanisms);
    }

    private boolean waitAtStop(long millis, String label, PedroPinpointLocalizer localizer, ControlLoop loop,
                               PinpointPose pinpoint, Mechanisms mechanisms) throws InterruptedException {
        if (millis <= 0) return opModeIsActive();
        return holdAtStop(millis, label, null, localizer, loop, pinpoint, mechanisms);
    }

    private boolean driveForwardOpenLoop(double seconds, double power, String name, PedroDrive drive,
                                         PedroPinpointLocalizer localizer, ControlLoop loop,
                                         PinpointPose pinpoint, Mechanisms mechanisms) {
        if (seconds <= 0) return opModeIsActive();
        double clampedPower = Maths.clip(power, -1.0, 1.0);
        double started = Maths.time();
        double until = started + seconds;
        double nextDisplay = started;
        DrivePowers forward = new DrivePowers(clampedPower, 0, 0);
        try {
            while (opModeIsActive()) {
                double frame = loop.beginFrame();
                if (frame >= until) break;
                localizer.sample();
                recordState(pinpoint, mechanisms);
                if (isStopRequested()) return false;
                drive.applyDrive(forward);
                mechanisms.update(frame, false, 0, false);
                if (frame >= nextDisplay) {
                    nextDisplay = frame + 0.12;
                    telemetry.addData(clampedPower < 0 ? "开环回退吸取" : "开环前进吸取",
                            "%s (%.2f / %.2f s, power %.2f)",
                            name, frame - started, seconds, clampedPower);
                    telemetry.addData("Pinpoint 前 / 右 / 车头 (144in)", "%.1f / %.1f in / %+.1f°",
                            pinpoint.forwardInches(), pinpoint.rightInches(),
                            Math.toDegrees(pinpoint.heading));
                    telemetry.update();
                }
            }
            return opModeIsActive();
        } finally {
            drive.stop(true);
        }
    }

    private boolean shootAtStop(long millis, String name, PedroPinpointLocalizer localizer,
                                ControlLoop loop, PinpointPose pinpoint, Mechanisms mechanisms)
            throws InterruptedException {
        AutoVolley volley = new AutoVolley(Maths.time(), millis / 1000.0);
        boolean active;
        try {
            active = holdAtStop(millis, name, volley, localizer, loop, pinpoint, mechanisms);
        } finally {
            mechanisms.stopFeeding();
        }
        if (active) telemetry.log().add("%s 供弹 %.2f 秒%s", name, volley.feedSeconds(),
                volley.finished() ? "" : "，射击等待超时");
        return active;
    }

    private boolean holdAtStop(long millis, String name, AutoVolley volley,
                               PedroPinpointLocalizer localizer, ControlLoop loop,
                               PinpointPose pinpoint, Mechanisms mechanisms) throws InterruptedException {
        double started = Maths.time();
        double totalSec = millis / 1000.0;
        double until = started + totalSec;
        double nextDisplay = started;
        while (opModeIsActive()) {
            double frame = loop.beginFrame();
            boolean triggerPressed = volley != null && volley.requesting(frame);
            if (frame >= until && !triggerPressed) break;
            localizer.sample();
            recordState(pinpoint, mechanisms);
            if (isStopRequested()) return false;
            boolean feeding = mechanisms.update(frame, true, 0, triggerPressed);
            if (volley != null) {
                volley.recordOutput(feeding);
                if (frame >= nextDisplay) {
                    nextDisplay = frame + 0.10;
                    mechanisms.showVolley(name, volley);
                    telemetry.update();
                }
            } else if (name != null && frame >= nextDisplay) {
                nextDisplay = frame + 0.12;
                double remaining = Math.max(0.0, until - frame);
                telemetry.addData(name, "剩余 %.1f / %.1f 秒", remaining, totalSec);
                mechanisms.showStandby();
                telemetry.update();
            }
        }
        return opModeIsActive();
    }

    private LegResult followLeg(Follower follower, PedroDrive drive, PinpointPose pinpoint, PedroRoute.Leg leg,
                                String name, boolean rejoin, boolean park, ControlLoop loop,
                                Mechanisms mechanisms) {
        return followLeg(follower, drive, pinpoint, leg, name, rejoin, park, loop, mechanisms, 0, null);
    }

    private LegResult followLeg(Follower follower, PedroDrive drive, PinpointPose pinpoint, PedroRoute.Leg leg,
                                String name, boolean rejoin, boolean park, ControlLoop loop,
                                Mechanisms mechanisms, double frontProgress, Runnable frontAction) {
        Pose target = leg.path.endPose();
        double posTol = RobotConfig.AUTO_POS_TOLERANCE_IN;
        double headTol = Math.toRadians(RobotConfig.AUTO_HEADING_TOLERANCE_DEG);
        double stallSec = RobotConfig.AUTO_STALL_SECONDS;
        double stallSpeed = RobotConfig.AUTO_STALL_SPEED_IPS;
        try {
            double stalledSince = Double.NaN;
            double invalidSince = Double.NaN;
            double nextDisplay = 0;
            boolean following = false;
            boolean progressSampled = false;
            boolean frontTriggered = false;
            while (opModeIsActive()) {
                double frame = loop.beginFrame();
                try {
                    if (!following) {
                        follower.localizer.update();
                        Pose measured = follower.pose();
                        if (rejoin && measured.distance(target) <= posTol) {
                            follower.hold(target);
                        } else {
                            Path path = rejoin ? leg.fromMeasuredPose(measured, mechanisms.matchRoute) : leg.path;
                            follower.follow(path);
                        }
                        following = true;
                    } else {
                        follower.update();
                        progressSampled = true;
                    }
                    recordState(pinpoint, mechanisms);
                    if (isStopRequested()) return LegResult.STOPPED;
                    invalidSince = Double.NaN;
                } catch (PedroPinpointLocalizer.PositionUnavailable failure) {
                    follower.drivetrain.stop();
                    stalledSince = Double.NaN;
                    if (!Double.isFinite(invalidSince)) invalidSince = frame;
                    if (frame - invalidSince >= PINPOINT_PAUSE_SECONDS) throw failure;
                    if (isStopRequested()) return LegResult.STOPPED;
                    mechanisms.update(frame, true, 0, false);
                    if (frame >= nextDisplay) {
                        nextDisplay = frame + 0.12;
                        telemetry.addData("路径", name);
                        telemetry.addData("Pinpoint", "暂停，等待有效定位");
                        telemetry.update();
                    }
                    continue;
                }
                mechanisms.update(frame, !drive.translating, drive.turn, false);
                if (frontAction != null && !frontTriggered
                        && (follower.holding() || (progressSampled && follower.currentPath() != null
                        && follower.completion() >= frontProgress))) {
                    frontAction.run();
                    frontTriggered = true;
                }
                if (park && pastMidpoint(follower)) mechanisms.lowerFront(false);
                double distance = follower.pose().distance(target);
                double turn = Math.abs(Maths.wrap(target.heading() - follower.pose().heading()));
                double speed = follower.velocity().toVector2D().magnitude();
                double yawRate = Math.abs(follower.velocity().omega);
                Path activePath = follower.currentPath();
                boolean nearPathEnd = follower.holding() || (activePath != null
                        && activePath.curve.remainingDistance(follower.parametricCompletion()) <= posTol);
                if (nearPathEnd && distance <= posTol && turn <= headTol
                        && speed <= 4 && yawRate <= Math.toRadians(20)) return LegResult.REACHED;
                if (pinpoint.positionValid && speed < stallSpeed) {
                    if (!Double.isFinite(stalledSince)) stalledSince = frame;
                    if (frame - stalledSince >= stallSec) return LegResult.TIMED_OUT;
                } else {
                    stalledSince = Double.NaN;
                }
                if (frame >= nextDisplay) {
                    nextDisplay = frame + 0.12;
                    telemetry.addData("路径", name);
                    if (frontAction != null) {
                        telemetry.addData("路径进度 / FR/FL", "%.2f / %s",
                                follower.holding() ? 1.0 : progressSampled ? follower.completion() : 0.0,
                                mechanisms.frontStatus());
                    }
                    if (Double.isFinite(stalledSince)) {
                        telemetry.addData("未到位，低速计时", "%.1f / %.1f 秒", frame - stalledSince, stallSec);
                    }
                    telemetry.addData("终点误差", "%.1f in / %.0f°", distance, Math.toDegrees(turn));
                    telemetry.addData("底盘实测速度", "%.2f in/s / %.1f°/s", speed, Math.toDegrees(yawRate));
                    telemetry.update();
                }
            }
            return LegResult.STOPPED;
        } finally {
            follower.stop();
            follower.drivetrain.stop();
        }
    }

    private static boolean pastMidpoint(Follower follower) {
        if (follower.holding()) return true;
        Path path = follower.currentPath();
        return path != null && path.curve.remainingDistance(follower.parametricCompletion()) <= 0.5 * path.curve.length();
    }

    private static final class PedroDrive extends Mecanum {
        private boolean translating;
        private double turn;

        PedroDrive(HardwareMap map) {
            super(map, PedroConfig.mecanumConfig());
        }

        @Override public void applyDrive(DrivePowers powers) {
            super.applyDrive(powers);
            translating = powers.forward() != 0 || powers.strafe() != 0;
            turn = Drive.turnFromWheels(wheelPowers[0], wheelPowers[2], wheelPowers[1], wheelPowers[3]);
        }

        @Override public void stop(boolean brake) {
            super.stop(brake);
            translating = false;
            turn = 0;
        }
    }

    private static final class Mechanisms {
        private final Telemetry telemetry;
        private final BatteryVoltage battery;
        private final PinpointPose pose;
        private final RearStatusLed lights;
        private final TaskServos front;
        private final Intake intake;
        private final Flywheel flywheel;
        private final Turret turret;
        private final ShotMap shotMap;
        private final ShotSequence shot;
        private final ShotSweep shotSweep = new ShotSweep();
        private final boolean matchRoute;
        private boolean armed, collecting, feeding, frontLockedAtInit;
        private double lastUpdate, startedAt = Double.NaN;
        private double collectionStopAt = Double.POSITIVE_INFINITY;
        private double highVoltageRpmTrim;
        private CornerAim aim;
        private FieldTargets fallbackAim;
        private String shotStatus = "等待 START";

        Mechanisms(HardwareMap map, Telemetry telemetry, BatteryVoltage battery, PinpointPose pose,
                   RearStatusLed lights, boolean matchRoute) {
            this.telemetry = telemetry;
            this.battery = battery;
            this.pose = pose;
            this.lights = lights;
            this.matchRoute = matchRoute;
            CalibrationStore store = new CalibrationStore(map.appContext);
            front = optional("FR/FL", () -> new TaskServos(map));
            intake = optional("吸取", () -> new Intake(map, battery));
            flywheel = optional("飞轮", () -> new Flywheel(map, store, battery));
            turret = optional("云台", () -> new Turret(map, store, battery));
            shotMap = optional("射界数据", () -> new ShotMap(store));
            shot = new ShotSequence(turret, flywheel, intake, true);
            if (flywheel == null) initializeServo(map, RobotConfig.BLOCKER_SERVO, RobotConfig.SB_IDLE);
            if (turret != null) turret.teachingMode(true);
        }

        void start(boolean armShooting, boolean keepFrontAtInit) {
            frontLockedAtInit = keepFrontAtInit;
            if (!keepFrontAtInit && front != null) front.moveToHome();
            if (turret != null) {
                if (armShooting && turret.calibrated()) {
                    turret.engageAt(0.0);
                    RobotStateStorage.recordTurretPhi(turret.angle);
                } else {
                    turret.teachingMode(true);
                }
            }
            if (intake != null) {
                if (armShooting) updateIntake(false);
                else intake.stop();
            }
            armed = armShooting;
            shotSweep.reset();
            startedAt = lastUpdate = Maths.time();
        }

        boolean hasTurretPhi() { return turret != null && turret.ready(); }
        double turretPhi() { return turret == null ? 0.0 : turret.angle; }
        String frontStatus() { return front == null ? "初始化失败" : front.status(); }
        String shotMapStatus() { return shotMap == null ? "射界数据读取失败" : shotMap.description(); }
        void lowerFront(boolean lowered) { if (!frontLockedAtInit && front != null) front.setLowered(lowered); }
        void forceLowerFront(boolean lowered) { if (!frontLockedAtInit && front != null) front.forceLowered(lowered); }

        void collect(boolean enable) {
            collectionStopAt = Double.POSITIVE_INFINITY;
            if (collecting == enable) return;
            setFeeding(false);
            collecting = enable;
            updateIntake(false);
        }

        void stopCollectingAfter(double seconds) {
            collectionStopAt = Maths.time() + seconds;
        }

        boolean update(double now, boolean braking, double turn, boolean triggerPressed) {
            if (lights != null) lights.tick();
            if (!armed) return false;
            double dt = Maths.clip(now - lastUpdate, 0.001, 0.25);
            lastUpdate = now;
            boolean positionForAim = CornerAim.positionForAim(pose);
            aim = CornerAim.fromPose(shotMap, pose, braking);
            fallbackAim = CornerAim.fallback(aim, pose, true);
            if (turret != null) {
                double sweepOffset = shotSweep.update(feeding && triggerPressed, dt);
                CornerAim.track(turret, pose, aim, fallbackAim, sweepOffset, turn, dt);
            } else {
                shotSweep.reset();
            }
            double maxRpm = flywheel == null ? 0 : flywheel.maxTargetRpmAtBattery();
            double targetRpm = Maths.clip(CornerAim.targetRpm(aim), 0, maxRpm);
            double highVoltage = battery.measured() ? Math.max(0.0,
                    battery.volts() - RobotConfig.AUTO_HIGH_VOLTAGE_START_V) : 0.0;
            highVoltageRpmTrim = Math.min(targetRpm,
                    highVoltage * Math.max(0.0, RobotConfig.AUTO_HIGH_VOLTAGE_RPM_PER_V));
            targetRpm -= highVoltageRpmTrim;
            boolean noFireZone = CornerAim.noFireZone(pose);
            boolean trackingTurret = pose.headingUsable() && positionForAim;
            if (matchRoute) {
                // Use the RT latch, requiring stable launch RPM before its initial release.
                boolean releaseShot = shot.update(triggerPressed, false, noFireZone,
                        trackingTurret, false, targetRpm, false, false, true,
                        Math.max(0.10, RobotConfig.AUTO_RPM_SETTLE_SECONDS));
                feeding = flywheel != null && flywheel.feed(releaseShot);
            } else {
                boolean startupReady = Double.isFinite(startedAt)
                        && now - startedAt >= Math.max(0.0, RobotConfig.AUTO_STARTUP_SPINUP_SECONDS);
                setFeeding(shot.update(triggerPressed, false, noFireZone, trackingTurret, false,
                        targetRpm, true, false, startupReady, Math.max(0.0, RobotConfig.AUTO_RPM_SETTLE_SECONDS)));
            }
            updateIntake(triggerPressed);
            if (triggerPressed) {
                shotStatus = noFireZone ? "禁射区，继续瞄准"
                        : feeding ? "正在供弹" : shot.waitingStatus();
            }
            return feeding;
        }

        void showStandby() {
            telemetry.addData("Pinpoint 前 / 右 / 车头 (144in)", "%.1f / %.1f in / %+.1f°，%s",
                    pose.forwardInches(), pose.rightInches(),
                    Math.toDegrees(pose.heading), pose.status);
            if (turret != null && turret.ready()) {
                telemetry.addData("云台机械角 / 目标", "%.1f° / %.1f°%s", Math.toDegrees(turret.angle),
                        Math.toDegrees(turret.target), turret.rewinding() ? "，回转过渡中" : "");
            } else {
                telemetry.addData("云台", "未校准或未就绪");
            }
            showFlywheel();
        }

        void showVolley(String label, AutoVolley volley) {
            telemetry.addData("自动射击", label);
            telemetry.addData("供弹", "%.2f / %.2f 秒，%s", volley.feedSeconds(), volley.targetFeedSeconds(),
                    volley.finished() ? "本轮完成" : shotStatus);
            telemetry.addData("Pinpoint 前 / 右 / 车头 (144in)", "%.1f / %.1f in / %+.1f°，%s",
                    pose.forwardInches(), pose.rightInches(),
                    Math.toDegrees(pose.heading), pose.status);
            telemetry.addData("射界目标场地方向", aim != null ? String.format("%+.1f°", Math.toDegrees(aim.bearing))
                    : fallbackAim != null ? String.format("几何保底 %+.1f°", Math.toDegrees(fallbackAim.bearing))
                    : "保朝向 / 默认转速");
            if (turret != null && turret.ready()) {
                telemetry.addData("云台机械角 / 目标", "%.1f° / %.1f°%s", Math.toDegrees(turret.angle),
                        Math.toDegrees(turret.target), turret.rewinding() ? "，回转过渡中" : "");
                if (pose.headingUsable()) telemetry.addData("实际发射场地方向", "%+.1f°",
                        Math.toDegrees(Maths.wrap(pose.heading + turret.boreRelative())));
            } else {
                telemetry.addData("云台", "未校准或未就绪");
            }
            showFlywheel();
        }

        private void showFlywheel() {
            if (flywheel != null && flywheel.rpmCalibrated()) {
                telemetry.addData("飞轮实际 / 目标", "%.0f / %.0f RPM", flywheel.rpm(),
                        60 * flywheel.target / flywheel.ticksPerRev);
                telemetry.addData("电池 / 自动降速", "%.2f V / %.0f RPM", battery.volts(), highVoltageRpmTrim);
            }
        }

        void stopFeeding() {
            shot.releaseTrigger();
            shotSweep.reset();
            setFeeding(false);
            updateIntake(false);
        }

        void stopShooting() {
            armed = false;
            shot.releaseTrigger();
            shotSweep.reset();
            feeding = false;
            if (flywheel != null) flywheel.stop();
            if (turret != null) ControlLoop.safeStop("云台", () -> turret.teachingMode(true));
            if (intake != null) ControlLoop.safeStop("供弹", () -> updateIntake(false));
        }

        void stop() {
            collecting = false;
            collectionStopAt = Double.POSITIVE_INFINITY;
            stopShooting();
            if (intake != null) intake.stop();
            if (front != null) front.stop();
        }

        private void setFeeding(boolean release) {
            if (feeding == release) return;
            feeding = flywheel != null && flywheel.feed(release);
        }

        private void updateIntake(boolean triggerPressed) {
            if (Maths.time() >= collectionStopAt) {
                collectionStopAt = Double.POSITIVE_INFINITY;
                collecting = false;
            }
            if (intake != null) {
                intake.set(collecting && !matchRoute, collecting, triggerPressed, feeding, false);
            }
        }

        private void initializeServo(HardwareMap map, String name, double position) {
            Servo servo = map.tryGet(Servo.class, name);
            if (servo != null) {
                servo.setPosition(position);
                if (servo instanceof PwmControl) {
                    ((PwmControl) servo).setPwmEnable();
                }
            } else {
                telemetry.log().add("未配置舵机 %s", name);
            }
        }

        private <T> T optional(String name, Supplier<T> factory) {
            try {
                return factory.get();
            } catch (RuntimeException unavailable) {
                telemetry.log().add("%s 不可用：%s", name, unavailable.getMessage());
                return null;
            }
        }
    }
}
