package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

import java.util.List;
import java.util.Set;

/**
 * Distance-sensor-driven LED and buzzer controller for the V3 KIRIN module.
 *
 * <ul>
 *     <li>Idle: solid yellow ({@code #FFD000}).</li>
 *     <li>Short pulse (&lt; 0.60 s): blue-leaning cyan ({@code #00A8FF}) for 0.30 s + buzzer beep.</li>
 *     <li>Long pulse (&gt;= 0.60 s): solid green ({@code #00E840}) until inactive for &gt;= 0.60 s.</li>
 *     <li>Initialization: queues a single buzzer beep and sets idle yellow.</li>
 * </ul>
 *
 * All I2C rate limiting, event alternation, refresh, and backoff remain inside {@link STM32LedModule}.
 */
public final class RearStatusLed {
    public static final int COLOR_YELLOW = 0xFFD000;
    public static final int COLOR_CYAN = 0x00A8FF;
    public static final int COLOR_GREEN = 0x00E840;
    private static final double TIME_EPS = 1e-9;

    private static final String[] SENSOR_FALLBACK_NAMES = {
            "distance", "ball_sensor", "sensor_dist", "d0", "d1"
    };

    public enum ColorMode {
        YELLOW, CYAN, GREEN
    }

    /** Immutable output snapshot from a single {@link PulseLedController} step. */
    public static final class StepResult {
        public final ColorMode colorMode;
        public final boolean shortPulseTriggered;
        public final boolean filteredActive;

        public StepResult(ColorMode colorMode, boolean shortPulseTriggered, boolean filteredActive) {
            this.colorMode = colorMode;
            this.shortPulseTriggered = shortPulseTriggered;
            this.filteredActive = filteredActive;
        }
    }

    /**
     * Pure-Java asymmetric debounce filter and pulse-duration state machine.
     * Rejects brief electrical spikes ({@code onDebounceSec}) and bridges momentary
     * curved-ball reflection dropouts ({@code offDebounceSec}).
     */
    public static final class PulseLedController {
        private boolean rawActive;
        private boolean filteredActive;
        private double rawCandidateSince = Double.NaN;
        private double activeSince = Double.NaN;
        private double inactiveSince = Double.NaN;
        private boolean longGreenActive;
        private boolean currentPulseTriggeredLong;
        private double cyanUntil = Double.NaN;
        private ColorMode colorMode = ColorMode.YELLOW;

        public StepResult update(double now,
                                 boolean rawActive,
                                 double onDebounceSec,
                                 double offDebounceSec,
                                 double longThresholdSec,
                                 double shortCyanSec,
                                 double greenOffHoldSec) {
            double onWait = Math.max(0.0, onDebounceSec);
            double offWait = Math.max(0.0, offDebounceSec);
            double longThreshold = Math.max(0.0, longThresholdSec);
            double cyanDuration = Math.max(0.0, shortCyanSec);
            double greenOffHold = Math.max(0.0, greenOffHoldSec);

            this.rawActive = rawActive;
            boolean prevFiltered = filteredActive;

            // Step A: Asymmetric temporal debounce filter.
            if (rawActive != filteredActive) {
                if (Double.isNaN(rawCandidateSince)) {
                    rawCandidateSince = now;
                }
                double needed = rawActive ? onWait : offWait;
                if (now - rawCandidateSince >= needed - TIME_EPS) {
                    filteredActive = rawActive;
                    rawCandidateSince = Double.NaN;
                }
            } else {
                rawCandidateSince = Double.NaN;
            }

            // Step B: Pulse classification and long-green off-hold timer.
            boolean shortPulseTriggered = false;
            if (filteredActive && !prevFiltered) {
                activeSince = now;
                inactiveSince = Double.NaN;
                currentPulseTriggeredLong = false;
            }
            if (filteredActive) {
                if (!currentPulseTriggeredLong && Double.isFinite(activeSince)
                        && (now - activeSince) >= longThreshold - TIME_EPS) {
                    longGreenActive = true;
                    currentPulseTriggeredLong = true;
                    cyanUntil = Double.NaN;
                }
            }
            if (!filteredActive && prevFiltered) {
                if (longGreenActive) {
                    inactiveSince = now;
                } else if (!currentPulseTriggeredLong) {
                    shortPulseTriggered = true;
                    cyanUntil = now + cyanDuration;
                }
                activeSince = Double.NaN;
                currentPulseTriggeredLong = false;
            }
            if (!filteredActive && longGreenActive && Double.isFinite(inactiveSince)) {
                if (now - inactiveSince >= greenOffHold - TIME_EPS) {
                    longGreenActive = false;
                    inactiveSince = Double.NaN;
                }
            }

            // Step C: Resolve displayed LED color mode.
            if (longGreenActive) {
                colorMode = ColorMode.GREEN;
            } else if (Double.isFinite(cyanUntil) && now < cyanUntil - TIME_EPS) {
                colorMode = ColorMode.CYAN;
            } else {
                cyanUntil = Double.NaN;
                colorMode = ColorMode.YELLOW;
            }

            return new StepResult(colorMode, shortPulseTriggered, filteredActive);
        }

        public ColorMode colorMode() {
            return colorMode;
        }

        public boolean filteredActive() {
            return filteredActive;
        }

        public boolean rawActive() {
            return rawActive;
        }
    }

    private interface SensorReader {
        boolean readActive();
    }

    private static final class SensorHandle {
        final String name;
        final SensorReader reader;

        SensorHandle(String name, SensorReader reader) {
            this.name = name;
            this.reader = reader;
        }
    }

    private final STM32LedModule module;
    private final SensorHandle sensor;
    private final PulseLedController controller = new PulseLedController();

    private ColorMode lastSentColor;
    private int lastSentBrightness = -1;
    private boolean pendingShortBeep;
    private double pendingShortBeepExpiresAt = Double.NaN;

    private RearStatusLed(STM32LedModule module, SensorHandle sensor) {
        this.module = module;
        this.sensor = sensor;
        if (this.module != null) {
            int brightness = clampBrightness();
            this.module.assignId('A');
            this.module.beep(RobotConfig.BUZZER_INIT_FREQ_HZ, RobotConfig.BUZZER_INIT_MS);
            this.module.setSolidColor(COLOR_YELLOW, brightness);
            this.lastSentColor = ColorMode.YELLOW;
            this.lastSentBrightness = brightness;
            this.module.update();
        }
    }

    public static RearStatusLed open(HardwareMap map) {
        STM32LedModule module = null;
        try {
            module = map.tryGet(STM32LedModule.class, RobotConfig.REAR_STATUS_LED);
        } catch (RuntimeException unavailable) {
            module = null;
        }
        SensorHandle sensor = findSensor(map);
        return new RearStatusLed(module, sensor);
    }

    private static SensorHandle findSensor(HardwareMap map) {
        if (map == null) return null;
        try {
            DigitalChannel ch = tryGetDigital(map, RobotConfig.BALL_DISTANCE_SENSOR);
            String foundName = RobotConfig.BALL_DISTANCE_SENSOR;
            if (ch == null) {
                for (String name : SENSOR_FALLBACK_NAMES) {
                    ch = tryGetDigital(map, name);
                    if (ch != null) {
                        foundName = name;
                        break;
                    }
                }
            }
            if (ch == null) {
                List<DigitalChannel> all = map.getAll(DigitalChannel.class);
                if (all != null && !all.isEmpty()) {
                    ch = all.get(0);
                    foundName = firstDeviceName(map.getNamesOf(ch), RobotConfig.BALL_DISTANCE_SENSOR);
                }
            }
            if (ch != null) {
                ch.setMode(DigitalChannel.Mode.INPUT);
                final DigitalChannel channel = ch;
                return new SensorHandle(foundName, () -> {
                    boolean high = channel.getState();
                    return RobotConfig.DISTANCE_SENSOR_ACTIVE_LOW ? !high : high;
                });
            }
        } catch (RuntimeException ignored) {
            // Fall through to TouchSensor fallback or no-sensor mode.
        }

        try {
            TouchSensor ts = map.tryGet(TouchSensor.class, RobotConfig.BALL_DISTANCE_SENSOR);
            String foundName = RobotConfig.BALL_DISTANCE_SENSOR;
            if (ts == null) {
                for (String name : SENSOR_FALLBACK_NAMES) {
                    ts = map.tryGet(TouchSensor.class, name);
                    if (ts != null) {
                        foundName = name;
                        break;
                    }
                }
            }
            if (ts == null) {
                List<TouchSensor> all = map.getAll(TouchSensor.class);
                if (all != null && !all.isEmpty()) {
                    ts = all.get(0);
                    foundName = firstDeviceName(map.getNamesOf(ts), RobotConfig.BALL_DISTANCE_SENSOR);
                }
            }
            if (ts != null) {
                final TouchSensor touch = ts;
                return new SensorHandle(foundName, touch::isPressed);
            }
        } catch (RuntimeException ignored) {
            // Sensor optional: LED still shows idle yellow + init beep.
        }
        return null;
    }

    private static DigitalChannel tryGetDigital(HardwareMap map, String name) {
        if (name == null || name.isEmpty()) return null;
        return map.tryGet(DigitalChannel.class, name);
    }

    private static String firstDeviceName(Set<String> names, String fallback) {
        if (names != null && !names.isEmpty()) {
            return names.iterator().next();
        }
        return fallback;
    }

    private boolean readSensorActive() {
        if (sensor == null) return false;
        try {
            return sensor.reader.readActive();
        } catch (RuntimeException ignored) {
            return false;
        }
    }

    private static int clampBrightness() {
        return (int) Math.round(Maths.clip(RobotConfig.LED_BRIGHTNESS, 0, 255));
    }

    private static int rgbFor(ColorMode mode) {
        switch (mode) {
            case CYAN:
                return COLOR_CYAN;
            case GREEN:
                return COLOR_GREEN;
            case YELLOW:
            default:
                return COLOR_YELLOW;
        }
    }

    /** Samples the distance sensor, updates the LED state machine and buzzer, and advances I2C writes. */
    public void tick() {
        double now = Maths.time();
        boolean raw = readSensorActive();
        StepResult step = controller.update(
                now,
                raw,
                RobotConfig.DISTANCE_FILTER_ON_SECONDS,
                RobotConfig.DISTANCE_FILTER_OFF_SECONDS,
                RobotConfig.LED_LONG_PULSE_THRESHOLD_SECONDS,
                RobotConfig.LED_SHORT_PULSE_SECONDS,
                RobotConfig.LED_GREEN_OFF_HOLD_SECONDS
        );
        if (module == null) return;

        int brightness = clampBrightness();
        boolean colorChanged = step.colorMode != lastSentColor || brightness != lastSentBrightness;
        if (colorChanged) {
            module.setSolidColor(rgbFor(step.colorMode), brightness);
            lastSentColor = step.colorMode;
            lastSentBrightness = brightness;
        }

        // STM32LedModule alternates events before dirty states; defer short-pulse beep by 1 tick
        // when switching into CYAN so CYAN hits the strip at t=0 ms and the beep follows at t=100 ms.
        if (step.shortPulseTriggered) {
            if (!colorChanged) {
                module.beep(RobotConfig.BUZZER_SHORT_PULSE_FREQ_HZ, RobotConfig.BUZZER_SHORT_PULSE_MS);
            } else {
                pendingShortBeep = true;
                pendingShortBeepExpiresAt = now + 0.35;
            }
        } else if (pendingShortBeep) {
            if (now <= pendingShortBeepExpiresAt) {
                module.beep(RobotConfig.BUZZER_SHORT_PULSE_FREQ_HZ, RobotConfig.BUZZER_SHORT_PULSE_MS);
            }
            pendingShortBeep = false;
            pendingShortBeepExpiresAt = Double.NaN;
        }

        module.update();
    }

    public void stop() {
        pendingShortBeep = false;
        pendingShortBeepExpiresAt = Double.NaN;
        lastSentColor = null;
        lastSentBrightness = -1;
        if (module == null) return;
        module.turnOff();
        module.update();
    }

    public boolean configured() {
        return module != null;
    }

    public boolean sensorConfigured() {
        return sensor != null;
    }

    public String sensorName() {
        return sensor != null ? sensor.name : null;
    }

    public ColorMode colorMode() {
        return controller.colorMode();
    }

    public boolean filteredActive() {
        return controller.filteredActive();
    }

    public boolean rawActive() {
        return controller.rawActive();
    }

    public String statusSummary() {
        String ledText;
        if (module == null) {
            ledText = "未配置 LED";
        } else {
            switch (controller.colorMode()) {
                case CYAN:
                    ledText = "青色脉冲";
                    break;
                case GREEN:
                    ledText = "常亮绿";
                    break;
                case YELLOW:
                default:
                    ledText = "常亮黄";
                    break;
            }
        }
        String sensorText = sensor == null
                ? "未配置传感器 " + RobotConfig.BALL_DISTANCE_SENSOR
                : String.format("传感器 %s: %s", sensor.name, controller.filteredActive() ? "有信号" : "无信号");
        return ledText + " | " + sensorText;
    }
}
