package org.firstinspires.ftc.teamcode.biobuzz.core;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxServoController;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.LinkedHashMap;
import java.util.Map;

/** Manages Lynx manual bulk caching, safe shutdowns, and forced hardware PWM-disable across all servo hubs. */
public final class ControlLoop implements AutoCloseable {
    public static final double CALIBRATION_PERIOD = 0.015;

    private final Map<LynxModule, LynxModule.BulkCachingMode> previousModes = new LinkedHashMap<>();

    public ControlLoop(HardwareMap hardware) {
        try {
            for (LynxModule module : hardware.getAll(LynxModule.class)) {
                previousModes.put(module, module.getBulkCachingMode());
                module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            }
        } catch (RuntimeException failure) {
            close();
            throw failure;
        }
    }

    public double beginFrame() {
        double now = Maths.time();
        for (LynxModule module : previousModes.keySet()) module.clearBulkCache();
        return now;
    }

    public long remainingMillis(double frameStart) {
        return Math.max(0, (long) Math.ceil(1000 * (CALIBRATION_PERIOD - (Maths.time() - frameStart))));
    }

    public static void safeStop(String device, Runnable stop) {
        try {
            stop.run();
        } catch (RuntimeException unavailable) {
            RobotLog.ww("BioBuzzStop", "%s: %s", device, unavailable.toString());
        }
    }

    /**
     * Forces PWM disable on ALL ServoControllers, Servos, and CRServos in HardwareMap
     * (Control Hub, Expansion Hub, and REV Servo Hub 3), bypassing cached enable state
     * and temporary thread-interrupt status during OpMode teardown.
     */
    public static void disableAllServos(HardwareMap hardware) {
        if (hardware == null) return;
        boolean wasInterrupted = Thread.interrupted();
        try {
            for (CRServo cr : hardware.getAll(CRServo.class)) {
                safeStop("CRServo", () -> {
                    cr.setPower(0.0);
                    if (cr instanceof PwmControl) {
                        ((PwmControl) cr).setPwmDisable();
                    }
                });
            }
            for (ServoController ctrl : hardware.getAll(ServoController.class)) {
                safeStop("ServoController", () -> {
                    if (ctrl instanceof LynxServoController) {
                        ((LynxServoController) ctrl).forgetLastKnown();
                    }
                    ctrl.pwmDisable();
                });
            }
            for (Servo servo : hardware.getAll(Servo.class)) {
                if (servo instanceof PwmControl) {
                    safeStop("Servo", ((PwmControl) servo)::setPwmDisable);
                }
            }
        } finally {
            if (wasInterrupted) Thread.currentThread().interrupt();
        }
    }

    @Override public void close() {
        for (Map.Entry<LynxModule, LynxModule.BulkCachingMode> entry : previousModes.entrySet()) {
            LynxModule module = entry.getKey();
            safeStop("Lynx bulk cache", () -> {
                module.clearBulkCache();
                module.setBulkCachingMode(entry.getValue());
            });
        }
        previousModes.clear();
    }
}
