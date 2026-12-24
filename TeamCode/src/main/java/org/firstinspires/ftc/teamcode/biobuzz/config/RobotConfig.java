package org.firstinspires.ftc.teamcode.biobuzz.config;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.ErrorDetectionType;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

/** Robot hardware mapping, CAD dimensions, and FTC Dashboard-tunable match parameters. */
@Config
public final class RobotConfig {
    // Expansion Hub 2: m-1 (0), m-2 (1), m-7 (2), m-8 (3); Pinpoint I2C bus 1.
    // Control Hub: m-3 (0), m-4 (1), m-5 (2), m-6 (3); SB (0), FR/FL task servos, ST1..ST4 turret servos.
    public static final String[] DRIVE = {"m-1", "m-2", "m-3", "m-4"};
    public static final Direction[] DRIVE_DIRECTIONS = {
            Direction.REVERSE, Direction.REVERSE, Direction.FORWARD, Direction.FORWARD
    };
    public static final String INTAKE = "m-5";
    public static final Direction INTAKE_DIRECTION = Direction.FORWARD;
    public static final String INTAKE_ROLLER = "m-6";
    public static final Direction INTAKE_ROLLER_DIRECTION = Direction.REVERSE;
    public static final String FLYWHEEL_LEFT = "m-7", FLYWHEEL_ENCODER_MOTOR = "m-8";
    public static final Direction FLYWHEEL_LEFT_DIRECTION = Direction.FORWARD;
    public static final Direction FLYWHEEL_ENCODER_DIRECTION = Direction.REVERSE;
    public static final String BLOCKER_SERVO = "SB";
    public static final String TASK_RIGHT_SERVO = "FR", TASK_LEFT_SERVO = "FL";
    public static final String PINPOINT = "pinpoint";
    public static final String HUB_IMU = "imu";
    public static final String REAR_STATUS_LED = "LED";
    // Expansion Hub Digital Port 0-1 (Digital Device): goBILDA distance/proximity sensor.
    public static final String BALL_DISTANCE_SENSOR = "dist";

    // 4x BYNX ULTRA Standard Positional Servos (ST1..ST4, 180 deg servo x 1:2.7 speed-up = 486 deg, active 360 deg (±180 deg, forward-centered))
    public static final String[] TURRET_SERVOS = {"ST1", "ST2", "ST3", "ST4"};
    public static final double TURRET_PWM_MIN_US = 500.0;
    public static final double TURRET_PWM_MAX_US = 2500.0;
    public static final double TURRET_PWM_FRAME_US = 20000.0;
    public static final double TURRET_SERVO_STROKE_DEG = 180.0;
    public static final double TURRET_GEAR_SPEEDUP = 2.7;
    public static final double TURRET_FULL_STROKE_DEG = TURRET_SERVO_STROKE_DEG * TURRET_GEAR_SPEEDUP; // 486.0 deg
    public static final double TURRET_USABLE_SPAN_DEG = 360.0;
    public static final double FIELD_SIZE_INCHES = 144.0;
    public static final double TILE_INCHES = 24.0;
    public static final double MM_PER_INCH = 25.4;
    public static final double TILE_MM = TILE_INCHES * MM_PER_INCH; // 609.6 mm
    public static final double FIELD_SIZE_MM = FIELD_SIZE_INCHES * MM_PER_INCH; // 3657.6 mm
    public static final double ROBOT_WIDTH_MM = 356.0;
    public static final double ROBOT_LENGTH_MM = 443.0;
    // Geometric chassis center is +16.5 mm forward of the mecanum wheel rotation center.
    public static final double CHASSIS_CENTER_FORWARD_MM = 16.5;
    public static final double CENTER_FROM_LEFT_EDGE_MM = ROBOT_WIDTH_MM / 2.0;  // 178.0
    public static final double CENTER_FROM_RIGHT_EDGE_MM = ROBOT_WIDTH_MM / 2.0; // 178.0
    public static final double CENTER_FROM_REAR_EDGE_MM = ROBOT_LENGTH_MM / 2.0 - CHASSIS_CENTER_FORWARD_MM; // 205.0
    public static final double CENTER_FROM_FRONT_EDGE_MM = ROBOT_LENGTH_MM - CENTER_FROM_REAR_EDGE_MM;       // 238.0
    // Autonomous starting pose (Driver POV: Red=+Forward/+X, Blue=+Right/144-Y, unified 144x144 in):
    // Column 6 touching rightmost wall (right=144 in), front bumper on Row 3 start line (forward=48 in), heading 180 deg.
    public static final double START_FORWARD_MM = 2.0 * TILE_MM + CENTER_FROM_FRONT_EDGE_MM; // 1457.2 mm (57.370 in)
    public static final double START_RIGHT_MM = FIELD_SIZE_MM - CENTER_FROM_LEFT_EDGE_MM;    // 3479.6 mm (136.992 in)
    public static final double START_HEADING_RAD = Math.PI;                                  // 180 deg
    public static final double START_FORWARD_IN = START_FORWARD_MM / MM_PER_INCH;            // 57.370 in
    public static final double START_RIGHT_IN = START_RIGHT_MM / MM_PER_INCH;                // 136.992 in
    public static final double START_PP_Y_IN = FIELD_SIZE_INCHES - START_RIGHT_IN;           // 7.008 in
    // TeleOp manual corner / Y-button reset pose (Driver POV back-left corner, heading 0 deg facing forward/Red arrow).
    public static final double MANUAL_CORNER_FORWARD_MM = CENTER_FROM_REAR_EDGE_MM;          // 205.0 mm (8.071 in)
    public static final double MANUAL_CORNER_RIGHT_MM = CENTER_FROM_LEFT_EDGE_MM;            // 178.0 mm (7.008 in)
    public static final double MANUAL_CORNER_HEADING_RAD = 0.0;                              // 0 deg
    public static final double MANUAL_CORNER_FORWARD_IN = MANUAL_CORNER_FORWARD_MM / MM_PER_INCH; // 8.071 in
    public static final double MANUAL_CORNER_RIGHT_IN = MANUAL_CORNER_RIGHT_MM / MM_PER_INCH;     // 7.008 in
    // CAD convention: right and forward positive (left/rear negative), measured from the mecanum rotation center.
    public static final double X_POD_RIGHT_MM = -143.50388; // Forward-measuring pod, 143.50388 mm left of mecanum center
    public static final double Y_POD_FORWARD_MM = -0.11966; // Strafe-measuring pod, 0.11966 mm behind mecanum center
    public static final double TURRET_FORWARD_MM = -42.52279; // Turret pivot, 42.52279 mm behind mecanum center
    public static final double TURRET_RIGHT_MM = 0.0;

    // Control Hub mounting orientation: USB/ports facing UP, REV Logo facing BACKWARD.
    public static final LogoFacingDirection HUB_LOGO_FACING = LogoFacingDirection.BACKWARD;
    public static final UsbFacingDirection HUB_USB_FACING = UsbFacingDirection.UP;

    // X must count up forward and Y must count up left.
    public static final EncoderDirection X_POD_DIRECTION = EncoderDirection.FORWARD;
    public static final EncoderDirection Y_POD_DIRECTION = EncoderDirection.FORWARD;
    public static final double TURRET_MARGIN = Math.toRadians(2);
    public static final double FLYWHEEL_MAX_POWER = 1.0;
    public static final double FLYWHEEL_RAMP = 2.5;
    public static final double FLYWHEEL_TARGET_MAX_DUTY = 0.96;
    public static final double FLYWHEEL_SPEED_TOLERANCE = 0.02;
    public static final double SHOT_AIM_TOLERANCE = Math.toRadians(2.5);
    public static final double SHOT_RPM_TOLERANCE = 0.10;
    public static final double SHOT_TURRET_STILL_RATE = 0.13;
    public static final double SHOT_TURRET_STILL_SECONDS = 0.10;

    // Optional measured defaults. Flywheel calibration can fill in the encoder scale on the Hub.
    public static final double FLYWHEEL_TICKS_PER_WHEEL_REV = 0;

    public static final double SB_IDLE = 0.0473, SB_FIRE = 0.2240;
    public static final double FR_INIT = 1.0000, FR_HOME = 1.0000, FR_OTHER = 0.0862;
    public static final double FL_INIT = 0.0576, FL_HOME = 0.0576, FL_OTHER = 0.9542;

    // =========================================================================
    // FTC Dashboard (@Config) Tunable Match & SOTM Parameters (Must NOT be final)
    // =========================================================================
    // Control Hub internal IMU heading backup & online cross-calibration with Pinpoint
    public static boolean ENABLE_HUB_IMU_BACKUP = true;
    public static LogoFacingDirection HUB_IMU_LOGO_DIR = HUB_LOGO_FACING;
    public static UsbFacingDirection HUB_IMU_USB_DIR = HUB_USB_FACING;

    // Expansion Hub Digital 0-1 goBILDA distance sensor, KIRIN V3 LED & buzzer
    public static boolean DISTANCE_SENSOR_ACTIVE_LOW = false;
    public static double DISTANCE_FILTER_ON_SECONDS = 0.004;
    public static double DISTANCE_FILTER_OFF_SECONDS = 0.020;
    public static double LED_SHORT_PULSE_SECONDS = 0.30;
    public static double LED_LONG_PULSE_THRESHOLD_SECONDS = 0.60;
    public static double LED_GREEN_OFF_HOLD_SECONDS = 0.60;
    public static int LED_BRIGHTNESS = 75;
    public static int BUZZER_INIT_FREQ_HZ = 1800;
    public static int BUZZER_INIT_MS = 120;
    public static int BUZZER_SHORT_PULSE_FREQ_HZ = 2400;
    public static int BUZZER_SHORT_PULSE_MS = 90;

    // 2-motor intake/feed (m-5 chute + m-6 roller) & 4x positional servo turret V2 tuning
    public static double INTAKE_POWER = 0.8;
    public static double INTAKE_IDLE_POWER = 0.60;
    public static boolean ENABLE_CHUTE_VOLTAGE_COMP = true;
    public static double CHUTE_NOMINAL_VOLTS = 12.0;
    public static double CHUTE_PREHEAT_SECONDS = 0.18;
    public static double INTAKE_REVERSE_POWER = 0.8;
    public static double INTAKE_ROLLER_POWER = 0.8;
    public static double INTAKE_ROLLER_IDLE_REVERSE_POWER = 0.0;
    public static double INTAKE_ROLLER_REVERSE_POWER = 0.8;
    public static double INTAKE_MANUAL_ROLLER_ONLY_REVERSE_SECONDS = 2.0;
    public static double INTAKE_MANUAL_REVERSE_CHUTE_FORWARD_POWER = 0.8;
    public static double INTAKE_ROLLER_HOLD_SECONDS = 5.0;
    public static double INTAKE_ROLLER_SHOT_FORWARD_SECONDS = 0.45;
    public static boolean INTAKE_ROLLER_INVERT = false;

    public static double TURRET_FULL_SPEED_DEG_PER_SEC = 540.0;
    public static double TURRET_MAX_SPEED_RATIO = 0.80;
    public static double TURRET_REWIND_SPEED_RATIO = 1.00;
    public static double TURRET_SPEED_RAMP_SECONDS = 0.30;
    public static double TURRET_NONLINEAR_RAMP_SECONDS = 0.30;
    public static double TURRET_NONLINEAR_JUMP_DEG = 5.0;
    public static double TURRET_SERVO_LEAD_SECONDS = 0.012;
    public static double TURRET_SETTLE_SECONDS = 0.06;
    public static double TURRET_SETTLE_DEG_PER_SEC = 540.0;

    // Gentle left-right turret sweep while firing (prevents mid-air collisions on rapid shots)
    public static boolean ENABLE_TURRET_SHOT_SWEEP = true;
    public static double TURRET_SHOT_SWEEP_AMP_DEG = 3.0;
    public static double TURRET_SHOT_SWEEP_PERIOD_SECONDS = 2.0;

    public static boolean ENABLE_MOVING_LEAD = true;
    public static double SHOT_RELEASE_SECONDS = 0.140;
    public static double FLIGHT_NEAR_MM = 1000.0;
    public static double FLIGHT_NEAR_SECONDS = 0.34;
    public static double FLIGHT_FAR_MM = 3500.0;
    public static double FLIGHT_FAR_SECONDS = 0.78;
    public static double BRAKE_FORWARD_MM_S2 = 2800.0;
    public static double BRAKE_SIDE_MM_S2 = 2000.0;
    public static double SOTM_LEAD_SCALE = 0.55;
    public static double SOTM_MIN_SPEED_MM_S = 140.0;
    public static double SOTM_MAX_LEAD_MM = 1350.0;

    // Optional per-half shooting offsets (degrees / RPM, added after half-field mirroring)
    public static double SHOT_LEFT_YAW_OFFSET_DEG = 0.0;
    public static double SHOT_RIGHT_YAW_OFFSET_DEG = 0.0;
    public static double SHOT_LEFT_RPM_OFFSET = 0.0;
    public static double SHOT_RIGHT_RPM_OFFSET = 0.0;

    public static double FLYWHEEL_TARGET_RPM = 3100.0;
    public static double FLYWHEEL_RPM_STEP = 100.0;
    public static double FEED_POWER = 1.0;
    public static double FLYWHEEL_INTEGRAL_LIMIT = 0.08;
    public static double FLYWHEEL_INTEGRAL_ZONE_RPM = 140.0;
    public static double FLYWHEEL_OVERSPEED_COAST_RPM = 85.0;
    public static boolean FLYWHEEL_RECOVERY_BOOST_ENABLED = false;
    public static double FLYWHEEL_RECOVERY_DEADBAND_RPM = 45.0;
    public static double FLYWHEEL_RECOVERY_FULL_RPM = 130.0;
    public static double FLYWHEEL_LOCK_PAUSE_RATIO = 0.82;
    public static double FLYWHEEL_LOCK_RESUME_RATIO = 0.92;
    public static double FAST_SHOT_ENTRY_TIMEOUT_SECONDS = 0.45;

    // TeleOp drive behavior & full-power options
    public static boolean ENABLE_DRIVE_LOW_VOLT_CAP = false;
    public static boolean DRIVE_SLEW_ENABLED = false;
    public static boolean DRIVE_TELEOP_RAMP_ENABLED = true;
    public static double DRIVE_TELEOP_RAMP_SECONDS = 0.15;
    public static double DRIVE_TURN_MAX_POWER = 0.80;
    public static boolean ENABLE_TURN_LINEARITY = true;
    public static double TURN_KS_SCALE = 0.55;
    public static double TURN_KS_BLEND_STICK = 0.20;

    // Gamepad 2 tuning step sizes
    public static double G2_RPM_FINE_STEP = 25.0;
    public static double G2_YAW_FINE_DEG = 0.5;
    public static double G2_YAW_LARGE_DEG = 5.0;

    // Autonomous timing & Pedro 3.0 Foresight gains
    public static double AUTO_STALL_SECONDS = 1.0;
    public static double AUTO_STALL_SPEED_IPS = 5.0;
    public static double AUTO_VOLLEY_FEED_SECONDS = 0.90;
    public static double AUTO_VOLLEY_MAX_EXTRA_SECONDS = 1.50;
    public static double AUTO_STARTUP_SPINUP_SECONDS = 0.60;
    public static double AUTO_RPM_SETTLE_SECONDS = 0.10;
    public static double AUTO_HIGH_VOLTAGE_START_V = 13.0;
    public static double AUTO_HIGH_VOLTAGE_RPM_PER_V = 50.0;
    public static double AUTO_LEG2_PUSH_SECONDS = 0.80;
    public static double AUTO_LEG2_PUSH_POWER = 0.60;
    public static double AUTO_LEG4_SHOOT_DELAY_SECONDS = 0.30;
    public static int AUTO_LEG6_BUMP_CYCLES = 3;
    public static double AUTO_LEG6_BACK_SECONDS = 0.20;
    public static double AUTO_LEG6_PUSH_SECONDS = 1.00;
    public static double AUTO_LEG6_BUMP_POWER = 0.70;
    public static double AUTO_FRONT_LOWER_SETTLE_SECONDS = 0.45;
    public static double AUTO_POS_TOLERANCE_IN = 1.5;
    public static double AUTO_HEADING_TOLERANCE_DEG = 7.0;
    // Fallback source field size (inches) for PP JSON files without obstacle shapes (auto-detected from shapes when present).
    public static double PP_SOURCE_FIELD_INCHES = 141.5;
    // Maximum distance (inches) for single-button Y auto-matched TeleOp pose reset points.
    public static double RESET_POINT_MATCH_RADIUS_IN = 20.0;

    // Foresight fallbacks used until a valid on-robot AutoTune result is saved.
    public static double PEDRO_FWD_P = 0.18;
    public static double PEDRO_STRAFE_P = 0.21;
    public static double PEDRO_HEADING_P = 2.0;
    public static double PEDRO_COAST_S = 0.08;
    public static double PEDRO_COAST_P = 0.016;
    public static double PEDRO_BRAKE_P = 0.018;
    public static double PEDRO_MAX_FWD_VEL = 85.0;
    public static double PEDRO_MAX_STRAFE_VEL = 75.0;
    // Match path constraints apply with either the saved or fallback Foresight parameters.
    public static double PEDRO_MAX_DECEL = 0.0; // <= 0 uses ForesightConfig.Constraint.NONE for full 1.0 cruise speed
    public static double PEDRO_MAX_BRAKE_POWER = 0.65;
    public static double PEDRO_HEADING_DEV_TOL_DEG = 28.0;
    public static double PEDRO_TRANS_DEV_TOL_IN = 6.0;
    public static double PEDRO_HOLD_TRANS_SCALE = 0.75;
    public static double PEDRO_HOLD_HEADING_SCALE = 0.65;
    public static double PEDRO_HEADING_DRIVE_RATIO = 0.35;

    /** Effective turret angular speed cap (rad/s), defaulting to 80% of TURRET_FULL_SPEED_DEG_PER_SEC. */
    public static double turretMaxSpeedRadPerSec() {
        double fullDeg = Math.max(60.0, TURRET_FULL_SPEED_DEG_PER_SEC);
        double ratio = Maths.clip(TURRET_MAX_SPEED_RATIO, 0.10, 1.0);
        return Math.toRadians(fullDeg * ratio);
    }

    /** Effective turret angular speed cap during 360-deg unwrap / rewind (default 100% full speed). */
    public static double turretRewindMaxSpeedRadPerSec() {
        double fullDeg = Math.max(60.0, TURRET_FULL_SPEED_DEG_PER_SEC);
        double ratio = Maths.clip(TURRET_REWIND_SPEED_RATIO, 0.10, 1.0);
        return Math.toRadians(fullDeg * ratio);
    }

    /** Effective turret speed cap in normalized logical servo offset units/sec. */
    public static double turretMaxLogicalUSpeed() {
        return Math.toDegrees(turretMaxSpeedRadPerSec()) / TURRET_FULL_STROKE_DEG;
    }

    /** Configures Pinpoint parameters without resetting position or IMU calibration. */
    public static int configurePinpoint(GoBildaPinpointDriver device) {
        int version = device.getDeviceVersion();
        if (version < 1) throw new IllegalStateException("Pinpoint firmware version unavailable");
        device.setErrorDetectionType(version >= 3 ? ErrorDetectionType.CRC : ErrorDetectionType.LOCAL_TEST);
        device.setOffsets(-X_POD_RIGHT_MM, Y_POD_FORWARD_MM, DistanceUnit.MM);
        device.setEncoderDirections(X_POD_DIRECTION, Y_POD_DIRECTION);
        device.setEncoderResolution(GoBildaOdometryPods.goBILDA_4_BAR_POD);
        return version;
    }

    private RobotConfig() {}
}
