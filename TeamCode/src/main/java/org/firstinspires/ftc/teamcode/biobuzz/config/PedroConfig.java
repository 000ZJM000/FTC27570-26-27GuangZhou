package org.firstinspires.ftc.teamcode.biobuzz.config;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.localization.PedroPinpointLocalizer;

/** Shared drivetrain and Foresight configuration for autonomous and AutoTune. */
public final class PedroConfig {
    private PedroConfig() {}

    public static MecanumConfig mecanumConfig() {
        return new MecanumConfig(c -> {
            c.frontLeftName.set(RobotConfig.DRIVE[0]);
            c.backLeftName.set(RobotConfig.DRIVE[1]);
            c.frontRightName.set(RobotConfig.DRIVE[2]);
            c.backRightName.set(RobotConfig.DRIVE[3]);
            c.frontLeftDirection.set(RobotConfig.DRIVE_DIRECTIONS[0]);
            c.backLeftDirection.set(RobotConfig.DRIVE_DIRECTIONS[1]);
            c.frontRightDirection.set(RobotConfig.DRIVE_DIRECTIONS[2]);
            c.backRightDirection.set(RobotConfig.DRIVE_DIRECTIONS[3]);
        });
    }

    public static ForesightConfig foresightConfig(PedroTuningResult tuning) {
        return new ForesightConfig(c -> {
            if (tuning != null) {
                tuning.applyTo(c);
            } else {
                double forwardDecel = RobotConfig.BRAKE_FORWARD_MM_S2 / PedroPinpointLocalizer.MM_PER_INCH;
                double strafeDecel = RobotConfig.BRAKE_SIDE_MM_S2 / PedroPinpointLocalizer.MM_PER_INCH;
                c.forwardTranslational.set(Controller.proportional(RobotConfig.PEDRO_FWD_P));
                c.strafeTranslational.set(Controller.proportional(RobotConfig.PEDRO_STRAFE_P));
                c.headingFeedback.set(Controller.proportional(RobotConfig.PEDRO_HEADING_P));
                c.coast.set(Controller.sum(Controller.staticFeedforward(RobotConfig.PEDRO_COAST_S),
                        Controller.proportional(RobotConfig.PEDRO_COAST_P)));
                c.brake.set(Controller.proportionalFeedforward(RobotConfig.PEDRO_BRAKE_P));
                c.linearBrakeCoefficients.set(Matrix.diag(0.04, 0.04));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.5 / forwardDecel, 0.5 / strafeDecel));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.045, 0.005));
                c.maxAchievableForwardVelocity.set(RobotConfig.PEDRO_MAX_FWD_VEL);
                c.maxAchievableStrafeVelocity.set(RobotConfig.PEDRO_MAX_STRAFE_VEL);
                c.naturalForwardDeceleration.set(forwardDecel);
                c.naturalStrafeDeceleration.set(strafeDecel);
            }

            c.maxPathSpeed.set(1.0);
            c.maxDecelerationConstraint.set(RobotConfig.PEDRO_MAX_DECEL > 0
                    ? RobotConfig.PEDRO_MAX_DECEL : ForesightConfig.Constraint.NONE);
            c.maxBrakingPower.set(Maths.clip(RobotConfig.PEDRO_MAX_BRAKE_POWER, 0.10, 1.0));
            c.headingDeviationTolerance.set(Math.toRadians(Math.max(5.0, RobotConfig.PEDRO_HEADING_DEV_TOL_DEG)));
            c.translationalDeviationTolerance.set(Math.max(1.0, RobotConfig.PEDRO_TRANS_DEV_TOL_IN));
            c.holdPointTranslationalScaling.set(Maths.clip(RobotConfig.PEDRO_HOLD_TRANS_SCALE, 0.15, 1.0));
            c.holdPointHeadingScaling.set(Maths.clip(RobotConfig.PEDRO_HOLD_HEADING_SCALE, 0.15, 1.0));
            c.headingDriveRatio.set(Maths.clip(RobotConfig.PEDRO_HEADING_DRIVE_RATIO, 0.10, 0.90));
            c.pathSkip.set(false);
        });
    }
}
