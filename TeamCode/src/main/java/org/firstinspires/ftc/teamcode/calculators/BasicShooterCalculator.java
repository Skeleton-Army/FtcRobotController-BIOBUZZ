package org.firstinspires.ftc.teamcode.calculators;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.utils.Angle;
import com.skeletonarmy.marrow.OpModeManager;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.ShooterConfig;
import org.firstinspires.ftc.teamcode.utils.Polynomial;

/**
 * Direct polynomial-based implementation of {@link ShooterCalculator} without
 * exit-speed velocity conversions or speed-corridor range checks, while retaining
 * physical hood angle limit verification.
 */
@Config
public class BasicShooterCalculator implements ShooterCalculator {

    // ------------------------------------------------------------------
    // Models (polynomials in ascending-degree order)
    // ------------------------------------------------------------------

    /** Distance to goal (m) -> target flywheel RPM. Comes from the shooter config. */
    private final Polynomial flywheelRpmModel;

    /** Distance to goal (m) -> hood pitch angle (degrees). Comes from the shooter config. */
    private final Polynomial hoodAngleModel;

    // ------------------------------------------------------------------
    // Turret geometry and hood limits
    // ------------------------------------------------------------------

    /** Turret pivot offset from the robot center, along the robot's forward axis (m). */
    private final double turretOffsetForward;

    /** Turret pivot offset from the robot center, along the robot's left axis (m). */
    private final double turretOffsetLeft;

    /** Smallest launch pitch (degrees) the hood can physically reach. From the config. */
    private final double minHoodAngleDeg;

    /** Largest launch pitch (degrees) the hood can physically reach. From the config. */
    private final double maxHoodAngleDeg;

    private final ShooterConfig config;

    private static final double INCH_TO_METER = 0.0254;
    public static double MPS_TO_RPM = 573;

    public BasicShooterCalculator(ShooterConfig config) {
        if (config == null) {
            throw new IllegalArgumentException("ShooterConfig cannot be null");
        }
        this.flywheelRpmModel = config.getFlywheelConfig().getModel();
        this.hoodAngleModel = config.getHoodConfig().getModel();
        this.turretOffsetForward = config.getTurretConfig().getTurretOffsetY();
        this.turretOffsetLeft = config.getTurretConfig().getTurretOffsetX();
        this.minHoodAngleDeg = Math.toDegrees(config.getHoodConfig().getHoodMin());
        this.maxHoodAngleDeg = Math.toDegrees(config.getHoodConfig().getHoodMax());
        this.config = config;
    }

    // ------------------------------------------------------------------
    // ShooterCalculator interface
    // ------------------------------------------------------------------

    /**
     * Calculates the flywheel rpm and hood angle and checks if angle
     * is reachable using the distance from the robot to the goal
     *
     * @param robotPose the robot's pose
     * @param goalPose the goal's pose
     * @return a ShooterSolution with all the calculated values (rpm, hood angle, hood angle reachability)
     */
    @Override
    public ShooterSolution calculate(Pose robotPose, Pose goalPose) {
        // Turret pivot position in field coordinates
        double turretX = robotPose.x()
                + turretOffsetForward * Math.cos(robotPose.heading())
                - turretOffsetLeft * Math.cos(robotPose.heading());
        double turretY = robotPose.y()
                + turretOffsetForward * Math.sin(robotPose.heading())
                + turretOffsetLeft * Math.sin(robotPose.heading());

        double dx = goalPose.x() - turretX;
        double dy = goalPose.y() - turretY;
        double distance = Math.hypot(dx, dy);

        // Direct polynomial outputs from distance
        double distanceM = distance * INCH_TO_METER;
        int targetRpm = (int) Math.round(flywheelRpmModel.evaluate(distanceM) * MPS_TO_RPM);
        double hoodAngleDeg = hoodAngleModel.evaluate(distanceM);

        // Keep physical hood bounds check
        boolean isHoodAngleReachable = isHoodAngleValid(hoodAngleDeg);
        double turretAngleDeg = Math.toDegrees(calculateTargetAngle(goalPose, new Pose(turretX, turretY)));
        OpModeManager.getTelemetry()
                .addData(
                        "[ShooterCaclulator] Angle DEG",
                        Math.toDegrees(calculateTargetAngle(goalPose, new Pose(turretX, turretY))));
        return new ShooterSolution(targetRpm, hoodAngleDeg, isHoodAngleReachable);
    }

    @Override
    public ShooterSolution calculate(Pose robotPose, Pose goalPose, Twist robotVelocity) {
        return calculate(robotPose, goalPose);
    }

    // ------------------------------------------------------------------
    // Calculations
    // ------------------------------------------------------------------

    public int calculateFlywheelRpm(double distance) {
        return (int) Math.round(flywheelRpmModel.evaluate(distance) * MPS_TO_RPM);
    }

    public double calculateHoodAngleDegrees(double distance) {
        return hoodAngleModel.evaluate(distance);
    }

    public boolean isHoodAngleValid(double hoodAngleDegrees) {
        return hoodAngleDegrees >= minHoodAngleDeg && hoodAngleDegrees <= maxHoodAngleDeg;
    }

    private double calculateTargetAngle(Pose targetPose, Pose robotPose) {
        double heading = Angle.normalizeSigned(robotPose.heading());

        double fieldAngle = Math.atan2(targetPose.y() - robotPose.y(), targetPose.x() - robotPose.x());
        return Angle.normalizeSigned(fieldAngle - heading);
    }
}
