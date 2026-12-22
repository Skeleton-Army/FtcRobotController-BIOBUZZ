package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.util.MathUtils;
import com.skeletonarmy.marrow.TimerEx;
import java.util.concurrent.TimeUnit;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.TurretConfig;
import org.firstinspires.ftc.teamcode.utils.MathUtilities;

public class Turret extends SubsystemBase {

    // =========================================================================
    // Hardware & Configuration
    // =========================================================================
    private final CRServo turret;
    private final Motor.Encoder encoder;
    private final TurretConfig config;
    private final Supplier<Pose> poseSupplier;

    // =========================================================================
    // Control Loop & PID Target Tracking
    // =========================================================================
    private final PIDController turretPID;
    private Pose targetPose;
    private double lastWrappedTarget = 0;
    private boolean hasWrappedTarget = false;

    // =========================================================================
    // Kinematics & Velocity Filtering
    // =========================================================================
    private double targetVel = 0;
    private double lastTargetAngle = 0;
    private long lastTargetUpdateTime = 0;
    private double filteredTargetVel = 0;
    private double filteredTargetAccel = 0;

    // =========================================================================
    // Encoder Sampling State
    // =========================================================================
    private double lastEncoderPos = 0;
    private long lastEncoderTime = 0;
    private boolean hasLastEncoderSample = false;

    // =========================================================================
    // Safety, Power & Timers
    // =========================================================================
    private final TimerEx startupTimer;
    private final TimerEx stallTimer;
    private boolean disabled = false;
    private boolean emergencyStop = false;
    private double stallVelocity = 0;
    private double voltage;

    public Turret(final HardwareMap hardwareMap, TurretConfig turretConfig, final Supplier<Pose> poseSupplier) {
        super();
        config = turretConfig;
        encoder = new MotorEx(hardwareMap, config.getEncoderName()).encoder;
        encoder.setDistancePerPulse((Math.PI * 2) / (config.getEncoderCPR() * config.getGearRatio()));

        turret = new CRServo(hardwareMap, config.getTurretName());
        turretPID = new PIDController(config.getTurretKp(), config.getTurretKi(), config.getTurretKd());
        turretPID.setTolerance(config.getTurretPositionTolerance(), config.getTurretVelocityTolerance());

        this.poseSupplier = poseSupplier;
        targetPose = Pose.zero();

        setTargetAngle(0);

        voltage = VoltageGetter.getInstance().getVoltage();

        startupTimer = new TimerEx(TimeUnit.SECONDS);
        stallTimer = new TimerEx(TimeUnit.SECONDS);
    }

    @Override
    public void periodic() {
        startupTimer.start();

        if (emergencyStop || disabled) {
            turret.stopMotor();
            return;
        }

        setTargetAngle(getTargetAngle());
        updateTurretPID();
    }

    public boolean reachedAngle() {
        return turretPID.atSetPoint();
    }

    public double getAngle(AngleUnit angleUnit) {
        return angleUnit == AngleUnit.DEGREES ? Math.toDegrees(getAngle()) : getAngle();
    }

    public double getTargetAngle(AngleUnit angleUnit) {
        return angleUnit == AngleUnit.DEGREES ? Math.toDegrees(getTargetAngle()) : getTargetAngle();
    }

    public double getWrappedTargetAngle() {
        return turretPID.getSetPoint();
    }

    public void resetTurret() {
        encoder.reset();
        hasWrappedTarget = false;
        lastWrappedTarget = 0;
        hasLastEncoderSample = false;
        stallVelocity = 0;
    }

    public void disable() {
        disabled = true;
        hasWrappedTarget = false;
        lastWrappedTarget = 0;
    }

    public void enable() {
        disabled = false;
        hasWrappedTarget = false;
        lastWrappedTarget = 0;
    }

    private double[] calculateNetTargetKinematics() {
        long currentTime = System.nanoTime();
        double currentTargetAngle = turretPID.getSetPoint();

        if (lastTargetUpdateTime == 0) {
            recordTargetSample(currentTargetAngle, currentTime);
            return zeroKinematics();
        }

        double dt = (currentTime - lastTargetUpdateTime) / 1e9;

        if (shouldSkipUpdate(dt)) {
            recordTargetSample(currentTargetAngle, currentTime);
            targetVel = 0;
            return zeroKinematics();
        }

        double rawTargetVel = computeRawTargetVel(currentTargetAngle, dt);
        double rawTargetAccel = computeRawTargetAccel(rawTargetVel, dt);

        updateFilteredKinematics(rawTargetVel, rawTargetAccel);

        targetVel = rawTargetVel;
        recordTargetSample(currentTargetAngle, currentTime);

        return computeNetMotion();
    }

    public void updateVoltage(double voltage) {
        this.voltage = voltage;
    }

    private boolean shouldSkipUpdate(double dt) {
        return dt <= config.getMinUpdateDt() || startupTimer.getElapsed() < config.getStartupSettleTime();
    }

    private double computeRawTargetVel(double currentTargetAngle, double dt) {
        double deltaAngle = Angle.normalizeSigned(currentTargetAngle - lastTargetAngle);
        double rawVel = deltaAngle / dt;
        return MathUtils.clamp(rawVel, -config.getMaxTargetVel(), config.getMaxTargetVel());
    }

    private double computeRawTargetAccel(double rawTargetVel, double dt) {
        double rawAccel = (rawTargetVel - targetVel) / dt;
        return MathUtils.clamp(rawAccel, -config.getMaxTargetAccel(), config.getMaxTargetAccel());
    }

    private void updateFilteredKinematics(double rawTargetVel, double rawTargetAccel) {
        filteredTargetVel =
                MathUtilities.lowPassFilter(rawTargetVel, filteredTargetVel, config.getTurretDerivativeGain());
        filteredTargetAccel = MathUtilities.lowPassFilter(
                rawTargetAccel, filteredTargetAccel, config.getTurretSecondDerivativeGain());
    }

    private double[] computeNetMotion() {
        double netVel = filteredTargetVel;
        double netAccel = filteredTargetAccel;
        return new double[] {netVel, netAccel};
    }

    private double[] zeroKinematics() {
        return new double[] {0, 0};
    }

    private void recordTargetSample(double angle, long time) {
        lastTargetAngle = angle;
        lastTargetUpdateTime = time;
    }

    private double wrapToTarget(double current, double target, double min, double max, double lastCommanded) {
        double closest = current + MathUtils.normalizeAngle(target - current, false, AngleUnit.RADIANS);

        boolean closestInRange = closest >= min && closest <= max;

        double wrapped = (closest < min) ? closest + 2 * Math.PI : closest - 2 * Math.PI;
        boolean wrappedInRange = wrapped >= min && wrapped <= max;

        // Only one side is valid -> unambiguous
        if (closestInRange && !wrappedInRange) return closest;
        if (!closestInRange && wrappedInRange) return wrapped;

        // From here on, only two cases remain: both valid (overlap band) or neither valid (deadzone).
        if (closestInRange) {
            // Overlap band: both sides are technically legal. Stick with
            // whichever is closer to what we last commanded, to avoid flip-flop.
            double distToClosest = Math.abs(closest - lastCommanded);
            double distToWrapped = Math.abs(wrapped - lastCommanded);
            return (distToClosest <= distToWrapped) ? closest : wrapped;
        }

        // Neither side reachable -> true deadzone, clamp to nearest limit
        return (closest < min) ? min : max;
    }

    /** Current turret position in radians. */
    private double getAngle() {
        double rawAngle = encoder.getDistance();
        return Angle.normalizeSigned(rawAngle);
    }

    private void updateTurretPID() {
        if (shouldDisableTurret()) {
            turret.set(0);
            return;
        }

        double pid = computePID();

        double[] netKinematics = calculateNetTargetKinematics();
        double ffBase = computeFeedforward(netKinematics[0], netKinematics[1]);

        double totalRequest = pid + ffBase;
        double staticComp = computeStaticComp(totalRequest);

        double desiredVoltage = clampVoltage(totalRequest + staticComp);

        if (voltage != 0) {
            turret.set(desiredVoltage / voltage);
        } else {
            turret.set(0);
        }
    }

    private boolean shouldDisableTurret() {
        return disabled || emergencyStop;
    }

    private double computePID() {
        double measuredPos = getAngle();

        double pid = turretPID.calculate(measuredPos);
        double error = turretPID.getPositionError();

        if (Math.abs(error) > config.getTurretIzone()) {
            turretPID.clearTotalError();
        }

        return pid;
    }

    private double computeFeedforward(double netVel, double netAccel) {
        return (netVel * config.getTurretKv()) + (netAccel * config.getTurretKa());
    }

    private double computeStaticComp(double totalRequest) {
        if (Math.abs(totalRequest) >= config.getTurretMinVoltage()) {
            return (totalRequest > 0) ? config.getTurretKs() : -config.getTurretKs();
        }
        return 0;
    }

    private double clampVoltage(double desiredVoltage) {
        return Math.max(-voltage, Math.min(voltage, desiredVoltage));
    }

    private double calculateTargetAngle(Pose targetPose, Pose robotPose) {
        double heading = robotPose.heading();
        double turretX = robotPose.x()
                + config.getTurretOffsetX() * Math.cos(heading)
                - config.getTurretOffsetY() * Math.sin(heading);
        double turretY = robotPose.y()
                + config.getTurretOffsetX() * Math.sin(heading)
                + config.getTurretOffsetY() * Math.cos(heading);

        double fieldAngle = Math.atan2(targetPose.y() - turretY, targetPose.x() - turretX);
        return Angle.normalizeSigned(fieldAngle - heading);
    }

    private void setTargetAngle(double targetAngleRad) {
        double setPoint;
        if (config.isTurretInfinite()) {
            double measuredPos = getAngle();
            double error = Angle.normalizeSigned(targetAngleRad - measuredPos);
            setPoint = measuredPos + error;
        } else {
            double lastCmd = hasWrappedTarget ? lastWrappedTarget : getAngle();
            setPoint = wrapToTarget(lastCmd, targetAngleRad, config.getTurretMin(), config.getTurretMax(), lastCmd);
        }

        lastWrappedTarget = setPoint;
        hasWrappedTarget = true;

        turretPID.setSetPoint(setPoint);
    }

    private boolean isTurretDamaged() {
        long now = System.nanoTime();
        double pos = encoder.getDistance();

        if (!hasLastEncoderSample) {
            lastEncoderPos = pos;
            lastEncoderTime = now;
            hasLastEncoderSample = true;
            stallVelocity = 0;
        }

        double dt = (now - lastEncoderTime) / 1e9;
        if (dt > config.getMinUpdateDt()) {
            stallVelocity = Angle.normalizeSigned(pos - lastEncoderPos) / dt;
            lastEncoderPos = pos;
            lastEncoderTime = now;
        }

        boolean motorTryingToMove = Math.abs(turret.getRawPower()) > config.getStallMinPower();
        boolean turretMoving = Math.abs(stallVelocity) > config.getStallMinVelocity();

        boolean isStalling = motorTryingToMove && !turretMoving;

        if (isStalling) {
            stallTimer.start();

            if (stallTimer.getElapsed() > config.getTravelTimeThreshold()) {
                RobotLog.addGlobalWarningMessage("TURRET STALL DETECTED.");
                return true;
            }
        } else {
            stallTimer.restart();
            stallTimer.pause();
        }

        return false;
    }

    private double getTargetAngle() {
        return calculateTargetAngle(targetPose, poseSupplier.get());
    }

    public void setTargetPose(Pose target) {
        targetPose = target;
    }
}
