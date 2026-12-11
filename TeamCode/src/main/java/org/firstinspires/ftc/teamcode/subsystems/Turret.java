package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.TurretConfig.*;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.hardware.AbsoluteAnalogEncoder;
import com.seattlesolvers.solverslib.hardware.motors.CRServoEx;
import com.seattlesolvers.solverslib.util.MathUtils;
import com.skeletonarmy.marrow.TimerEx;
import com.skeletonarmy.marrow.settings.Settings;
import java.util.concurrent.TimeUnit;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.utils.MathUtilities;

public class Turret extends SubsystemBase {
    private boolean disabled = false;
    private double lastWrappedTarget = 0;
    private boolean hasWrappedTarget = false;
    private double filteredTargetVel = 0;
    private double filteredTargetAccel = 0;
    private double targetVel = 0;
    private double lastTargetAngle = 0;
    private double stallVelocity = 0;
    private long lastTargetUpdateTime = 0;
    private boolean emergencyStop = false;
    private double voltage;
    private final boolean isInfinite;
    private double lastRawAngle = 0;
    private double accumulatedAngle = 0;
    private boolean hasLastRawAngle = false;
    private double lastEncoderPos = 0;
    private long lastEncoderTime = 0;
    private boolean hasLastEncoderSample = false;
    private final TimerEx startupTimer;
    private final TimerEx stallTimer;
    private Pose targetPose;
    private final CRServo turret;
    private final PIDController turretPID;
    private final Supplier<Pose> poseSupplier;
    private final Motor.Encoder encoder;

    public Turret(final HardwareMap hardwareMap, final Supplier<Pose> poseSupplier) {
        super();
        encoder = new MotorEx(hardwareMap, ENCODER_NAME).encoder;
        encoder.setDistancePerPulse((Math.PI * 2) / (ENCODER_CPR * GEAR_RATIO));

        turret = new CRServo(hardwareMap, TURRET_NAME);
        turretPID = new PIDController(TURRET_KP, TURRET_KI, TURRET_KD);
        turretPID.setTolerance(TURRET_POSITION_TOLERANCE, TURRET_VELOCITY_TOLERANCE);

        this.poseSupplier = poseSupplier;
        targetPose = Pose.zero();

        setTargetAngle(0);

        voltage = VoltageGetter.getInstance().getVoltage();

        startupTimer = new TimerEx(TimeUnit.SECONDS);
        stallTimer = new TimerEx(TimeUnit.SECONDS);

        isInfinite = Settings.get("infinite_turret", false);
    }

    @Override
    public void periodic() {
        startupTimer.start();

        if (isTurretDamaged()) {
            emergencyStop = true;
        }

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
        hasLastRawAngle = false;
        hasLastEncoderSample = false;
        stallVelocity = 0;
    }

    public void disable() {
        disabled = true;
    }

    public void enable() {
        disabled = false;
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
        return dt <= MIN_UPDATE_DT || startupTimer.getElapsed() < STARTUP_SETTLE_TIME;
    }

    private double computeRawTargetVel(double currentTargetAngle, double dt) {
        double deltaAngle = Angle.normalizeSigned(currentTargetAngle - lastTargetAngle);
        double rawVel = deltaAngle / dt;
        return MathUtils.clamp(rawVel, -MAX_TARGET_VEL, MAX_TARGET_VEL);
    }

    private double computeRawTargetAccel(double rawTargetVel, double dt) {
        double rawAccel = (rawTargetVel - targetVel) / dt;
        return MathUtils.clamp(rawAccel, -MAX_TARGET_ACCEL, MAX_TARGET_ACCEL);
    }

    private void updateFilteredKinematics(double rawTargetVel, double rawTargetAccel) {
        filteredTargetVel = MathUtilities.lowPassFilter(rawTargetVel, filteredTargetVel, TURRET_DERIVATIVE_GAIN);
        filteredTargetAccel =
                MathUtilities.lowPassFilter(rawTargetAccel, filteredTargetAccel, TURRET_SECOND_DERIVATIVE_GAIN);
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

    private double wrapToTarget(
            double current, double target, double min, double max, boolean wrap, double lastCommanded) {
        double closest = current + MathUtils.normalizeAngle(target - current, false, AngleUnit.RADIANS);

        if (isInfinite) {
            min = Double.NEGATIVE_INFINITY;
            max = Double.POSITIVE_INFINITY;
        }

        if (!wrap) return MathUtils.clamp(closest, min, max);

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

        if (!isInfinite) {
            return Angle.normalizeSigned(rawAngle);
        }

        if (!hasLastRawAngle) {
            lastRawAngle = rawAngle;
            accumulatedAngle = Angle.normalizeSigned(rawAngle);
            hasLastRawAngle = true;
        } else {
            double delta = Angle.normalizeSigned(rawAngle - lastRawAngle);
            accumulatedAngle += delta;
            lastRawAngle = rawAngle;
        }

        return accumulatedAngle;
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

        if (Math.abs(error) > TURRET_IZONE) {
            turretPID.clearTotalError();
        }

        return pid;
    }

    private double computeFeedforward(double netVel, double netAccel) {
        return (netVel * TURRET_KV) + (netAccel * TURRET_KA);
    }

    private double computeStaticComp(double totalRequest) {
        if (Math.abs(totalRequest) >= TURRET_MIN_VOLTAGE) {
            return (totalRequest > 0) ? TURRET_KS : -TURRET_KS;
        }
        return 0;
    }

    private double clampVoltage(double desiredVoltage) {
        return Math.max(-voltage, Math.min(voltage, desiredVoltage));
    }

    private double calculateTargetAngle(Pose targetPose, Pose robotPose) {
        double heading = robotPose.heading();
        double turretX = robotPose.x() + TURRET_OFFSET_X * Math.cos(heading) - TURRET_OFFSET_Y * Math.sin(heading);
        double turretY = robotPose.y() + TURRET_OFFSET_X * Math.sin(heading) + TURRET_OFFSET_Y * Math.cos(heading);

        double fieldAngle = Math.atan2(targetPose.y() - turretY, targetPose.x() - turretX);
        return Angle.normalizeSigned(fieldAngle - heading);
    }

    private void setTargetAngle(double targetAngleRad) {

        double lastCmd = hasWrappedTarget ? lastWrappedTarget : getAngle();

        double wrapped = wrapToTarget(lastCmd, targetAngleRad, TURRET_MIN, TURRET_MAX, !isInfinite, lastCmd);

        lastWrappedTarget = wrapped;
        hasWrappedTarget = true;

        turretPID.setSetPoint(wrapped);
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
        if (dt > MIN_UPDATE_DT) {
            stallVelocity = Angle.normalizeSigned(pos - lastEncoderPos) / dt;
            lastEncoderPos = pos;
            lastEncoderTime = now;
        }

        boolean motorTryingToMove = Math.abs(turret.getRawPower()) > STALL_MIN_POWER;
        boolean turretMoving = Math.abs(stallVelocity) > STALL_MIN_VELOCITY;

        boolean isStalling = motorTryingToMove && !turretMoving;

        if (isStalling) {
            stallTimer.start();

            if (stallTimer.getElapsed() > TRAVEL_TIME_THRESHOLD) {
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
