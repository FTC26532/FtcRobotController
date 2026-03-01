package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import com.pedropathing.follower.Follower;


/**
 * Enhanced Turret Control with Shooting-While-Moving Compensation
 *
 * Features:
 * 1. Dynamic RPM Adjustment - Compensates for robot velocity toward/away from target
 * 2. Lead Angle Compensation - Aims ahead based on perpendicular velocity
 * 3. Distance Calculation - Uses AprilTag area with regression equation
 *
 * Key Equations:
 * - Distance: 30665.95 × (target_area)^(-1.99912) meters
 * - RPM: 4900 - (velocity_toward_target × 200)
 * - Lead: atan2(perpendicular_velocity × flight_time, distance)
 *
 * Requires:
 * - PedroPathing Follower for velocity tracking
 * - Claw subsystem with setShooterRPM(double) method
 *
 * Coordinate System: Forward = +X, Left = +Y
 */
public class SetTurretWithIMUVelocity {

    private CRServo turretServo;
    private AnalogInput turretEncoder;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;
    private Follower follower; // PedroPathing follower for velocity tracking
    private Object claw; // Claw object with setShooterRPM method

    // ===== PID Constants =====
    private final double kP = 0.007;
    private final double kD = 0.0004;

    private static final double AIM_DEADBAND = 0.5;
    private static final double LOCK_TOLERANCE = 2.0;

    private static final double MIN_POWER = 0.06;
    private static final double MAX_POWER = 0.5;

    private static final double MAX_ANGULAR_VEL = 220.0;
    private static final double VEL_CLAMP_GAIN = 0.0025;

    // ===== Shooting While Moving Parameters =====
    private static final double BASE_SHOOTER_RPM = 4900.0; // Base RPM when stationary
    private static final double PROJECTILE_VELOCITY_MPS = 15.0; // m/s - tune based on your shooter at 4900 RPM
    private static final double INCHES_TO_METERS = 0.0254;
    private static final double RPM_VELOCITY_GAIN = 200.0; // RPM adjustment per m/s of velocity toward/away target
    private static final double LEAD_COMPENSATION_GAIN = 1.0; // Multiplier for lead angle calculation
    private static final double MIN_RPM = 3000.0;
    private static final double MAX_RPM = 6500.0;

    // Flight time estimation for lead calculation
    private double estimatedFlightTime = 0.0;

    private double lastError = 0;
    private long lastTime = 0;

    private double x = 0;

    private final double HARD_LEFT_LIMIT = -170;
    private final double HARD_RIGHT_LIMIT = 170;

    private double gearRatio;
    private double lastEncoderAngle = 0;
    private double totalEncoderAngle = 0;
    private double totalTurretAngle = 0;
    private double turretZeroOffset = 0;

    private boolean LimelightFollowing = false;
    private boolean initialized = false;
    private int startupCycles = 0;
    private static final int STARTUP_DELAY_LOOPS = 5;

    private double targetFieldAngle = 0.0;
    private double lastLimelightLockedFieldTarget = 0.0;
    private double originalFieldAngleBeforeFollow = 0.0;

    private int targetTagId = 24;

    private boolean following = false;
    private boolean manualControl = false;

    private double lastTurretAngle = 0.0;
    private double turretAngularVelocity = 0.0;

    // Velocity compensation values for telemetry
    private double robotVelocityMagnitude = 0.0;
    private double velocityTowardTarget = 0.0;
    private double velocityPerpendicularToTarget = 0.0;
    private double leadAngleCompensation = 0.0;
    private double adjustedRPM = BASE_SHOOTER_RPM;
    private double targetDistanceMeters = 0.0;

    public SetTurretWithIMUVelocity(HardwareMap hardwareMap, double ratio, Follower pedroFollower, Object clawSubsystem) {
        turretServo = hardwareMap.get(CRServo.class, "turretServo");
        turretEncoder = hardwareMap.get(AnalogInput.class, "turretEncoder");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // Store PedroPathing follower and claw references
        this.follower = pedroFollower;
        this.claw = clawSubsystem;

        limelight.setPollRateHz(100);
        limelight.start();

        gearRatio = ratio;

        pinpoint.setOffsets(106, 56, DistanceUnit.MM);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );

        lastTime = System.nanoTime();
    }

    public void setTargetTag(int id) {
        targetTagId = id;
    }

    public void startFollowing() {
        following = true;
        manualControl = false;
        lastError = 0;

        double robotHeading = pinpoint.getHeading(AngleUnit.DEGREES);
        originalFieldAngleBeforeFollow = normalize(robotHeading + getTurretAngle());

        targetFieldAngle = lastLimelightLockedFieldTarget;
    }

    public void stopFollowing() {
        following = true;
        manualControl = false;
        LimelightFollowing = false;
        lastError = 0;

        targetFieldAngle = originalFieldAngleBeforeFollow;
    }

    public void manual(double power) {
        manualControl = true;
        following = false;
        LimelightFollowing = false;
        double angle = getTurretAngle();
        turretServo.setPower(applyHardLimits(power, angle));
    }

    // Shift turret manually if Limelight not following
    public void shiftTurret(double deltaFieldDeg) {
        targetFieldAngle += deltaFieldDeg;
    }

    private double applyHardLimits(double power, double angle) {
        if (angle <= HARD_LEFT_LIMIT && power < 0) return 0;
        if (angle >= HARD_RIGHT_LIMIT && power > 0) return 0;
        return power;
    }

    public boolean isFollowing() {
        return LimelightFollowing;
    }

    public double getTurretAngle() {
        return normalize(totalTurretAngle - turretZeroOffset);
    }

    /**
     * Calculate velocity compensation for shooting while moving
     * Returns adjusted RPM based on robot velocity relative to target
     */
    private double calculateVelocityCompensatedRPM(double targetAngleDeg) {
        // Get velocity components in inches/sec from PedroPathing
        double velX = follower.getVelocity().getXComponent(); // Forward velocity (positive forward)
        double velY = follower.getVelocity().getYComponent(); // Strafe velocity (positive left)

        // Convert to m/s
        double velXMeters = velX * INCHES_TO_METERS;
        double velYMeters = velY * INCHES_TO_METERS;

        // Calculate velocity magnitude
        robotVelocityMagnitude = Math.sqrt(velXMeters * velXMeters + velYMeters * velYMeters);

        // Convert target angle to radians (field-relative)
        double targetAngleRad = Math.toRadians(targetAngleDeg);

        // Calculate velocity component toward target (positive = moving toward, negative = moving away)
        // Target angle represents direction TO target from robot
        velocityTowardTarget = velXMeters * Math.cos(targetAngleRad) + velYMeters * Math.sin(targetAngleRad);

        // Calculate velocity perpendicular to shooting direction (for lead angle)
        velocityPerpendicularToTarget = -velXMeters * Math.sin(targetAngleRad) + velYMeters * Math.cos(targetAngleRad);

        // Adjust RPM based on velocity toward/away from target
        // Moving toward target: reduce RPM (projectile has robot velocity added)
        // Moving away: increase RPM (need to overcome robot motion)
        double rpmAdjustment = -velocityTowardTarget * RPM_VELOCITY_GAIN;

        double compensatedRPM = BASE_SHOOTER_RPM + rpmAdjustment;

        // Clamp RPM to safe operating range
        compensatedRPM = Math.max(MIN_RPM, Math.min(MAX_RPM, compensatedRPM));

        return compensatedRPM;
    }

    /**
     * Calculate lead angle compensation for moving target interception
     * Uses perpendicular velocity component to predict where to aim
     * Distance calculated from target area using regression equation
     */
    private double calculateLeadAngleCompensation(LLResultTypes.FiducialResult fiducial) {
        if (fiducial == null) return 0.0;

        // Get target area from AprilTag (percentage of image)
        double targetArea = fiducial.getTargetArea();

        // Calculate distance using regression equation: y = 30665.95 * x^(-1.99912)
        // where x = target area (%), y = distance (meters)
        targetDistanceMeters = 30665.95 * Math.pow(targetArea, -1.99912);

        // Clamp to reasonable range to avoid extreme values
        targetDistanceMeters = Math.max(0.5, Math.min(targetDistanceMeters, 10.0));

        // Estimate flight time: distance / projectile_velocity
        estimatedFlightTime = targetDistanceMeters / PROJECTILE_VELOCITY_MPS;

        // Calculate how far perpendicular the robot will move during flight
        double perpendicularDisplacement = velocityPerpendicularToTarget * estimatedFlightTime;

        // Convert displacement to angle offset
        // tan(angle) = perpendicular_displacement / distance_to_target
        double leadAngleRad = Math.atan2(perpendicularDisplacement, targetDistanceMeters);
        double leadAngleDeg = Math.toDegrees(leadAngleRad) * LEAD_COMPENSATION_GAIN;

        return leadAngleDeg;
    }

    /**
     * Update shooter RPM through claw subsystem using reflection
     */
    private void updateShooterRPM(double rpm) {
        try {
            // Use reflection to call setShooterRPM on claw object
            java.lang.reflect.Method method = claw.getClass().getMethod("setShooterRPM", double.class);
            method.invoke(claw, rpm);
            adjustedRPM = rpm;
        } catch (Exception e) {
            // Fallback: set to base RPM if reflection fails
            adjustedRPM = BASE_SHOOTER_RPM;
        }
    }

    public void update(Telemetry telemetry) {

        pinpoint.update();

        // Update PedroPathing follower to get latest velocity
        follower.update();

        double voltage = turretEncoder.getVoltage();
        double encoderAngle = (voltage / 3.3) * 360.0;

        if (!initialized) {
            lastEncoderAngle = encoderAngle;
            totalEncoderAngle = 0;
            totalTurretAngle = 0;
            turretZeroOffset = 0;
            startupCycles = 0;
            turretServo.setPower(0);
            initialized = true;
            limelight.pipelineSwitch(6);
            lastTime = System.nanoTime();
            lastTurretAngle = 0;
            return;
        }

        if (startupCycles < STARTUP_DELAY_LOOPS) {
            startupCycles++;
            turretServo.setPower(0);
            telemetry.addData("Turret", "STARTUP LOCK");
            return;
        }

        double delta = encoderAngle - lastEncoderAngle;
        if (delta > 180) delta -= 360;
        if (delta < -180) delta += 360;

        totalEncoderAngle += delta;
        lastEncoderAngle = encoderAngle;
        totalTurretAngle = totalEncoderAngle / gearRatio;

        double turretAngle = getTurretAngle();

        long now = System.nanoTime();
        double dt = (now - lastTime) / 1e9;
        lastTime = now;
        if (dt < 0.005) dt = 0.005;

        turretAngularVelocity = normalize(turretAngle - lastTurretAngle) / dt;
        lastTurretAngle = turretAngle;

        double robotHeading = pinpoint.getHeading(AngleUnit.DEGREES);
        double targetRobotAngle = normalize(targetFieldAngle - robotHeading);

        LimelightFollowing = false;
        LLResult result = limelight.getLatestResult();
        LLResultTypes.FiducialResult targetFiducial = null;

        if (result != null && result.isValid()) {
            for (LLResultTypes.FiducialResult fid : result.getFiducialResults()) {
                if (fid.getFiducialId() == targetTagId) {
                    x = fid.getTargetXDegrees();
                    LimelightFollowing = true;
                    targetFiducial = fid;
                    break;
                }
            }
        }

        // Get robot velocity from PedroPathing
          // Calculate lead angle compensation if tracking target
        leadAngleCompensation = 0.0;
        if (LimelightFollowing && targetFiducial != null) {
            leadAngleCompensation = calculateLeadAngleCompensation(targetFiducial);

            // Apply lead compensation to target angle
            double fieldTarget = normalize(robotHeading + turretAngle - x + leadAngleCompensation);
            lastLimelightLockedFieldTarget = fieldTarget;
            targetFieldAngle = fieldTarget;
            targetRobotAngle = normalize(targetFieldAngle - robotHeading);

            // Calculate and set compensated RPM
            double compensatedRPM = calculateVelocityCompensatedRPM(targetFieldAngle);
            updateShooterRPM(compensatedRPM);
        } else if (LimelightFollowing) {
            // Tracking but no fiducial data - use basic tracking
            double fieldTarget = normalize(robotHeading + turretAngle - x);
            lastLimelightLockedFieldTarget = fieldTarget;
            targetFieldAngle = fieldTarget;
            targetRobotAngle = normalize(targetFieldAngle - robotHeading);

            // Set base RPM when no velocity compensation available
            updateShooterRPM(BASE_SHOOTER_RPM);
        } else {
            // Not tracking - set base RPM
            updateShooterRPM(BASE_SHOOTER_RPM);
        }

        double error = normalize(targetRobotAngle - turretAngle);
        double derivative = (error - lastError) / dt;
        lastError = error;

        boolean isLocked = LimelightFollowing && Math.abs(x) < LOCK_TOLERANCE;

        if (Math.abs(error) < AIM_DEADBAND) {
            turretServo.setPower(0);
            telemetry.addData("Turret", isLocked ? "LOCKED" : "HOLDING");

            // Display velocity compensation data
            if (LimelightFollowing) {
                telemetry.addData("Target Dist (m)", String.format("%.2f", targetDistanceMeters));
                telemetry.addData("Robot Vel (m/s)", String.format("%.2f", robotVelocityMagnitude));
                telemetry.addData("Vel → Target (m/s)", String.format("%.2f", velocityTowardTarget));
                telemetry.addData("Vel ⊥ Target (m/s)", String.format("%.2f", velocityPerpendicularToTarget));
                telemetry.addData("Lead Angle (deg)", String.format("%.2f", leadAngleCompensation));
                telemetry.addData("Adjusted RPM", String.format("%.0f", adjustedRPM));
                telemetry.addData("Flight Time (s)", String.format("%.3f", estimatedFlightTime));
            }
            return;
        }

        double power = kP * error + kD * derivative;

        double velFrac = Math.min(1.0, Math.abs(turretAngularVelocity) / MAX_ANGULAR_VEL);
        power *= (1.0 - velFrac * VEL_CLAMP_GAIN * 100.0);

        power = Math.max(-MAX_POWER, Math.min(MAX_POWER, power));
        if (Math.abs(error) > 3.0) power += Math.signum(power) * MIN_POWER;

        power = applyHardLimits(power, turretAngle);
        turretServo.setPower(power);

        telemetry.addData("Mode", LimelightFollowing ? "LIMELIGHT TRACKING" : "MANUAL/IDLE");
        telemetry.addData("Locked", isLocked);
        telemetry.addData("Turret Angle", turretAngle);
        telemetry.addData("Field Target", targetFieldAngle);
        telemetry.addData("X Error (deg)", x);
        telemetry.addData("Error", error);
        telemetry.addData("Turret Vel (deg/s)", turretAngularVelocity);
        telemetry.addData("Power", power);

        // Display velocity compensation data
        if (LimelightFollowing) {
            telemetry.addData("Target Dist (m)", String.format("%.2f", targetDistanceMeters));
            telemetry.addData("Robot Vel (m/s)", String.format("%.2f", robotVelocityMagnitude));
            telemetry.addData("Vel → Target (m/s)", String.format("%.2f", velocityTowardTarget));
            telemetry.addData("Vel ⊥ Target (m/s)", String.format("%.2f", velocityPerpendicularToTarget));
            telemetry.addData("Lead Angle (deg)", String.format("%.2f", leadAngleCompensation));
            telemetry.addData("Adjusted RPM", String.format("%.0f", adjustedRPM));
            telemetry.addData("RPM Δ", String.format("%+.0f", adjustedRPM - BASE_SHOOTER_RPM));
        }
    }

    private double normalize(double deg) {
        return ((deg + 180) % 360 + 360) % 360 - 180;
    }
}