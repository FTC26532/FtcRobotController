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

import java.util.List;

public class SetTurretWithIMU {

    private CRServo turretServo;
    double Distance;
    private AnalogInput turretEncoder;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;

    // ===== PID Constants =====
    private final double kP = 0.007;
    double area;
    private final double kD = 0.0004;

    private static final double AIM_DEADBAND = 0.5;
    private static final double LOCK_TOLERANCE = 2.0;

    private static final double MIN_POWER = 0.06;
    private static final double MAX_POWER = 0.5;

    private static final double MAX_ANGULAR_VEL = 220.0;
    private static final double VEL_CLAMP_GAIN = 0.0025;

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

    public SetTurretWithIMU(HardwareMap hardwareMap, double ratio) {
        turretServo = hardwareMap.get(CRServo.class, "turretServo");
        turretEncoder = hardwareMap.get(AnalogInput.class, "turretEncoder");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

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
    private double calculateDistance(double area) {


        // Get target area from AprilTag (percentage of image)


        // Calculate distance using regression equation: y = 30665.95 * x^(-1.99912)
        // where x = target area (%), y = distance (meters)
        double targetDistanceMeters = 30665.95 /area;

        // Clamp to reasonable range to avoid extreme values


        // Estimate flight time: distance / projectile_velocity

        // Convert displacement to angle offset
        // tan(angle) = perpendicular_displacement / distance_to_target
        return targetDistanceMeters;
    }
    public double getDistance(){
        return Distance;
    }


    public double getTurretAngle() {
        return normalize(totalTurretAngle - turretZeroOffset);
    }

    public void setPipeLine(int pipelineNumber){
        limelight.pipelineSwitch(pipelineNumber);
    }
    public void update(Telemetry telemetry) {


        pinpoint.update();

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

        if (result != null && result.isValid()) {
            for (LLResultTypes.FiducialResult fid : result.getFiducialResults()) {
                if (fid.getFiducialId() == targetTagId) {
                    x = fid.getTargetXDegrees();
                    area = result.getTa();
                    LimelightFollowing = true;
                    break;
                }
            }
        }

        if (LimelightFollowing) {
            double fieldTarget = normalize(robotHeading + turretAngle - x);
            lastLimelightLockedFieldTarget = fieldTarget;
            targetFieldAngle = fieldTarget;
            targetRobotAngle = normalize(targetFieldAngle - robotHeading);
        }


        double error = normalize(targetRobotAngle - turretAngle);
        double derivative = (error - lastError) / dt;
        lastError = error;

        boolean isLocked = LimelightFollowing && Math.abs(x) < LOCK_TOLERANCE;

        if (Math.abs(error) < AIM_DEADBAND) {
            turretServo.setPower(0);
            telemetry.addData("Turret", isLocked ? "LOCKED" : "HOLDING");
            return;
        }

        double power = kP * error + kD * derivative;

        double velFrac = Math.min(1.0, Math.abs(turretAngularVelocity) / MAX_ANGULAR_VEL);
        power *= (1.0 - velFrac * VEL_CLAMP_GAIN * 100.0);

        power = Math.max(-MAX_POWER, Math.min(MAX_POWER, power));
        if (Math.abs(error) > 3.0) power += Math.signum(power) * MIN_POWER;

        power = applyHardLimits(power, turretAngle);
        turretServo.setPower(power);
        Distance = calculateDistance(area);

        telemetry.addData("Mode", LimelightFollowing ? "LIMELIGHT TRACKING" : "MANUAL/IDLE");
        telemetry.addData("Locked", isLocked);
        telemetry.addData("Turret Angle", turretAngle);
        telemetry.addData("Field Target", targetFieldAngle);
        telemetry.addData("X Error (deg)", x);
        telemetry.addData("Error", error);
        telemetry.addData("Turret Vel (deg/s)", turretAngularVelocity);
        telemetry.addData("Power", power);
        telemetry.addData("distance", Distance);
    }

    private double normalize(double deg) {
        return ((deg + 180) % 360 + 360) % 360 - 180;
    }
}
