package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class SetTurretAngle {

    private CRServo turretServo;
    private AnalogInput turretEncoder;

    private static final double MAX_VOLTAGE = 3.3;
    private static final double GEAR_RATIO = 3.6;

    // PIDF constants
    private double kP = 0.02;
    private double kI = 0.00003;
    private double kD = 0.001;
    private double kS = 0.08;   // static friction overcome

    private double targetAngle = 180;
    private double lastEncoderAngle = 0;
    private double totalAngle = 180;
    private double lastError = 0;
    private double integral = 0;

    private boolean initialized = false;

    public SetTurretAngle(HardwareMap hardwareMap) {
        turretServo = hardwareMap.get(CRServo.class, "turretServo");
        turretEncoder = hardwareMap.get(AnalogInput.class, "turretEncoder");
    }

    private double readEncoder() {
        double voltage = turretEncoder.getVoltage();
        return (voltage / MAX_VOLTAGE) * 360.0;
    }

    public void setAngle(double angle) {
        targetAngle = angle;
    }

    public void shift(double delta) {
        targetAngle += delta;
    }

    public double getAngle() {
        return totalAngle;
    }

    public void update() {
        double raw = readEncoder();

        if (!initialized) {
            lastEncoderAngle = raw;
            initialized = true;
            return;
        }

        // unwrap analog
        double delta = raw - lastEncoderAngle;
        if (delta > 180) delta -= 360;
        if (delta < -180) delta += 360;
        lastEncoderAngle = raw;

        totalAngle += delta / GEAR_RATIO;

        // -------------------------------
        // HARD LIMIT: turretAngle < 180°
        // -------------------------------
        if (totalAngle >= 180) {
            totalAngle = 180;
        }

        // Clamp targetAngle so it can never exceed 180
        if (targetAngle > 180) {
            targetAngle = 180;
        }

        // shortest path
        double error = targetAngle - totalAngle;

        // PID
        integral += error;
        double derivative = error - lastError;
        lastError = error;

        double output = kP * error + kI * integral + kD * derivative;

        // static feedforward
        if (Math.abs(output) > 0.001) {
            output += Math.signum(output) * kS;
        }

        // -----------------------------------------
        // BLOCK SERVO FROM MOVING PAST 180°
        // -----------------------------------------
        if (totalAngle >= 180 && output > 0) {
            output = 0;   // do NOT allow movement further right
        }

        output = Math.max(-1, Math.min(1, output));
        turretServo.setPower(output);
    }

}
