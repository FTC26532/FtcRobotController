package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Claw {

    public DcMotor intakeMotor, transferMotor;
    public DcMotorEx shooterMotor, shooterMotor2;
    public Servo blockServo, liftServo;

    // Simple P controller for shooter power
    private double kP_shooter = 0.00025;   // tune this
    private double basePower = 0.0;        // feedforward-ish term

    private double targetRPM = 0;

    private double TICKS_PER_REV;

    public Claw(HardwareMap hardwareMap) {

        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor2 = hardwareMap.get(DcMotorEx.class, "shooterMotor2");

        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor2.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        blockServo = hardwareMap.get(Servo.class, "blockServo");
        liftServo = hardwareMap.get(Servo.class, "liftServo");

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        TICKS_PER_REV = shooterMotor.getMotorType().getTicksPerRev();
    }

    // --------------------------
    // Shooter Control (Power-Based)
    // --------------------------

    public void setShooterRPM(double rpm) {
        targetRPM = rpm;
    }

    public void stopShooter() {
        targetRPM = 0;
        shooterMotor.setPower(0);
        shooterMotor2.setPower(0);
    }

    public double getRPM() {
        double ticksPerSec = shooterMotor.getVelocity(); // works even in RUN_WITHOUT_ENCODER on DcMotorEx
        return (ticksPerSec / TICKS_PER_REV) * 60*60;
    }

    // Call this every loop
    public void updateShooterPID() {
        if (targetRPM <= 0) {
            shooterMotor.setPower(0);
            shooterMotor2.setPower(0);
            return;
        }

        double currentRPM = getRPM();
        double error = targetRPM - currentRPM;

        // FAST SPIN-UP
        double power;
        if (currentRPM < targetRPM * 0.85) {
            power = 1.0;
        } else {
            // Proportional control near target
            power = basePower + kP_shooter * error;
        }

        // Clamp power
        power = Math.max(0.0, Math.min(1.0, power));

        shooterMotor.setPower(power);
        shooterMotor2.setPower(power);
    }

    // --------------------------
    // Existing Claw Functions
    // --------------------------

    public void lift() {
        liftServo.setPosition(0.8);
    }

    public void unlift() {
        liftServo.setPosition(0.5);
    }

    public void timedLift(long currentTime, long startTime) {
        if (currentTime - startTime < 500) {
            lift();
        } else {
            unlift();
        }
    }

    public void Release() {
        blockServo.setPosition(0.5);
    }

    public void Close() {
        blockServo.setPosition(0.67);
    }

    public void run() {
        intakeMotor.setPower(-1.0);
        transferMotor.setPower(-1.0);
    }
    public void runIntake(){
        intakeMotor.setPower(-1.0);
    }

    public void stop() {
        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);
    }

    public void reverse() {
        intakeMotor.setPower(1.0);
        transferMotor.setPower(1.0);
    }
}
