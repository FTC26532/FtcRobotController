package org.firstinspires.ftc.teamcode.states;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystem.Claw;
import org.firstinspires.ftc.teamcode.subsystem.SetTurretAngle;
import org.firstinspires.ftc.teamcode.subsystem.SetTurretWithIMU;

import java.util.function.Supplier;

@TeleOp(name = "findRegression ")
public class regresion extends OpMode {
    double shooterSpeed = 0;

    DcMotorSimple frontLeftMotor, frontRightMotor, backLeftMotor, backRightMotor;
    DcMotor intakeMotor, transferMotor;

    Servo rotateServo, blockServo, aimServo;

    double turretTargetAngle = 0;

    private Claw claw;

    private Follower follower;
    private boolean automatedDrive;
    double aimPosition = 0.5;
    private Supplier<PathChain> pathChain, farPathChain;
    private TelemetryManager telemetryM;
    double slowModeMultiplier;
    private SetTurretWithIMU turret; // REPLACED TURRET

    // ------------------------- Lifter -------------------------
    private long liftStart = 0;
    boolean intake = false;
    private boolean lifting = false;

    // ------------------------- Heading Lock -------------------------
    private boolean headingLocked = false;
    private double lockedHeading = 0; // radians

    @Override
    public void init() {
        claw = new Claw(hardwareMap);
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(0,0, Math.toRadians(0)));

        follower.update();
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        // Initialize turret (NEW)
        turret = new SetTurretWithIMU(hardwareMap, 2.59375);
        turret.setTargetTag(24);

        pathChain = () -> follower.pathBuilder() // Lazy Curve Generation
                .addPath(new Path(new BezierLine(follower::getPose, new Pose(-22, -45))))
                .setHeadingInterpolation(HeadingInterpolator.linearFromPoint(follower::getHeading, Math.toRadians(0), 0.8))
                .build();
        farPathChain = () -> follower.pathBuilder() // Lazy Curve Generation
                .addPath(new Path(new BezierLine(follower::getPose, new Pose(-45, 0))))
                .setHeadingInterpolation(HeadingInterpolator.linearFromPoint(follower::getHeading, Math.toRadians(0), 0.8))
                .build();


        frontLeftMotor = hardwareMap.get(DcMotorSimple.class, "frontLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotorSimple.class, "frontRightMotor");
        backLeftMotor = hardwareMap.get(DcMotorSimple.class, "backLeftMotor");
        backRightMotor = hardwareMap.get(DcMotorSimple.class, "backRightMotor");

        rotateServo = hardwareMap.get(Servo.class, "rotateServo");
        blockServo = hardwareMap.get(Servo.class, "blockServo");
        aimServo = hardwareMap.get(Servo.class, "aimServo");

        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");

        frontLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD) ;
        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD) ;
        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);



        intakeMotor.setDirection(DcMotor.Direction.REVERSE);

        slowModeMultiplier = 1;
    }

    @Override
    public void loop() {
        follower.update();

        // --------------------------
        // MECANUM DRIVE
        double y  = -gamepad1.left_stick_y;   // forward/back
        double x  = gamepad1.left_stick_x;    // strafe
        double rx = gamepad1.right_stick_x;   // rotate

        double fl = -y - x - rx;
        double bl = y - x + rx;
        double fr = y - x - rx;
        double br = y + x - rx;


        frontLeftMotor.setPower(-fl);
        backLeftMotor.setPower(bl);
        frontRightMotor.setPower(fr);
        backRightMotor.setPower(br);


        // --------------------------
        // INTAKE / TRANSFER
        if (gamepad1.right_trigger > 0.5) {
            if (!intake) {
                blockServo.setPosition(0.68);
                claw.run();
                //           slowModeMultiplier = 0.5;
            }
            else {
                claw.stop();
            }
        } else if (gamepad1.left_trigger > 0.5) {
            claw.stop();
            //           slowModeMultiplier = 1;
        } else if (gamepad2.left_bumper) {
            //claw.reverse();
            //           slowModeMultiplier = 1;
        }

        // --------------------------
        // SHOOTER CONTROL (buttons)vvvvvgv
        if(gamepad1.a){
            //turret.resetZero();
            //follower.followPath(farPathChain.get());
            //automatedDrive = true;
            // turret preset for X
            claw.setShooterRPM(0);
            turret.stopFollowing();
        }
        if(gamepad1.b) {
            claw.setShooterRPM(5000);
            turret.startFollowing();
            aimServo.setPosition(0.4);
            //follower.followPath(farPathChain.get());
            automatedDrive = true;
            // automatedDrive = true;
        };   // turret preset for B
     /*   if(gamepad1.x){
            claw.setShooterRPM(4000);
            turret.startFollowing();
            aimServo.setPosition(0.4);
            //follower.followPath(farPathChain.get());
            automatedDrive = false;
            // turret preset for X
        }
*/
        if(gamepad1.y) {
            claw.setShooterRPM(4000);
            turret.startFollowing();
            aimServo.setPosition(0.4);
            //follower.followPath(farPathChain.get());
            automatedDrive = false;
        }

        // Other claw presets



        // --------------------------
        // LIFTER

        if (gamepad1.dpad_up && !lifting) {
            lifting = true;
            liftStart = System.currentTimeMillis();
            claw.lift();
        }

        if (lifting) {
            if (System.currentTimeMillis() - liftStart > 500) {
                claw.unlift();
                lifting = false;
            }
        }

        // --------------------------
        // PATH FOLLOWING
        if (automatedDrive && (gamepad1.left_trigger > 0.5 || !follower.isBusy())) {
            follower.startTeleopDrive();
            automatedDrive = false;
        }

        // --------------------------
        // SPEED CHANGE
 /*       if (gamepad1.dpad_up) slowModeMultiplier = 1;
        if (gamepad1.dpad_down) {
            slowModeMultiplier -= 0.25;
            if (slowModeMultiplier < 0.25) slowModeMultiplier = 0.25;
        } */
        if(gamepad2.left_trigger > 0.5){
            claw.stopShooter();
            blockServo.setPosition(0.68);
        }

        // --------------------------
        // BLOCK SERVO cddd
        if (gamepad2.b || gamepad1.left_bumper) {
            blockServo.setPosition(0.68);
        } else if (gamepad2.a || gamepad1.right_bumper) {
            blockServo.setPosition(0.5);
            claw.run();
        }

        if (gamepad2.left_trigger > 0.5 || gamepad1.left_bumper) {
            blockServo.setPosition(0.68);

            turret.stopFollowing();

        }
        // In your TeleOp loop:

// Shift turret using D-pad
        if (gamepad1.dpad_right) {
            turret.shiftTurret(6);   // shift 5° right
        } else if (gamepad1.dpad_left) {
            turret.shiftTurret(-6);  // shift 5° left
        }

// Update turret every loop
        turret.update(telemetry);



        // --------------------------
        // UPDATE TURRET PID
        turret.update(telemetry);

        // --------------------------
        // TELEMETRY
        claw.updateShooterPID();
        telemetry.addData("poseX", follower.getPose());
        telemetry.addData("Shooter RPM", claw.getRPM());
        telemetry.addData("Turret Angle", 1);
        telemetry.addData("Heading Locked", headingLocked);
        telemetry.addData("Locked Heading (deg)", Math.toDegrees(lockedHeading));
        telemetry.addData("Aim Position", aimPosition);
        telemetry.addData("shooterSpeedCurrent", claw.getRPM());
        telemetry.update();
    }
}
