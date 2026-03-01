package org.firstinspires.ftc.teamcode;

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

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.function.Supplier;


@TeleOp(name = "CombinedTeleOp")
public class TeleopWithPathing extends OpMode {
    private Follower follower;
    public static Pose startingPose;
    private boolean automatedDrive;
    private Supplier<PathChain> pathChain;
    private TelemetryManager telemetryM;

    // Slow mode
    private boolean slowMode = false;
    private double slowModeMultiplier = 0.5;

    // Extra motors (intake + transfer)
    private DcMotor intakeMotor, transferMotor;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose == null ? new Pose() : startingPose);
        follower.update();
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        // Example path: drive to (45, 98) with heading 45°
        pathChain = () -> follower.pathBuilder()
                .addPath(new Path(new BezierLine(follower::getPose, follower.getPose())))
                .setHeadingInterpolation(
                        HeadingInterpolator.linearFromPoint(follower::getHeading, Math.toRadians(180), 0.8))
                .build();

        // Initialize intake/transfer motors
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        follower.update();
        telemetryM.update();

        // Manual drive unless automated path is active
        if (!automatedDrive) {
            double y = -gamepad1.left_stick_y;
            double x = -gamepad1.left_stick_x;
            double rx = -gamepad1.right_stick_x;

            if (slowMode) {
                y *= slowModeMultiplier;
                x *= slowModeMultiplier;
                rx *= slowModeMultiplier;
            }

            follower.setTeleOpDrive(y, x, rx, true); // Robot-centric
        }

        // Automated path following
        if (gamepad1.a) {
            Pose HoldingPoint = new Pose(follower.getPose().getX(),follower.getPose().getY(),  Math.toRadians(180));
            follower.followPath(pathChain.get(),true);
            automatedDrive = true;
        }

        if (automatedDrive && (gamepad1.bWasPressed() || !follower.isBusy())) {
            follower.startTeleopDrive();
            automatedDrive = false;
        }

        // Toggle slow mode
        if (gamepad1.rightBumperWasPressed()) {
            slowMode = !slowMode;
        }

        // Adjust slow mode strength
        if (gamepad1.xWasPressed()) slowModeMultiplier += 0.25;
        if (gamepad1.yWasPressed()) slowModeMultiplier -= 0.25;

        // Intake/transfer control
        if (gamepad1.right_trigger > 0.5) {
            intakeMotor.setPower(  -1.0);
            transferMotor.setPower(-1.0);
        } else if (gamepad1.left_trigger > 0.5) {
            intakeMotor.setPower(0.0);
            transferMotor.setPower(0.0);
        }

        // Telemetry
        telemetryM.debug("position", follower.getPose());
        telemetryM.debug("velocity", follower.getVelocity());
        telemetryM.debug("automatedDrive", automatedDrive);
        telemetryM.debug("slowMode", slowMode);
        telemetryM.debug("slowMultiplier", slowModeMultiplier);
        telemetryM.debug("intakePower", intakeMotor.getPower());
        telemetryM.debug("transferPower", transferMotor.getPower());
    }
}
