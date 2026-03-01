package org.firstinspires.ftc.teamcode.states;

import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystem.Claw;
import org.firstinspires.ftc.teamcode.subsystem.SetTurretAngle;
import org.firstinspires.ftc.teamcode.subsystem.SetTurretWithIMU;

@Autonomous(name = "BLUE FAR AUTO STATE", group = "Examples")
public class blueFarAuto extends OpMode {

    private Follower follower;
    @IgnoreConfigurable
    private Timer pathTimer, actionTimer, opmodeTimer;
    private SetTurretWithIMU turret;
    private Claw claw1;
    private Servo aimServo;

    private int pathState = 0;
    private final Pose startPose = new Pose(0, 0,0 );
    private final Pose scorePose = new Pose(5, -4, 0 );

    public static final Pose P1_A = new Pose(50, -4.75, 0);
    public static final Pose P1_B = new Pose(46, -3.5, 0);
    public static final Pose P2_A = new Pose(10, -24, 0);
    public static final Pose P2_B = new Pose(53, -24, 0);
    public static final Pose P3_A = new Pose(10, -42, 0);
    public static final Pose P3_B = new Pose(50, -42, 0);
    public static final Pose P3_C = new Pose(46, -37, 0);
    public static final Pose P3_D = new Pose(50, -33, 0);
    public static final Pose parkPose = new Pose(13, -5, Math.toRadians(0));

    private Path scorePreload;
    private PathChain grabPickup1, scorePickup1, grabPickup2, scorePickup2, grabPickup3, scorePickup3, park;

    public Pose targetPose;
    public int cycle = 1;

    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();
        aimServo = hardwareMap.get(Servo.class, "aimServo");

        turret = new SetTurretWithIMU(hardwareMap, 2.59375);
        turret.setTargetTag(20);
        follower = Constants.createFollower(hardwareMap);
        claw1 = new Claw(hardwareMap);


        follower.setStartingPose(startPose);
        buildPaths();
    }

    @Override
    public void init_loop() {
        follower.update();
    }

    @Override
    public void start() {
        turret.setPipeLine(6);
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    @Override
    public void loop() {
        claw1.setShooterRPM(turret.getDistance() * 0.010472 + 3550.36);

        turret.update(telemetry);
        follower.update();

        autonomousPathUpdate();
        claw1.updateShooterPID();

        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", Math.toDegrees(follower.getPose().getHeading()));
        //telemetry.addData("heading error", Math.toDegrees(follower.headingError()));

    }

    @Override
    public void stop() {
        claw1.stop();
        claw1.stopShooter();
    }

    private void buildPaths() {
        scorePreload = new Path(new BezierLine(startPose, scorePose));
        scorePreload.setConstantHeadingInterpolation(0);

        grabPickup1 = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, P1_A))
                .setConstantHeadingInterpolation(0)
                .addPath(new BezierLine(P1_A, P1_B))
                .setConstantHeadingInterpolation(0)
                .addPath(new BezierLine(P1_B, P1_A))
                .setConstantHeadingInterpolation(0)
                .build();

        grabPickup2 = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, P2_A))
                .setConstantHeadingInterpolation(0)
                .addPath(new BezierLine(P2_A, P2_B))
                .setConstantHeadingInterpolation(0)
                .build();
/*
        grabPickup3 = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, P3_A))
                .setConstantHeadingInterpolation(0)
                .addPath(new BezierLine(P3_A, P3_B))
                .setConstantHeadingInterpolation(0)
                .addPath(new BezierLine(P3_B, P3_C))
                .setConstantHeadingInterpolation(0)
                .addPath(new BezierLine(P3_C, P3_D))
                .setConstantHeadingInterpolation(0)
                .build();


 */
        grabPickup3 = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, parkPose))
                .setConstantHeadingInterpolation(0)
                .build();
        scorePickup1 = follower.pathBuilder()
                .addPath(new BezierLine(P1_A, scorePose))
                .setConstantHeadingInterpolation(0)
                .build();

        scorePickup2 = follower.pathBuilder()
                .addPath(new BezierLine(P2_B, scorePose))
                .setConstantHeadingInterpolation(0)
                .build();

        scorePickup3 = follower.pathBuilder()
                .addPath(new BezierLine(P3_D, scorePose))
                .setConstantHeadingInterpolation(0)
                .build();

        park = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, parkPose))
                .setConstantHeadingInterpolation(0)
                .build();

    }

    private void autonomousPathUpdate() {

        switch (pathState) {
            case 0:
                turret.startFollowing();
                claw1.runIntake();
                //turret.shiftTurret(-140);
                //claw1.setShooterRPM(4900);

                //aimServo.setPosition(0.33);;// spin up
                setPathState(105);



            case 105: // dedicated heading correction for preload
                //follower.turnTo(0); // actively rotate to 0°
                follower.update(); // ensure PID runs
                if (pathTimer.getElapsedTimeSeconds() > 4) {
                    claw1.lift();
                    claw1.Release();
                    setPathState(1);
                }
                break;

            case 1:
                if (pathTimer.getElapsedTimeSeconds() > 2) {
                    claw1.unlift();
                    claw1.run();

                    //          pathState = (cycle < 3) ? 2 : 7;
                }
                if (pathTimer.getElapsedTimeSeconds() > 3) {
                    claw1.lift();

                    //          pathState = (cycle < 3) ? 2 : 7;
                }
                if (pathTimer.getElapsedTimeSeconds() > 3.5) {
                    claw1.unlift();
                    claw1.stop();
                    claw1.Close();

                    pathTimer.resetTimer();
                    setPathState(2);

                    //          pathState = (cycle < 3) ? 2 : 7;
                }

                break;

            case 2:
                if (!follower.isBusy()) {
                    if (cycle == 1) {
                        follower.followPath(grabPickup1, true);
                        targetPose = P1_A;
                        follower.setMaxPower(0.7);
                    } else if (cycle == 2) {
                        follower.followPath(grabPickup2, true);
                        targetPose = P2_B;
                    } else if (cycle == 3) {
                        follower.followPath(grabPickup3, true);
                        targetPose = P3_B;
                        setPathState(-1);
                    }
                    pathState = 3;
                }
                break;

            case 3:
                if (distanceToPose(targetPose) < 15) {
                    claw1.run();
                    setPathState(4);
                }



                break;

            case 4:
                if (!follower.isBusy()) {
                    targetPose = scorePose;
                    // claw1.setShooterRPM(3000);
                    if (pathTimer.getElapsedTimeSeconds() > 0.5) {
                        follower.setMaxPower(1);
                        claw1.stop();
                        if (cycle == 1) follower.followPath(scorePickup1, true);
                        else if (cycle == 2) follower.followPath(scorePickup2, true);
                        else if (cycle == 3) follower.followPath(scorePickup3, true);
                        claw1.runIntake();
                        pathTimer.resetTimer();
                        setPathState(106); // go to heading correction for cycle
                    }
                }
                break;

            case 106: // dedicated heading correction for cycles
                if (pathTimer.getElapsedTimeSeconds() > 2) {

                    follower.update();
                    setPathState(6);
                }

                break;

            case 6:
                if(!follower.isBusy()) {
                    cycle++;
                    setPathState(107); // loop back to grab next cycle or park

                }
                break;

            case 107: // dedicated heading correction for preload
                //follower.turnTo(0); // actively rotate to 0°
                follower.update(); // ensure PID runs
                if(pathTimer.getElapsedTimeSeconds()>1) {
                    claw1.lift();
                    claw1.Release();
                    setPathState(1);
                }

                break;
/*
            case 7:
                follower.followPath(park, true);
                pathState = 8;
                break;

            case 8:
                claw1.stop();
                claw1.Close();
                claw1.stopShooter();

                pathState = 10;
                break;

            case 10:
                if (!follower.isBusy()) pathState = -1;
                break;
                */
        }
    }

    private double distanceToPose(Pose target) {
        Pose current = follower.getPose();
        double dx = current.getX() - target.getX();
        double dy = current.getY() - target.getY();
        return Math.hypot(dx, dy);
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }
}
