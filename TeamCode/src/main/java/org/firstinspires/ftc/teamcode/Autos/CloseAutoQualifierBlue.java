
/*
package org.firstinspires.ftc.teamcode.Autos;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
//import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystem.Claw;
import org.firstinspires.ftc.teamcode.subsystem.SetTurretAngle;

@Autonomous(name = "CloseBlueAuto", group = "Autonomous")
@Configurable
public class CloseAutoQualifierBlue extends OpMode {

    //private TelemetryManager panelsTelemetry;
    public Follower follower;
    private int pathState;
    private Paths paths;
    private Claw claw;
    private Timer pathTimer;
    private SetTurretAngle turret;

    @Override
    public void init() {
       // panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        pathTimer = new Timer();
        follower = Constants.createFollower(hardwareMap);

        turret = new SetTurretAngle(hardwareMap, 3.5);

        // Starting pose reflected (x' = 144 - x)
        follower.setStartingPose(new Pose(
                21.16937086092715,
                121.68327814569537,
                Math.toRadians(36)
        ));

        paths = new Paths(follower);
        claw = new Claw(hardwareMap);

    }

    @Override
    public void loop() {
        follower.update();
        pathState = autonomousPathUpdate();

        // Optional: draw robot pose each loop
       // draw();


    }

    private double distanceToPose(Pose target) {
        Pose current = follower.getPose();
        double dx = current.getX() - target.getX();
        double dy = current.getY() - target.getY();
        return Math.hypot(dx, dy);
    }

    private class Paths {

        public PathChain line1;
        public PathChain Path2;
        public PathChain Path3;
        public PathChain Path4;
        public PathChain Path5;
        public PathChain Path6;
        public PathChain Path7;
        public PathChain Path8;

        public Paths(Follower follower) {

            line1 = follower.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(21.360, 121.683),
                            new Pose(48.000, 95.796)
                    ))
                    .setConstantHeadingInterpolation(Math.toRadians(36))
                    .build();

            Path2 = follower.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(48.000, 95.796),
                            new Pose(52.258, 81.440),
                            new Pose(17.164, 84.300)
                    ))
                    .setLinearHeadingInterpolation(Math.toRadians(36), Math.toRadians(0))
                    .build();

            Path3 = follower.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(17.164, 84.300),
                            new Pose(48.000, 96.000)
                    ))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            Path4 = follower.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(48.000, 96.000),
                            new Pose(54.165, 57.408),
                            new Pose(15.448, 63.702)
                    ))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            Path5 = follower.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(15.448, 63.702),
                            new Pose(48.000, 96.000)
                    ))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            Path6 = follower.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(48.000, 96.000),
                            new Pose(55.691, 24.602),
                            new Pose(11.824, 36.046)
                    ))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            Path7 = follower.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(11.824, 36.046),
                            new Pose(48.000, 96.000)
                    ))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            Path8 = follower.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(48.000, 96.000),
                            new Pose(21.742, 69.233)
                    ))
                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(90))
                    .build();
        }
    }

    public int cycle = 1;
    public Pose targetPose;

    public int autonomousPathUpdate() {
        turret.update(telemetry);

        switch (pathState) {

            case 0:
                claw.Shoot();
                turret.startFollowing();
                if (pathTimer.getElapsedTimeSeconds() > 0.5) {
                    claw.run();
                    follower.followPath(paths.line1, true);
                    pathTimer.resetTimer();
                    pathState = 1;
                }
                break;

            case 1:
                if (!follower.isBusy()) {
                    claw.Release();
                    if (pathTimer.getElapsedTimeSeconds() > 3) {
                        claw.stop();
                        claw.Close();
                        pathTimer.resetTimer();
                        pathState = 2;
                    }
                }
                break;

            case 2:
                if (!follower.isBusy()) {
                    if (cycle == 1) {
                        follower.followPath(paths.Path2, true);
                        targetPose = new Pose(17.164, 84.300);
                    } else if (cycle == 2) {
                        follower.followPath(paths.Path4, true);
                        targetPose = new Pose(15.448, 63.702);
                    } else if (cycle == 3) {
                        follower.followPath(paths.Path6, true);
                        targetPose = new Pose(11.82367549668874, 36.046192052980125);
                    }
                    pathState = 3;
                }
                break;

            case 3:
                if (distanceToPose(targetPose) < 20) {
                    claw.run();
                }
                if (!follower.isBusy()) {
                    claw.stop();
                    pathTimer.resetTimer();
                    pathState = 4;
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    if (pathTimer.getElapsedTimeSeconds() > 0.5) {
                        follower.followPath(
                                follower.pathBuilder()
                                        .addPath(new BezierLine(
                                                new Pose(follower.getPose().getX(), follower.getPose().getY()),
                                                new Pose(48.000, 96.000)
                                        ))
                                        .setConstantHeadingInterpolation(Math.toRadians(0))
                                        .build(),
                                true
                        );
                    }
                    targetPose = new Pose(48, 96, Math.PI);
                    claw.Shoot();
                    pathState = 5;
                }
                break;

            case 5:
                if (distanceToPose(targetPose) > 20 && distanceToPose(targetPose) < 10) {
                    claw.run();
                    pathTimer.resetTimer();
                    pathState = 6;
                }
                break;

            case 6:
                if (cycle < 3) {
                    cycle += 1;
                    pathState = 1;
                } else {
                    pathState = 7;
                }
                break;

            case 7:
                claw.stop();
                claw.Close();
                claw.StopShoot();
                turret.stopFollowing();
                pathState = 8;
                break;

            case 8:
                follower.followPath(paths.Path8, true);
                pathState = -1;
                break;
        }

        return pathState;
    }

    // -------------------------------
    // VISUALIZER + SAFETY HELPERS
    // -------------------------------

}*/