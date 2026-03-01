package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "AprilTag Tracker", group = "Vision")
public class AprilTagTracker extends LinearOpMode {

    private static final boolean USE_WEBCAM = true;

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    @Override
    public void runOpMode() {
        initAprilTag();

        telemetry.addLine("Waiting for start...");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            List<AprilTagDetection> detections = aprilTag.getDetections();

            if (detections.size() > 0) {
                for (AprilTagDetection tag : detections) {
                    if (tag.ftcPose != null) {
                        telemetry.addData("Tag ID", tag.id);
                        telemetry.addData("Distance (in)", "%.1f", tag.ftcPose.range);
                        telemetry.addData("X Angle (Bearing °)", "%.1f", tag.ftcPose.bearing);
                        telemetry.addData("Y Angle (Elevation °)", "%.1f", tag.ftcPose.elevation);
                        telemetry.addLine("-----------------------------");
                    }
                }
            } else {
                telemetry.addLine("No AprilTags detected.");
            }

            telemetry.update();
            sleep(10);
        }

        visionPortal.close();
    }

    private void initAprilTag() {
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();

        VisionPortal.Builder builder = new VisionPortal.Builder();

        if (USE_WEBCAM) {
            builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        builder.addProcessor(aprilTag);

        // ✅ Enable live preview and increase resolution for wider FOV
        builder.setCameraResolution(new android.util.Size(640, 480)); // Wider FOV
        builder.enableLiveView(true);

        visionPortal = builder.build();
    }
}