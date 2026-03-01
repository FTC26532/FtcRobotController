package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name="ResetPinpointHeading")
public class IMU_reset extends LinearOpMode {

    private GoBildaPinpointDriver pinpoint;

    @Override
    public void runOpMode() {
        // Initialize Pinpoint
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        // Wait for start
        waitForStart();

        // Reset heading to 0
        pinpoint.recalibrateIMU();
        pinpoint.resetPosAndIMU();

        // Show confirmation
        telemetry.addLine("Pinpoint heading reset to 0");
        telemetry.update();

        // Keep opmode alive until stop
        while (opModeIsActive()) {
            pinpoint.update();
            telemetry.addData("Heading", pinpoint.getHeading(AngleUnit.RADIANS));
            telemetry.update();
        }
    }
}
