import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name="MecanumIndividualReverse")
public class testDriveCode extends LinearOpMode {

    DcMotor frontLeftMotor, frontRightMotor, backLeftMotor, backRightMotor;

    // Toggle states
    boolean flRev = false;
    boolean frRev = false;
    boolean blRev = false;
    boolean brRev = false;

    @Override
    public void runOpMode() {

        frontLeftMotor  = hardwareMap.get(DcMotor.class, "frontLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotor.class, "frontRightMotor");
        backLeftMotor   = hardwareMap.get(DcMotor.class, "backLeftMotor");
        backRightMotor  = hardwareMap.get(DcMotor.class, "backRightMotor");
        waitForStart();

        while (opModeIsActive()) {

            // -------------------------------
            // BUTTON TOGGLES
            // -------------------------------

            if (gamepad1.a) {     // toggle front-left
                flRev = !flRev;
                sleep(200);
            }

            if (gamepad1.b) {     // toggle front-right
                frRev = !frRev;
                sleep(200);
            }

            if (gamepad1.x) {     // toggle back-left
                blRev = !blRev;
                sleep(200);
            }

            if (gamepad1.y) {     // toggle back-right
                brRev = !brRev;
                sleep(200);
            }

            // -------------------------------
            // APPLY DIRECTIONS
            // -------------------------------

            frontLeftMotor.setDirection(flRev ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            frontRightMotor.setDirection(frRev ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            backLeftMotor.setDirection(blRev ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            backRightMotor.setDirection(brRev ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

            // -------------------------------
            // MECANUM DRIVE
            // -------------------------------
            double y  = -gamepad1.left_stick_y;   // forward/back
            double x  = gamepad1.left_stick_x;    // strafe
            double rx = gamepad1.right_stick_x;   // rotate

            double fl = y - x + rx;
            double bl = -y - x - rx;
            double fr = y - x - rx;
            double br = y + x - rx;

            frontLeftMotor.setPower(fl);
            backLeftMotor.setPower(bl);
            frontRightMotor.setPower(fr);
            backRightMotor.setPower(br);

            // -------------------------------
            // TELEMETRY
            // -------------------------------
            telemetry.addData("FL reversed", flRev);
            telemetry.addData("FR reversed", frRev);
            telemetry.addData("BL reversed", blRev);
            telemetry.addData("BR reversed", brRev);

            telemetry.update();
        }
    }
}
