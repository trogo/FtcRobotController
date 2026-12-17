package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Test: Encoder Check (Studio)", group = "Test")
public class EncoderCheckTeleOp extends LinearOpMode {

    private Robot robot;

    @Override
    public void runOpMode() {
        // Uses your existing Robot.java hardware mappings (frontleft, frontright, backleft, backright)
        robot = new Robot(hardwareMap);

        // Reset all encoder counts to 0 on INIT
        robot.stopAndResetEncoderMode();

        // Switch to RUN_WITHOUT_ENCODER so wheels spin freely by hand without PID resistance
        setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addData("Status", "Initialized - Ticks Reset to 0");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Optional: slowly drive with left stick Y to verify encoders under motor power
            double drivePower = -gamepad1.left_stick_y * 0.3;
            robot.driveMecanum(drivePower, 0.0, 0.0);

            // Read and print live encoder ticks for each motor
            int flTicks = (robot.frontLeft  != null) ? robot.frontLeft.getCurrentPosition()  : -999999;
            int frTicks = (robot.frontRight != null) ? robot.frontRight.getCurrentPosition() : -999999;
            int blTicks = (robot.backLeft   != null) ? robot.backLeft.getCurrentPosition()   : -999999;
            int brTicks = (robot.backRight  != null) ? robot.backRight.getCurrentPosition()  : -999999;

            telemetry.addData("Front Left  (frontleft)",  flTicks);
            telemetry.addData("Front Right (frontright)", frTicks);
            telemetry.addData("Back Left   (backleft)",   blTicks);
            telemetry.addData("Back Right  (backright)",  brTicks);
            telemetry.addData("Est. Inches (FL)", "%.2f in", flTicks / Robot.TICKS_PER_INCH);
            telemetry.update();
        }

        robot.stopMotors();
    }

    private void setDriveMode(DcMotor.RunMode mode) {
        if (robot.frontLeft  != null) robot.frontLeft.setMode(mode);
        if (robot.frontRight != null) robot.frontRight.setMode(mode);
        if (robot.backLeft   != null) robot.backLeft.setMode(mode);
        if (robot.backRight  != null) robot.backRight.setMode(mode);
    }
}