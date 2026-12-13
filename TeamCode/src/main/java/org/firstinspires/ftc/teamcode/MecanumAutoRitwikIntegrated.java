package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Avrit & Ritwik: Mecanum Auto Encoder", group = "Autonomous")
public class MecanumAutoRitwikIntegrated extends LinearOpMode {

    // From Ritwik's encoder calibration (or use Robot.TICKS_PER_INCH * Robot.LATERAL_MULTIPLIER)
    private static final double STRAFE_TICKS_PER_INCH = 43.5;

    private Robot robot;
    private final ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);

        // Verify required drivetrain motors exist before running
        if (robot.frontLeft == null || robot.frontRight == null ||
                robot.backLeft == null || robot.backRight == null) {
            telemetry.addData("ERROR", "One or more drive motors not found in hardwareMap!");
            telemetry.addData("Motors", "FL:%s FR:%s BL:%s BR:%s",
                    robot.frontLeft != null, robot.frontRight != null,
                    robot.backLeft != null, robot.backRight != null);
            telemetry.update();
            waitForStart();
            return;
        }

        robot.stopAndResetEncoderMode();

        telemetry.addData("Status", "Auto Initialized - Ready to Start");
        telemetry.addData("Outtake Found", robot.outtake != null);
        telemetry.addData("Windmill Found", robot.outtakeServo != null);
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // 1. Strafe left 18 inches
            strafeLeft(18.0, 0.5, 2.0);

            // 2. Start outtake flywheel and wait 1.5s to spin up
            robot.setOuttakePower(1.0);
            sleep(1500);

            // 3. Feed 4 balls using the windmill feeder servo
            for (int i = 0; i < 4 && opModeIsActive(); i++) {
                telemetry.addData("Feeding Ball", "%d of 4", i + 1);
                telemetry.update();

                robot.setFeederPower(-1.0);
                sleep(2000);
                robot.setFeederPower(0.0);
                sleep(1000);
            }

            // 4. Stop outtake
            robot.stopOuttake();

            // 5. Strafe right 18 inches back to start line
            strafeRight(18.0, 0.5, 2.0);
        }

        robot.stopAll();
    }

    /**
     * Strafes right (+inches) or left (-inches) using RUN_TO_POSITION encoder targets.
     */
    public void strafeRight(double inches, double power, double timeoutSeconds) {
        if (!opModeIsActive()) return;

        int ticks = (int) Math.round(inches * STRAFE_TICKS_PER_INCH);

        // Set relative target positions for mecanum right strafe: (+, -, -, +)
        robot.frontLeft.setTargetPosition(robot.frontLeft.getCurrentPosition() + ticks);
        robot.frontRight.setTargetPosition(robot.frontRight.getCurrentPosition() - ticks);
        robot.backLeft.setTargetPosition(robot.backLeft.getCurrentPosition() - ticks);
        robot.backRight.setTargetPosition(robot.backRight.getCurrentPosition() + ticks);

        setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);

        double speed = Math.abs(power);
        robot.frontLeft.setPower(speed);
        robot.frontRight.setPower(speed);
        robot.backLeft.setPower(speed);
        robot.backRight.setPower(speed);

        runtime.reset();

        while (opModeIsActive() &&
                (robot.frontLeft.isBusy() || robot.frontRight.isBusy() ||
                        robot.backLeft.isBusy() || robot.backRight.isBusy()) &&
                runtime.seconds() < timeoutSeconds) {

            telemetry.addData("Strafing Inches", inches);
            telemetry.addData("Target Ticks", ticks);
            telemetry.addData("Positions", "FL:%d FR:%d BL:%d BR:%d",
                    robot.frontLeft.getCurrentPosition(),
                    robot.frontRight.getCurrentPosition(),
                    robot.backLeft.getCurrentPosition(),
                    robot.backRight.getCurrentPosition());
            telemetry.update();
        }

        robot.stopMotors();
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /**
     * Strafes left using the same encoder function with negated inches.
     */
    public void strafeLeft(double inches, double power, double timeoutSeconds) {
        strafeRight(-inches, power, timeoutSeconds);
    }

    /**
     * Drives straight forward (+inches) or backward (-inches) using RUN_TO_POSITION.
     */
    public void driveInches(double inches, double power, double timeoutSeconds) {
        if (!opModeIsActive()) return;

        int ticks = (int) Math.round(inches * Robot.TICKS_PER_INCH);

        robot.frontLeft.setTargetPosition(robot.frontLeft.getCurrentPosition() + ticks);
        robot.frontRight.setTargetPosition(robot.frontRight.getCurrentPosition() + ticks);
        robot.backLeft.setTargetPosition(robot.backLeft.getCurrentPosition() + ticks);
        robot.backRight.setTargetPosition(robot.backRight.getCurrentPosition() + ticks);

        setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);

        double speed = Math.abs(power);
        robot.frontLeft.setPower(speed);
        robot.frontRight.setPower(speed);
        robot.backLeft.setPower(speed);
        robot.backRight.setPower(speed);

        runtime.reset();

        while (opModeIsActive() &&
                (robot.frontLeft.isBusy() || robot.frontRight.isBusy() ||
                        robot.backLeft.isBusy() || robot.backRight.isBusy()) &&
                runtime.seconds() < timeoutSeconds) {

            telemetry.addData("Driving Inches", inches);
            telemetry.addData("Positions", "FL:%d FR:%d BL:%d BR:%d",
                    robot.frontLeft.getCurrentPosition(),
                    robot.frontRight.getCurrentPosition(),
                    robot.backLeft.getCurrentPosition(),
                    robot.backRight.getCurrentPosition());
            telemetry.update();
        }

        robot.stopMotors();
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void setDriveMode(DcMotor.RunMode mode) {
        if (robot.frontLeft != null) robot.frontLeft.setMode(mode);
        if (robot.frontRight != null) robot.frontRight.setMode(mode);
        if (robot.backLeft != null) robot.backLeft.setMode(mode);
        if (robot.backRight != null) robot.backRight.setMode(mode);
    }
}