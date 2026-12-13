package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Avrit & Ritwik: Mecanum Auto Encoder", group = "Autonomous")
public class MecanumAutoRitwikIntegrated extends LinearOpMode {

    // Used when encoders are working and USE_ENCODERS_FOR_DRIVE is true
    private static final double STRAFE_TICKS_PER_INCH = 43.5;

    // Set to false while encoders on the robot are not working; set to true once encoders work
    private static final boolean USE_ENCODERS_FOR_DRIVE = false;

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

        if (USE_ENCODERS_FOR_DRIVE) {
            robot.stopAndResetEncoderMode();
        } else {
            setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.addData("Status", "Auto Initialized - Ready to Start");
        telemetry.addData("Encoder Drive", USE_ENCODERS_FOR_DRIVE);
        telemetry.addData("Outtake Found", robot.outtake != null);
        telemetry.addData("Windmill Found", robot.outtakeServo != null);
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // 1. Strafe left (tune durationSeconds on the floor while encoders are down)
            strafeLeft(18.0, 0.5, 1.25);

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

            // 5. Strafe right back toward start line
            strafeRight(18.0, 0.5, 1.25);
        }

        robot.stopAll();
    }

    /**
     * Strafes right (+inches) or left (-inches).
     * Uses timed RUN_WITHOUT_ENCODER when USE_ENCODERS_FOR_DRIVE is false,
     * or RUN_TO_POSITION when USE_ENCODERS_FOR_DRIVE is true.
     */
    public void strafeRight(double inches, double power, double durationOrTimeoutSeconds) {
        if (!opModeIsActive()) return;

        double dir = (inches >= 0) ? 1.0 : -1.0;
        double speed = Math.abs(power) * dir;

        if (!USE_ENCODERS_FOR_DRIVE) {
            setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            // Right strafe: (+, -, -, +) | Left strafe: (-, +, +, -)
            robot.frontLeft.setPower(speed);
            robot.frontRight.setPower(-speed);
            robot.backLeft.setPower(-speed);
            robot.backRight.setPower(speed);

            runtime.reset();
            while (opModeIsActive() && runtime.seconds() < durationOrTimeoutSeconds) {
                telemetry.addData("Mode", "Timed Strafe (No Encoders)");
                telemetry.addData("Inches Target", inches);
                telemetry.addData("Elapsed (s)", "%.2f / %.2f", runtime.seconds(), durationOrTimeoutSeconds);
                telemetry.update();
            }

            robot.stopMotors();
            return;
        }

        int ticks = (int) Math.round(inches * STRAFE_TICKS_PER_INCH);

        // Right strafe relative target positions: (+, -, -, +)
        robot.frontLeft.setTargetPosition(robot.frontLeft.getCurrentPosition() + ticks);
        robot.frontRight.setTargetPosition(robot.frontRight.getCurrentPosition() - ticks);
        robot.backLeft.setTargetPosition(robot.backLeft.getCurrentPosition() - ticks);
        robot.backRight.setTargetPosition(robot.backRight.getCurrentPosition() + ticks);

        setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);

        double absSpeed = Math.abs(power);
        robot.frontLeft.setPower(absSpeed);
        robot.frontRight.setPower(absSpeed);
        robot.backLeft.setPower(absSpeed);
        robot.backRight.setPower(absSpeed);

        runtime.reset();
        while (opModeIsActive() &&
                runtime.seconds() < durationOrTimeoutSeconds &&
                (robot.frontLeft.isBusy() || robot.frontRight.isBusy() ||
                        robot.backLeft.isBusy() || robot.backRight.isBusy())) {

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
     * Strafes left using the same function with negated inches.
     */
    public void strafeLeft(double inches, double power, double durationOrTimeoutSeconds) {
        strafeRight(-inches, power, durationOrTimeoutSeconds);
    }

    /**
     * Drives forward (+inches) or backward (-inches).
     * Uses timed RUN_WITHOUT_ENCODER when USE_ENCODERS_FOR_DRIVE is false,
     * or RUN_TO_POSITION when USE_ENCODERS_FOR_DRIVE is true.
     */
    public void driveInches(double inches, double power, double durationOrTimeoutSeconds) {
        if (!opModeIsActive()) return;

        double dir = (inches >= 0) ? 1.0 : -1.0;
        double speed = Math.abs(power) * dir;

        if (!USE_ENCODERS_FOR_DRIVE) {
            setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            // Forward: (+, +, +, +) | Reverse: (-, -, -, -)
            robot.frontLeft.setPower(speed);
            robot.frontRight.setPower(speed);
            robot.backLeft.setPower(speed);
            robot.backRight.setPower(speed);

            runtime.reset();
            while (opModeIsActive() && runtime.seconds() < durationOrTimeoutSeconds) {
                telemetry.addData("Mode", "Timed Drive (No Encoders)");
                telemetry.addData("Inches Target", inches);
                telemetry.addData("Elapsed (s)", "%.2f / %.2f", runtime.seconds(), durationOrTimeoutSeconds);
                telemetry.update();
            }

            robot.stopMotors();
            return;
        }

        int ticks = (int) Math.round(inches * Robot.TICKS_PER_INCH);

        // Forward/Reverse relative target positions: (+, +, +, +) or (-, -, -, -)
        robot.frontLeft.setTargetPosition(robot.frontLeft.getCurrentPosition() + ticks);
        robot.frontRight.setTargetPosition(robot.frontRight.getCurrentPosition() + ticks);
        robot.backLeft.setTargetPosition(robot.backLeft.getCurrentPosition() + ticks);
        robot.backRight.setTargetPosition(robot.backRight.getCurrentPosition() + ticks);

        setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);

        double absSpeed = Math.abs(power);
        robot.frontLeft.setPower(absSpeed);
        robot.frontRight.setPower(absSpeed);
        robot.backLeft.setPower(absSpeed);
        robot.backRight.setPower(absSpeed);

        runtime.reset();
        while (opModeIsActive() &&
                runtime.seconds() < durationOrTimeoutSeconds &&
                (robot.frontLeft.isBusy() || robot.frontRight.isBusy() ||
                        robot.backLeft.isBusy() || robot.backRight.isBusy())) {

            telemetry.addData("Driving Inches", inches);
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
     * Turns counter-clockwise (+degrees) or clockwise (-degrees).
     * Uses timed RUN_WITHOUT_ENCODER when USE_ENCODERS_FOR_DRIVE is false,
     * or RUN_TO_POSITION when USE_ENCODERS_FOR_DRIVE is true.
     */
    public void turnDegrees(double degrees, double power, double durationOrTimeoutSeconds) {
        if (!opModeIsActive()) return;

        double dir = (degrees >= 0) ? 1.0 : -1.0;
        double speed = Math.abs(power) * dir;

        if (!USE_ENCODERS_FOR_DRIVE) {
            setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            // Counter-Clockwise (+deg): (-, +, -, +) | Clockwise (-deg): (+, -, +, -)
            robot.frontLeft.setPower(-speed);
            robot.frontRight.setPower(speed);
            robot.backLeft.setPower(-speed);
            robot.backRight.setPower(speed);

            runtime.reset();
            while (opModeIsActive() && runtime.seconds() < durationOrTimeoutSeconds) {
                telemetry.addData("Mode", "Timed Turn (No Encoders)");
                telemetry.addData("Degrees Target", degrees);
                telemetry.addData("Elapsed (s)", "%.2f / %.2f", runtime.seconds(), durationOrTimeoutSeconds);
                telemetry.update();
            }

            robot.stopMotors();
            return;
        }

        double radians = Math.toRadians(Math.abs(degrees));
        double turnArcInches = (Robot.TRACK_WIDTH_INCHES / 2.0) * radians;
        int ticks = (int) Math.round(turnArcInches * Robot.TICKS_PER_INCH * Robot.TURN_MULTIPLIER);

        int tickOffset = ticks * (int) dir;

        // Counter-Clockwise (+deg) relative targets: (-, +, -, +)
        robot.frontLeft.setTargetPosition(robot.frontLeft.getCurrentPosition() - tickOffset);
        robot.frontRight.setTargetPosition(robot.frontRight.getCurrentPosition() + tickOffset);
        robot.backLeft.setTargetPosition(robot.backLeft.getCurrentPosition() - tickOffset);
        robot.backRight.setTargetPosition(robot.backRight.getCurrentPosition() + tickOffset);

        setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);

        double absSpeed = Math.abs(power);
        robot.frontLeft.setPower(absSpeed);
        robot.frontRight.setPower(absSpeed);
        robot.backLeft.setPower(absSpeed);
        robot.backRight.setPower(absSpeed);

        runtime.reset();
        while (opModeIsActive() &&
                runtime.seconds() < durationOrTimeoutSeconds &&
                (robot.frontLeft.isBusy() || robot.frontRight.isBusy() ||
                        robot.backLeft.isBusy() || robot.backRight.isBusy())) {

            telemetry.addData("Turning Degrees", degrees);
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

    private void setDriveMode(DcMotor.RunMode mode) {
        if (robot.frontLeft != null) robot.frontLeft.setMode(mode);
        if (robot.frontRight != null) robot.frontRight.setMode(mode);
        if (robot.backLeft != null) robot.backLeft.setMode(mode);
        if (robot.backRight != null) robot.backRight.setMode(mode);
    }
}