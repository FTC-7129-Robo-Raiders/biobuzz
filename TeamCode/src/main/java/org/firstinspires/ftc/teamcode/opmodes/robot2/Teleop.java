package org.firstinspires.ftc.teamcode.opmodes.robot2;


import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.telemetry.TimeSeriesLogger;

import java.util.Map;

@TeleOp(name = "Robot 2 Teleop", group = "Robot 2")
public class Teleop extends LinearOpMode {
    private DcMotorEx launch1;
    private DcMotorEx launch2;
    @SuppressWarnings("FieldCanBeLocal")
    private final double startingFlywheelVelocity = 1440;
    private double desiredFlywheelVelocity;
    // Used to avoid incrementing/decrementing too quickly when multiple up/down keypresses
    // are read within a loop
    private final ElapsedTime timeSinceVelocityChange = new ElapsedTime();
    // Time-series logging objects
    private TimeSeriesLogger timeSeriesLogger;
    private final String[] telemetryFields = {
        "desiredFlywheelVelocity",
        "launch1Velocity",
        "launch2Velocity",
    };

    /**
     * Check if we're outside the debounce window for flywheel increment/decrement
     * operations. This method exists to avoid reading a single up/down button press
     * as multiple events; reading one button press multiple times causes too much
     * increase/decrease in velocity
     *
     * @return True if a flywheel change is allowed, false otherwise
     */
    private boolean flywheelChangeAllowed() {
        // There should be a 500 millisecond buffer between flywheel adjustments
        return timeSinceVelocityChange.milliseconds() > 500;
    }

    private void setFlywheelVelocity(double velocity) {
        desiredFlywheelVelocity = velocity;
        launch1.setVelocity(desiredFlywheelVelocity);
        launch2.setVelocity(desiredFlywheelVelocity);
        timeSinceVelocityChange.reset();
    }

    private void adjustFlywheelVelocity(double adjustmentAmount) {
        setFlywheelVelocity(desiredFlywheelVelocity + adjustmentAmount);
    }

    private void recordTelemetry() {
        telemetry.addData("desiredFlywheelVelocity", desiredFlywheelVelocity);
        double launch1Velocity = launch1.getVelocity();
        telemetry.addData("launch1Velocity", launch1Velocity);
        double launch2Velocity = launch2.getVelocity();
        telemetry.addData("launch2Velocity", launch2Velocity);
        telemetry.update();

        timeSeriesLogger.addTelemetryData(Map.of(
                "desiredFlywheelVelocity", desiredFlywheelVelocity,
                "launch1Velocity", launch1Velocity,
                "launch2Velocity", launch2Velocity
        ));
    }

    @Override
    public void runOpMode() throws InterruptedException {
        timeSeriesLogger = new TimeSeriesLogger("robot2_flywheel_log", telemetryFields);

        DcMotor frontLeftMotor = hardwareMap.dcMotor.get("frontLeftMotor"); //0
        DcMotor backLeftMotor = hardwareMap.dcMotor.get("backLeftMotor"); // 1
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor"); // 2
        DcMotor backRightMotor = hardwareMap.dcMotor.get("backRightMotor"); // 3
        launch1 = hardwareMap.get(DcMotorEx.class, "launch1"); //0
        launch2 = hardwareMap.get(DcMotorEx.class, "launch2"); //1
        DcMotor collect = hardwareMap.dcMotor.get("collect"); //2
        CRServo servo = hardwareMap.crservo.get("axonturret");

        // Reverse the left side motors. This may be wrong for your setup.
        // If your robot moves backwards when commanded to go forwards,
        // reverse the right side instead.


        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        launch1.setDirection(DcMotorSimple.Direction.REVERSE);
        launch2.setDirection(DcMotorSimple.Direction.FORWARD);
        collect.setDirection(DcMotorSimple.Direction.REVERSE);


        // Initialize the IMU; adjust the orientation parameters to match your robot
        IMU imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot controlHubOrientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT
        );
        IMU.Parameters parameters = new IMU.Parameters(controlHubOrientation);
        imu.initialize(parameters);

        waitForStart();

        if (isStopRequested()) return;

        timeSeriesLogger.resetRunTimer();

        while (opModeIsActive()) {
            // The Y stick value is reversed so negate it here


            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            if (gamepad1.y) {
                setFlywheelVelocity(startingFlywheelVelocity);
            } else if (gamepad1.b) {
                setFlywheelVelocity(0);
            } else if (gamepad1.dpad_up && flywheelChangeAllowed()) {
                adjustFlywheelVelocity(25);
            }  else if (gamepad1.dpad_down && flywheelChangeAllowed()) {
                adjustFlywheelVelocity(-25);
            }

            if (gamepad1.right_bumper) {
                collect.setPower(1);
            } else {
                collect.setPower(0);
            }

            if (gamepad1.x) {
                servo.setPower(1);
            } else if (gamepad1.a) {
                servo.setPower(-1);
            } else {
                servo.setPower(0);
            }

            // Use the 'options' button to reset the zero angle on the robot
            if (gamepad1.options) {
                imu.resetYaw();
            }

            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // Rotate the movement direction counter to the bot's rotation
            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

            // Counteract imperfect strafing; this provides a little more power
            // to our X axis during strafing due to the way mecanum wheels don't
            // perfectly transmit power evenly across the x/y planes
            rotX = rotX * 1.1;

            // Denominator is the largest motor power (absolute value) or 1
            // This ensures all the powers maintain the same ratio,
            // but only if at least one is out of the range [-1, 1]
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            double frontLeftPower = (rotY + rotX + rx) / denominator;
            double backLeftPower = (rotY - rotX + rx) / denominator;
            double frontRightPower = (rotY - rotX - rx) / denominator;
            double backRightPower = (rotY + rotX - rx) / denominator;

            frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backRightMotor   .setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

            // The speed magnifier allows throttling the robot so that
            // it doesn't move too fast for the human operator
            double speedMagnifier = 0.8;
            frontLeftMotor.setPower(frontLeftPower * speedMagnifier);
            backLeftMotor.setPower(backLeftPower * speedMagnifier);
            frontRightMotor.setPower(frontRightPower * speedMagnifier);
            backRightMotor.setPower(backRightPower * speedMagnifier);

            recordTelemetry();
        }

        timeSeriesLogger.close();
    }
}
