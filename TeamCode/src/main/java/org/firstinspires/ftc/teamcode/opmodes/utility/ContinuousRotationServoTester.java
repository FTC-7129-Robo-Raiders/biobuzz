package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

@TeleOp
public class ContinuousRotationServoTester extends LinearOpMode {
    private CRServo servo;

    /**
     * Initialize our subsystems; this should be called once at robot startup
     */
    private void initializeSubsystems() {
        servo = hardwareMap.get(CRServo.class, "servo");
    }

    /**
     * Process gamepad input for the servo subsystem. This method takes in gamepad input
     * and adjusts the servo subsystem accordingly. It also records desired
     * and actual servo telemetry for observability's sake
     * ===============
     * Controls:
     * b button: Stop the servo
     * a button: Start the servo
     */
    private void processGamepadInputForServo() {
        if (gamepad1.b) {
            servo.setPower(0.0);
        } else if (gamepad1.a) {
            servo.setPower(1.0);
        }
    }

    /**
     * Record telemetry for the servo so we can observe actual
     * and desired servo positions
     */
    private void recordServoTelemetry() {
        // Record telemetry for the current servo position and the desired position
        telemetry.addData("servoPower", servo.getPower());
        telemetry.update();
    }

    @Override
    public void runOpMode() {
        initializeSubsystems();

        waitForStart();

        while (opModeIsActive()) {
            processGamepadInputForServo();
            recordServoTelemetry();
        }
    }
}
