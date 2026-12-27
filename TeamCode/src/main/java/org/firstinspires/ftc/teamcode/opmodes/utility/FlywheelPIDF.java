package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import java.util.Arrays;
import java.util.List;

@TeleOp
public class FlywheelPIDF extends OpMode {
    public DcMotorEx flywheelMotor;

    public double highVelocity = 1500;

    public double lowVelocity = 900;
    private final List<Double> velocities = Arrays.asList(0.0, lowVelocity, highVelocity);
    private double targetVelocity = highVelocity;
    private double F = 0;
    private double P = 0;
    private final double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.00001};
    private int stepIndex = 1;

    private DcMotorEx initFlywheelMotor(String deviceName, PIDFCoefficients initialPIDFCoefficients) {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, deviceName);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, initialPIDFCoefficients);
        return flywheelMotor;
    }


    @Override
    public void init() {
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        flywheelMotor = initFlywheelMotor("motor", pidfCoefficients);
        telemetry.addLine("Init complete");
    }

    /**
     * Process gamepad inputs. The following inputs are supported:
     * y: toggle between the stopped, low, and high velocities used for testing
     * b: change the magnitude of the step size when incrementing/decrementing the P and F PIDF coefficients
     * dpad left: Reduce the PIDF's F value by the current step size
     * dpad right: Increase the PIDF's F value by the current step size
     * dpad down: Reduce the PIDF's P value by the current step size
     * dpad up: Increase the PIDF's P value by the current step size
     */
    private void processGamepadInputs() {
        if (gamepad1.yWasPressed()) {
            int nextVelocityIndex = (velocities.indexOf(targetVelocity) + 1) % velocities.size();
            targetVelocity = velocities.get(nextVelocityIndex);
        }

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        if (gamepad1.dpadDownWasPressed()) {
            P += stepSizes[stepIndex];
        }
        if (gamepad1.dpadUpWasPressed()) {
            P -= stepSizes[stepIndex];
        }
    }

    private void recordTelemetry(double currentVelocity) {
        double error = targetVelocity - currentVelocity;

        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Current Velocity", "%.2F", currentVelocity);
        telemetry.addData("Error", "%.2F", error);
        telemetry.addLine("---------------------------");
        telemetry.addData("Tuning P", "%.4F (D-PAD U/D)", P);
        telemetry.addData("Tuning F", "%.4F (D-PAD L/R)", F);
        telemetry.addData("Step Size", "%.4f, (B Button)", stepSizes[stepIndex]);
        telemetry.update();
    }

    @Override
    public void loop() {
        processGamepadInputs();

        // Update the PIDF coefficients based upon gamepad inputs
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        flywheelMotor.setVelocity(targetVelocity);

        double currentVelocity = flywheelMotor.getVelocity();
        recordTelemetry(currentVelocity);
    }
}
