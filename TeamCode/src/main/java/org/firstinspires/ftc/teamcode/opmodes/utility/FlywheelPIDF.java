package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;



@TeleOp

public class FlywheelPIDF extends OpMode {

    public DcMotorEx flywheelMotor;

    public DcMotorEx collect;

    public double highVelocity = 1500;

    public double lowVelocity = 900;

    double curTargetVelocity = highVelocity;

    double F = 0;

    double P = 0;

    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.00001};

    int stepIndex = 1;



    @Override
    public void init() {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "motor");
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "collect");
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        telemetry.addLine("Init complete");
    }
//7:35
    @Override
    public void loop() {
        //get all our gamepad commands
        // set target velocity
        // update telemetry

        if(gamepad1.right_bumper) {
            collect.setPower(-1);
        } else {
            collect.setPower(0);
        }

        if(gamepad1.yWasPressed()) {
            if (curTargetVelocity == highVelocity) {
                curTargetVelocity = lowVelocity;
            } else { curTargetVelocity = highVelocity; }
        }

        if(gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if(gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }
        if(gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        if(gamepad1.dpadDownWasPressed()) {
            P += stepSizes[stepIndex];
        }
        if(gamepad1.dpadUpWasPressed()) {
            P -= stepSizes[stepIndex];
        }
        //set new PIDF coefficients
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        //set velocity
        flywheelMotor.setVelocity(curTargetVelocity);

        double curVelocity = flywheelMotor.getVelocity();
        double error = curTargetVelocity - curVelocity;

        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("Current Velocity", "%.2f", curVelocity);
        telemetry.addData("Tuning P", "%.4f (D-PAD U/D)", P);
        telemetry.addData("Tuning F", "%.4f (D-PAD L/R)", F);
        telemetry.addData("Step Size", "%.4f, (B Button)", stepSizes[stepIndex]);

}

}
