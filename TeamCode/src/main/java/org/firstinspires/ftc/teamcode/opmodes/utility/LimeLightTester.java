package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.calculators.AprilTags;
import org.firstinspires.ftc.teamcode.types.HiveCell;

import java.util.List;
import java.util.stream.Collectors;

@TeleOp(name= "LimeLightTester", group = "Testing")
public class LimeLightTester extends LinearOpMode {
    private Limelight3A limelight;

    private void initializeSubsystems() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML); // Use HTML to allow coloring text
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
    }

    /**
     * Get a number represented as colored HTML. If the number is less than the threshold,
     * color it green. If it is above the threshold color it white
     */
    private String getThresholdComparedNumber(double value, double threshold) {
        // Green for success
        String color = Math.abs(value) < Math.abs(threshold) ? "#00A854" : "white";
        return "<font color='" + color + "'>" + value + "</font>";
    }

    private List<Integer> getFiducialMarkers(LLResult limelightResult) {
        return limelightResult.getFiducialResults().stream()
                .map(LLResultTypes.FiducialResult::getFiducialId)
                .collect(Collectors.toList());
    }

    private void recordLimelightResultTelemetry(LLResult limelightResult) {
        if (limelightResult == null) {
            telemetry.addLine("Limelight result is null");
        } else if (!limelightResult.isValid()) {
            telemetry.addLine("Limelight result is not valid");
        } else {
            Pose3D botPose = limelightResult.getBotpose();
            double threshold = 3.0;
            List<String> hiveCellNames = AprilTags.getVisibleCellNames(getFiducialMarkers(limelightResult));
            telemetry.addData("tx", getThresholdComparedNumber(limelightResult.getTx(), threshold));
            telemetry.addData("ty", getThresholdComparedNumber(limelightResult.getTy(), threshold));
            telemetry.addData("hiveCells", hiveCellNames);
            telemetry.addData("Bot pose", botPose.toString());
        }
        telemetry.update();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeSubsystems();

        waitForStart();

        limelight.start();
        while (opModeIsActive()) {
            LLResult limelightResult = limelight.getLatestResult();
            recordLimelightResultTelemetry(limelightResult);
        }
    }
}
