package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.calculators.AprilTagClusterCenterEstimator;
import org.firstinspires.ftc.teamcode.telemetry.TelemetryHelpers;
import org.firstinspires.ftc.teamcode.types.Alliance;
import org.firstinspires.ftc.teamcode.types.ClusterHorizontalOffsetEstimate;
import org.firstinspires.ftc.teamcode.types.HiveCellWithFiducialResults;
import org.firstinspires.ftc.teamcode.utilities.LimelightPipelineSwitcher;

import java.util.Arrays;

@TeleOp(name = "LimeLightAprilTagTester", group = "Testing")
public class LimelightAprilTagPipelineTester extends LinearOpMode {
    // Switch alliance to test different filters; this OpMode assumes
    // blue is pipeline 0 and red is pipeline 1
    @SuppressWarnings("FieldCanBeLocal")
    private final Alliance alliance = Alliance.Blue;
    private Limelight3A limelight;
    private int invalidResultCounter = 0;

    private int getPipelineIndex() {
        return this.alliance == Alliance.Red ? 1 : 0;
    }

    private void initLimelight() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
        LimelightPipelineSwitcher.switchToPipelineWithRetry(limelight, getPipelineIndex(), telemetry);
    }

    private void addHiveCellTelemetry(HiveCellWithFiducialResults hiveCellWithFiducialResults, ClusterHorizontalOffsetEstimate clusterCenterEstimate) {
        telemetry.addData(
                String.format("%s: located tags", hiveCellWithFiducialResults.hiveCell.name),
                Arrays.toString(hiveCellWithFiducialResults.getLocatedTagIds())
        );
        telemetry.addData(
                String.format("%s: cluster center tags used", hiveCellWithFiducialResults.hiveCell.name),
                clusterCenterEstimate.tagsUsed
        );
        telemetry.addData(
                String.format("%s: cluster center degrees", hiveCellWithFiducialResults.hiveCell.name),
                TelemetryHelpers.getThresholdComparedNumber(clusterCenterEstimate.txClusterDeg, 3)
        );
    }


    @Override
    public void runOpMode() throws InterruptedException {
        // HTML formatting allows colored output
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        initLimelight();

        waitForStart();

        while (opModeIsActive()) {
            LLResult result = limelight.getLatestResult();
            if (result != null) {
                if (!result.isValid()) {
                    invalidResultCounter++;
                    if (invalidResultCounter % 500 == 0) {
                        telemetry.addLine("500 consecutive loops without a valid LL result");
                        telemetry.update();
                    }
                } else {
                    HiveCellWithFiducialResults[] hiveCellsWithFiducialResults =
                            HiveCellWithFiducialResults.getAllHiveCellsWithFiducialResults(result);
                    for (HiveCellWithFiducialResults hiveCellsWithFiducialResult : hiveCellsWithFiducialResults) {
                        ClusterHorizontalOffsetEstimate clusterCenterEstimate = AprilTagClusterCenterEstimator.estimateCenter(hiveCellsWithFiducialResult);
                        addHiveCellTelemetry(hiveCellsWithFiducialResult, clusterCenterEstimate);

                        // TODO - use the results to to drive the servo towards the target.
                        //  This could be simple adjustment per loop or use a PID controller
                        //  for quicker adjustment
                    }
                    telemetry.update();
                }
            }
        }

        limelight.stop();
    }
}
