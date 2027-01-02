/**
 * This is a utility OpMode for exploring integration of a Limelight
 * into our robots. It explores the use of April tag pipelines and
 * Java code to find the center of the located April tag clusters
 * At the beginning of this file, there is a value to configure for the team you are on.
 * Use the "Red" team to find only Red clusters, the "Blue" team for Blue clusters, and
 * the "Any" team to find any cluster.

 * Note: This OpMode works best when the April tag pipeline on the limelight has 3d targeting
 * enabled
 */

package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.calculators.AprilTagClusterCenterEstimator;
import org.firstinspires.ftc.teamcode.calculators.ServoAdjustmentCalculator;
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
    private final double acceptableDegreesToClusterCenter = 3;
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

    private String getHivePrefixedTelemetry(String hiveCellName, String telemetryLabel) {
        return String.format("%s %s", hiveCellName, telemetryLabel);
    }

    private void addHiveCellTelemetry(HiveCellWithFiducialResults hiveCellWithFiducialResults, ClusterHorizontalOffsetEstimate clusterCenterEstimate) {
        String hiveCellName = hiveCellWithFiducialResults.hiveCell.name;
        telemetry.addData(
                getHivePrefixedTelemetry(hiveCellName, "tags"),
                Arrays.toString(hiveCellWithFiducialResults.getLocatedTagIds())
        );
        telemetry.addData(
                getHivePrefixedTelemetry(hiveCellName, "cluster center tags used"),
                clusterCenterEstimate.tagsUsed
        );
        telemetry.addData(
                getHivePrefixedTelemetry(hiveCellName, "cluster center degrees"),
                TelemetryHelpers.getThresholdComparedNumber(clusterCenterEstimate.degreesToCluster, acceptableDegreesToClusterCenter)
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
                            HiveCellWithFiducialResults.getAllHiveCellsWithFiducialResults(result, alliance);
                    for (HiveCellWithFiducialResults hiveCellsWithFiducialResult : hiveCellsWithFiducialResults) {
                        ClusterHorizontalOffsetEstimate clusterCenterEstimate = AprilTagClusterCenterEstimator.estimateCenter(hiveCellsWithFiducialResult);
                        addHiveCellTelemetry(hiveCellsWithFiducialResult, clusterCenterEstimate);

                        // TODO - use the results to to drive the servo towards the target.
                        //  This could be simple adjustment per loop or use a PID controller
                        //  for quicker adjustment. For now, just log out which direction the
                        //  camera should move
                        String servoMovementDirection = ServoAdjustmentCalculator.getServoMovementDirection(
                                clusterCenterEstimate.degreesToCluster,
                                acceptableDegreesToClusterCenter,
                                false
                        );
                        telemetry.addData(
                                getHivePrefixedTelemetry(hiveCellsWithFiducialResult.hiveCell.name, "servo movement direction"),
                                TelemetryHelpers.getTargetComparedString(servoMovementDirection, ServoAdjustmentCalculator.noAdjustment)
                        );
                    }
                    telemetry.update();
                }
            }
        }

        limelight.stop();
    }
}
