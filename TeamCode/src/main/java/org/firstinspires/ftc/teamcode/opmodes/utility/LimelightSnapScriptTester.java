/**
 * This is a utility OpMode for exploring integration of a Limelight
 * into our robots. It explores the use of a snap script to identify
 * April tag clusters and find the distance to the nearest relevant
 * cluster. At the beginning of this file, there are values to configure for:
 * 1. The team you are on. Use the "Red" team to find only Red clusters,
 * the "Blue" team for Blue clusters, and the "Any" team to find any cluster.
 * 2. The pitch of your Limelight expressed as degrees relative to the ground.
 * See a1 in this diagram: https://docs.limelightvision.io/docs/docs-limelight/tutorials/tutorial-estimating-distance
 */
package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.calculators.ServoAdjustmentCalculator;
import org.firstinspires.ftc.teamcode.telemetry.TelemetryHelpers;
import org.firstinspires.ftc.teamcode.types.Alliance;
import org.firstinspires.ftc.teamcode.types.HiveCell;
import org.firstinspires.ftc.teamcode.types.HiveCells;
import org.firstinspires.ftc.teamcode.types.apriltags.AprilTagClusterLimelightAdapter;
import org.firstinspires.ftc.teamcode.types.apriltags.AprilTagClusterMeasurements;
import org.firstinspires.ftc.teamcode.types.apriltags.AprilTagClusterPipelineOutcome;
import org.firstinspires.ftc.teamcode.types.apriltags.AprilTagClusterResult;
import org.firstinspires.ftc.teamcode.utilities.LimelightPipelineSwitcher;

import java.util.Arrays;
import java.util.Locale;

@TeleOp(name = "LimeLightSnapScriptTester", group = "Testing")
public class LimelightSnapScriptTester extends LinearOpMode {
    // Adjust these values for your alliance/robot configuration
    private final Alliance alliance = Alliance.Blue;
    @SuppressWarnings("FieldCanBeLocal")
    private final double limelightPitchInDegrees = 30;
    @SuppressWarnings("FieldCanBeLocal")
    private final int aprilTagClusterPipelineIndex = 3;

    private final Locale locale = Locale.US;
    private Limelight3A limelight;
    // Used to avoid sending telemetry when the frame didn't actually update from the Limelight
    private double latestFrameTimestamp;

    private void initializeSubsystems() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML); // Use HTML to allow coloring text
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetry.setMsTransmissionInterval(50);
        limelight.setPollRateHz(50);
    }

    private String getFormattedCellDetails(int clusterBaseId, HiveCell hiveCell) {
        if (hiveCell == null) {
            return Integer.toString(clusterBaseId);
        }
        String color = hiveCell.alliance == Alliance.Blue ? "#0041C2" : "#B22222";
        return String.format(locale, "<font color='%s'>%s (%d)</font>", color, hiveCell.name, clusterBaseId);
    }

    private void recordLimelightResultTelemetry(AprilTagClusterResult limelightResult) {
        if (limelightResult.outcome == AprilTagClusterPipelineOutcome.PipelineResultInvalid) {
            telemetry.addLine("No targets located");
            telemetry.addData("LLResult", limelightResult);
        } else if (limelightResult.outcome == AprilTagClusterPipelineOutcome.PythonResultInvalid) {
            telemetry.addLine("Python result is invalid");
            telemetry.addData("Python result", Arrays.toString(limelightResult.rawResult.getPythonOutput()));
            telemetry.addData("LLResult", limelightResult);
        } else {
            AprilTagClusterMeasurements measurements = limelightResult.measurements;
            HiveCell hiveCell = HiveCells.getHiveCellFromTagId(measurements.clusterBaseId);
            // Used for color-coding measures that have a desired threshold to be close to
            double threshold = 3.0;
            telemetry.addData("Limelight timestamp", limelightResult.rawResult.getTimestamp());
            telemetry.addData("Limelight pipeline index", limelightResult.rawResult.getPipelineIndex());
            telemetry.addData("Cluster", getFormattedCellDetails(measurements.clusterBaseId, hiveCell));
            telemetry.addData(
                    "Target bearing",
                    TelemetryHelpers.getThresholdComparedNumber(measurements.targetBearingInDegrees, threshold)
            );
            telemetry.addData("Range to target", measurements.rangeToTargetInInches);
            telemetry.addData("Target height", measurements.targetHeightInInches);
            telemetry.addData("Degree elevation to target", measurements.targetElevationInDegrees);
            telemetry.addData("Sticker pitch in degrees", measurements.stickerPitchInDegrees);
            // Temporary until servo is wired up
            String servoMovementDirection = ServoAdjustmentCalculator.getServoMovementDirection(
                    limelightResult.measurements.targetBearingInDegrees,
                    3.0,
                    true
            );
            telemetry.addData(
                    "Servo movement direction",
                    TelemetryHelpers.getTargetComparedString(servoMovementDirection, ServoAdjustmentCalculator.noAdjustment)
            );
        }
        telemetry.update();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeSubsystems();

        limelight.start();
        LimelightPipelineSwitcher.switchToPipelineWithRetry(limelight, aprilTagClusterPipelineIndex, telemetry);
        AprilTagClusterLimelightAdapter aprilTagClusterAdapter = new AprilTagClusterLimelightAdapter(limelight);
        aprilTagClusterAdapter.sendPipelineConfiguration(alliance, limelightPitchInDegrees, false);

        waitForStart();

        while (opModeIsActive()) {
            AprilTagClusterResult limelightResult = aprilTagClusterAdapter.getClusterResult();
            if (limelightResult.rawResult != null) {
                double currentFrameTimestamp = limelightResult.rawResult.getTimestamp();
                if (currentFrameTimestamp != latestFrameTimestamp) {
                    recordLimelightResultTelemetry(limelightResult);
                    latestFrameTimestamp = currentFrameTimestamp;

                    // TODO - use the results to to drive the servo towards the target.
                    //  This could be simple adjustment per loop or use a PID controller
                    //  for quicker adjustment. For now, just log out which direction the
                    //  camera should move
                }
            }
        }

        limelight.stop();
    }
}
