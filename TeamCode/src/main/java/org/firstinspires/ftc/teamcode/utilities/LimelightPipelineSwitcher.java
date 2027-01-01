package org.firstinspires.ftc.teamcode.utilities;

import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;
import java.util.function.Function;

public class LimelightPipelineSwitcher {
    private static final Locale locale = Locale.US;

    public static boolean switchToPipeline(Limelight3A limelight, int pipelineIndex, Telemetry telemetry) {
        if (!limelight.isConnected()) {
            telemetry.addLine("Limelight not connected yet; cannot switch pipelines");
            telemetry.update();
            return false;
        }
        if (limelight.getStatus().getPipelineIndex() == pipelineIndex) {
            telemetry.addLine(String.format(locale, "Already on pipeline %d; no need to switch", pipelineIndex));
            telemetry.update();
            return true;
        }

        boolean switchedPipelines = limelight.pipelineSwitch(pipelineIndex);
        if (switchedPipelines) {
            telemetry.addLine(String.format(locale, "Switched to pipeline %d", pipelineIndex));
        }
        else {
            int currentPipelineIndex = limelight.getStatus().getPipelineIndex();
            telemetry.addLine(String.format(locale, "Failed to switch pipelines. Current pipeline index: %d", currentPipelineIndex));
        }
        telemetry.update();
        return switchedPipelines;
    }

    /**
     * The Limelight sometimes rejects pipeline switch calls; during those rejections,
     * attempt to switch with retry
     * @param limelight The limelight device
     * @param pipelineIndex The index of the pipeline you wish to use
     * @param telemetry OpMode telemetry used for logging success/failure
     * @return The result of switching pipelines
     */
    public static boolean switchToPipelineWithRetry(Limelight3A limelight, int pipelineIndex, Telemetry telemetry) {
        try {
            return RetryUtility.retry(
                    10,
                    500,
                    () -> switchToPipeline(limelight, pipelineIndex, telemetry),
                    Function.identity()
            );
        } catch (Exception ex) {
            throw new RuntimeException(
                    String.format(locale , "Failed to switch to pipeline %d", pipelineIndex),
                    ex
            );
        }
    }
}
