package org.firstinspires.ftc.teamcode.calculators;

import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.types.ClusterHorizontalOffsetEstimate;
import org.firstinspires.ftc.teamcode.types.HiveCellWithFiducialResults;

import java.util.Optional;

/**
 * This calculator is used to take Limelight results and information about the hive
 * to estimate the center of a given April tag cluster
 */
public class AprilTagClusterCenterEstimator {
    private static double metersToInches(double meters) {
        return meters * 39.3700787;
    }

    public static ClusterHorizontalOffsetEstimate estimateCenter(HiveCellWithFiducialResults hiveCellWithFiducialResults) {
        double weightedCenterX = 0.0;
        double weightedDepthZ = 0.0;
        double totalWeight = 0.0;
        int tagsUsed = 0;

        for (FiducialResult tag : hiveCellWithFiducialResults.fiducialResults) {
            int id = tag.getFiducialId();
            double offsetIn = hiveCellWithFiducialResults.hiveCell.getOffsetInInchesFromClusterCenterForTag(id);

            Pose3D camPose = tag.getTargetPoseCameraSpace();
            double zIn;
            double xIn;
            double effectiveOffsetIn = offsetIn;

            if (camPose != null && camPose.getPosition() != null) {
                Position pos = camPose.getPosition();
                zIn = metersToInches(pos.z);
                xIn = metersToInches(pos.x);

                YawPitchRollAngles orient = camPose.getOrientation();
                if (orient != null) {
                    double tagYawRad = Math.toRadians(orient.getYaw());
                    effectiveOffsetIn = offsetIn * Math.cos(tagYawRad);
                }
            } else {
                double txRad = Math.toRadians(tag.getTargetXDegrees());
                double ta = tag.getTargetArea();
                if (ta <= 1e-6 || Double.isNaN(ta)) continue;
                zIn = estimateDepthFromAreaIn(ta);
                xIn = zIn * Math.tan(txRad);
            }

            if (Double.isNaN(xIn) || Double.isNaN(zIn) || zIn <= 1.0) continue;

            double weight = 1.0 / (zIn * zIn);
            double impliedCenterX = xIn - effectiveOffsetIn;

            weightedCenterX += weight * impliedCenterX;
            weightedDepthZ += weight * zIn;
            totalWeight += weight;
            tagsUsed++;
        }

        if (tagsUsed == 0 || totalWeight <= 1e-9) {
            return new ClusterHorizontalOffsetEstimate(0.0, 0.0, 0.0, 0);
        }

        double avgCenterX = weightedCenterX / totalWeight;
        double avgDepthZ = weightedDepthZ / totalWeight;
        double txClusterDeg = Math.toDegrees(Math.atan2(avgCenterX, avgDepthZ));

        return new ClusterHorizontalOffsetEstimate(avgCenterX, avgDepthZ, txClusterDeg, tagsUsed);
    }

    private static double estimateDepthFromAreaIn(double ta) {
        // TODO - calibrate this constant using observed depth from area on mounted camera
        final double area_depth_conversion_factor = 120.0;
        return area_depth_conversion_factor / Math.sqrt(ta);
    }
}
