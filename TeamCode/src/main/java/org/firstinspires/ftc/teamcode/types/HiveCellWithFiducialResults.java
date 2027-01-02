package org.firstinspires.ftc.teamcode.types;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;

/**
 * Limelight fiducial results for a single hive cell. This is used
 * to pair Limelight results with the corresponding hive data
 */
public class HiveCellWithFiducialResults {
    public final FiducialResult[] fiducialResults;
    public final HiveCell hiveCell;

    public HiveCellWithFiducialResults(FiducialResult[] fiducialResults, HiveCell hiveCell) {
        this.fiducialResults = fiducialResults;
        this.hiveCell = hiveCell;
    }

    public static HiveCellWithFiducialResults[] getAllHiveCellsWithFiducialResults(LLResult llResult, Alliance alliance) {
        if (llResult == null || !llResult.isValid()) {
            return new HiveCellWithFiducialResults[0];
        }

        List<FiducialResult> fiducialResults = llResult.getFiducialResults();
        if (fiducialResults == null || fiducialResults.isEmpty()) {
            return new HiveCellWithFiducialResults[0];
        }

        // Preserve a deterministic order matching HiveCells.allHiveCells; this prevents
        // the same cells from jumping around in the results if multiple cells returned results
        HiveCell[] hiveCells = HiveCells.getHiveCellsForAlliance(alliance);
        Map<HiveCell, List<FiducialResult>> buckets = new LinkedHashMap<>();
        for (HiveCell hiveCell : hiveCells) {
            buckets.put(hiveCell, new ArrayList<>());
        }

        for (FiducialResult result : fiducialResults) {
            if (result == null) continue;

            HiveCell cell = HiveCells.getHiveCellFromTagId(result.getFiducialId());
            if (cell != null && buckets.containsKey(cell)) {
                Objects.requireNonNull(buckets.get(cell)).add(result);
            }
        }

        // Only return cells that actually had at least one matching tag
        List<HiveCellWithFiducialResults> populatedBuckets = new ArrayList<>();
        for (Map.Entry<HiveCell, List<FiducialResult>> entry : buckets.entrySet()) {
            List<FiducialResult> bucket = entry.getValue();
            if (!bucket.isEmpty()) {
                populatedBuckets.add(new HiveCellWithFiducialResults(
                        bucket.toArray(new FiducialResult[0]),
                        entry.getKey()
                ));
            }
        }

        return populatedBuckets.toArray(new HiveCellWithFiducialResults[0]);
    }

    public int[] getLocatedTagIds() {
        return Arrays.stream(fiducialResults).map(FiducialResult::getFiducialId).mapToInt(Integer::intValue).toArray();
    }
}
