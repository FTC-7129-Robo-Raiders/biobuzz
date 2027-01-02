package org.firstinspires.ftc.teamcode.types;

import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;
import java.util.stream.Collectors;

public class HiveCells {
    public static final HiveCell redScoring = new HiveCell(
            "Red Scoring",
            Alliance.Red,
            new int[]{30, 31, 32, 33}
    );

    public static final HiveCell redAudience = new HiveCell(
            "Red Audience",
            Alliance.Red,
            new int[]{34, 35, 36, 37}
    );

    public static final HiveCell blueAudience = new HiveCell(
            "Blue Audience",
            Alliance.Blue,
            new int[]{38, 39, 40, 41}
    );

    public static final HiveCell blueScoring = new HiveCell(
            "Blue Scoring",
            Alliance.Blue,
            new int[]{42, 43, 44, 45}
    );

    public static final HiveCell[] redHiveCells = new HiveCell[]{
            HiveCells.redScoring,
            HiveCells.redAudience,
    };

    public static final HiveCell[] blueHiveCells = new HiveCell[]{
            HiveCells.blueScoring,
            HiveCells.blueAudience,
    };

    public static final HiveCell[] allHiveCells = new HiveCell[]{
            HiveCells.redScoring,
            HiveCells.redAudience,
            HiveCells.blueScoring,
            HiveCells.blueAudience,
    };

    public static HiveCell[] getHiveCellsForAlliance(Alliance alliance) {
        switch (alliance) {
            case Red: return redHiveCells;
            case Blue: return blueHiveCells;
            default: return allHiveCells;
        }
    }

    /**
     * An optimization to make lookup of tag id to hive cell fast (e.g. important when called in OpMode loops)
     */
    private static HashMap<Integer, HiveCell> createTagIdToHiveCellLookup() {
        Map<Integer, HiveCell> tagIdToHiveCellLookup = Arrays.stream(allHiveCells)
                .flatMap(cell -> cell.tagIds.stream().map(tagId -> Map.entry(tagId, cell)))
                .collect(Collectors.toMap(Map.Entry::getKey, Map.Entry::getValue));
        return new HashMap<>(tagIdToHiveCellLookup);
    }

    private static final Map<Integer, HiveCell> tagIdsToHiveCells = createTagIdToHiveCellLookup();

    /**
     * Given a tag id, find the hive that contains that tag id
     *
     * @param tagId The id of the April tag
     * @return The matching hive cell; null if not match the given tag id
     */
    public static HiveCell getHiveCellFromTagId(int tagId) {
        return tagIdsToHiveCells.get(tagId);
    }
}
