package org.firstinspires.ftc.teamcode.types;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;

public class HiveCells {
    public static final HiveCell redScoring = new HiveCell(
            "Red Scoring",
            Alliance.Red,
            new HashSet<>(Set.of(30, 31, 32, 33))
    );

    public static final HiveCell redAudience = new HiveCell(
            "Red Audience",
            Alliance.Red,
            new HashSet<>(Set.of(34, 35, 36, 37))
    );

    public static final HiveCell blueAudience = new HiveCell(
            "Blue Audience",
            Alliance.Blue,
            new HashSet<>(Set.of(38, 39, 40, 41))
    );

    public static final HiveCell blueScoring = new HiveCell(
            "Blue Scoring",
            Alliance.Blue,
            new HashSet<>(Set.of(42, 43, 44, 45))
    );

    public static final HiveCell[] allHiveCells = new HiveCell[]{
            HiveCells.redScoring,
            HiveCells.redAudience,
            HiveCells.blueScoring,
            HiveCells.blueAudience,
    };

    /**
     * Given a tag id, find the hive that contains that tag id
     * @param tagId The id of the April tag
     * @return The matching hive cell; null if not match the given tag id
     */
    public static HiveCell getHiveCellFromTagId(int tagId) {
        return Arrays.stream(allHiveCells)
                .filter(hiveCell -> hiveCell.tagIds.contains(tagId))
                .findFirst().orElse(null);
    }
}
