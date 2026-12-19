package org.firstinspires.ftc.teamcode.types;

import java.util.HashSet;
import java.util.Set;

public class HiveCells {
    public static final HiveCell redCellOppositeAudience = new HiveCell(
            "redCellOppositeAudience",
            new HashSet<>(Set.of(30, 31, 32, 33))
    );

    public static final HiveCell redCellAudience = new HiveCell(
            "redCellAudience",
            new HashSet<>(Set.of(34, 35, 36, 37))
    );

    public static final HiveCell blueCellOppositeAudience = new HiveCell(
            "blueCellOppositeAudience",
            new HashSet<>(Set.of(38, 39, 40, 41))
    );

    public static final HiveCell blueCellAudience = new HiveCell(
            "blueCellAudience",
            new HashSet<>(Set.of(42, 43, 44, 45))
    );

    public static final HiveCell[] allHiveCells = new HiveCell[] {
            HiveCells.redCellOppositeAudience,
            HiveCells.redCellAudience,
            HiveCells.blueCellOppositeAudience,
            HiveCells.blueCellAudience,
    };
}
