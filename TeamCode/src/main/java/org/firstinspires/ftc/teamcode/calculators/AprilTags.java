package org.firstinspires.ftc.teamcode.calculators;

import org.firstinspires.ftc.teamcode.types.HiveCell;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

public class AprilTags {
    private static final HashSet<Integer> redCellOppositeAudienceTags = new HashSet<>(Set.of(30, 31, 32, 33));
    private static final HashSet<Integer> redCellAudienceTags = new HashSet<>(Set.of(34, 35, 36, 37));
    private static final HashSet<Integer> blueCellOppositeAudienceTags = new HashSet<>(Set.of(38, 39, 40, 41));
    private static final HashSet<Integer> blueCellAudienceTags = new HashSet<>(Set.of(42, 43, 44, 45));

    public static HiveCell getCellFromFiducialMarkers(List<Integer> fiducialMarkers) {
        if (redCellOppositeAudienceTags.containsAll(fiducialMarkers)) {
            return HiveCell.RedCellOppositeAudience;
        }
        if (redCellAudienceTags.containsAll(fiducialMarkers)) {
            return HiveCell.RedCellAudience;
        }
        if (blueCellOppositeAudienceTags.containsAll(fiducialMarkers)) {
            return HiveCell.BlueCellOppositeAudience;
        }
        if (blueCellAudienceTags.containsAll(fiducialMarkers)) {
            return HiveCell.BlueCellAudience;
        }
        return null;
    }
}
