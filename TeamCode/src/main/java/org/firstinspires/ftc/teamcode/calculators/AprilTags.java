package org.firstinspires.ftc.teamcode.calculators;

import static org.firstinspires.ftc.teamcode.types.HiveCells.allHiveCells;

import org.firstinspires.ftc.teamcode.types.HiveCell;

import java.util.Collections;
import java.util.List;
import java.util.stream.Collectors;
import java.util.stream.Stream;

public class AprilTags {
    public static Stream<HiveCell> getVisibleCells(List<Integer> fiducialMarkers) {
        return Stream.of(allHiveCells)
                .filter(cell -> !Collections.disjoint(cell.tagIds, fiducialMarkers));
    }

    public static List<String> getVisibleCellNames(List<Integer> fiducialMarkers) {
        return getVisibleCells(fiducialMarkers)
                .map(cell -> cell.name)
                .collect(Collectors.toList());
    }
}
