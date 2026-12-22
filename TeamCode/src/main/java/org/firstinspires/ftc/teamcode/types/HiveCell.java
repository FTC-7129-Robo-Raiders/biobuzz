package org.firstinspires.ftc.teamcode.types;

import java.util.HashSet;

public class HiveCell {
    public final String name;
    public final Alliance alliance;
    public final HashSet<Integer> tagIds;

    public HiveCell(String name, Alliance alliance, HashSet<Integer> tagIds) {
        this.name = name;
        this.alliance = alliance;
        this.tagIds = tagIds;
    }
}

