package org.firstinspires.ftc.teamcode.types;

import java.util.HashSet;
import java.util.Set;

public class HiveCell {
    public final String name;
    public final HashSet<Integer> tagIds;

    public HiveCell(String name, HashSet<Integer> tagIds) {
        this.name = name;
        this.tagIds = tagIds;
    }
}

