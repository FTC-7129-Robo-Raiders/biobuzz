package org.firstinspires.ftc.teamcode.types;

import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.stream.Collectors;

public class HiveCell {
    public final String name;
    public final Alliance alliance;
    public final HashSet<Integer> tagIds;
    public final HashMap<Integer, Double> tagIdClusterCenterOffsetsInInches;

    public HiveCell(String name, Alliance alliance, int[] tagIds) {
        this.name = name;
        this.alliance = alliance;
        this.tagIds = Arrays.stream(tagIds)
                .boxed()
                .collect(Collectors.toCollection(HashSet::new));
        this.tagIdClusterCenterOffsetsInInches = getTagIdClusterOffsets(tagIds);
    }

    /**
     * Each cluster contains ordered April tag ids. Those April tags
     * are a known offset from the cluster's center. This function
     * builds the map of tag id => offset to cluster center
     */
    private HashMap<Integer, Double> getTagIdClusterOffsets(int[] tagIds) {
        int[] sortedTagIds = tagIds.clone();
        Arrays.sort(sortedTagIds);

        double[] clusterCenterOffsets = {-6.0, -2.5, 2.5, 6.0};

        // Build the tag id=>cluster center offset map
        HashMap<Integer, Double> tagIdClusterCenterOffsetsInInches = new HashMap<>();
        for (int sortedTagIndex = 0; sortedTagIndex < sortedTagIds.length; sortedTagIndex++) {
            int tagId = sortedTagIds[sortedTagIndex];
            double clusterOffset = clusterCenterOffsets[sortedTagIndex];
            tagIdClusterCenterOffsetsInInches.put(tagId, clusterOffset);
        }
        return tagIdClusterCenterOffsetsInInches;
    }

    public double getOffsetInInchesFromClusterCenterForTag(int tagId) {
        Double offsetInInches = tagIdClusterCenterOffsetsInInches.get(tagId);
        if (offsetInInches == null) {
            throw new RuntimeException(String.format("Attempted to get unknown cluster center offset for tag with id %d", tagId));
        }
        return offsetInInches;
    }
}

