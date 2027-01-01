package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.hardware.dfrobot.HuskyLens;

/*
 * TagClusters - figure out WHICH group of AprilTags the camera is looking at.
 *
 * A "cluster" is a named group of AprilTag IDs, for example "blue 1" = tags 1, 2, 3.
 * The HuskyLens only reports one tag ID per block, so we do the grouping ourselves:
 *   1. Count how many tags from each cluster are visible right now.
 *   2. The cluster with the most visible tags wins.
 *   3. If too few of its tags are visible, we say "no cluster" instead of guessing.
 *
 * How to use it (after camera.update() has run this loop):
 *   TagClusters.Result r = TagClusters.identify(camera.getBlocks());
 *   if (r.name != null) { ... r.name is "blue 1", "blue 2", "red 1" or "red 2" ... }
 *
 * SETUP: Put the real tag IDs in CLUSTERS below. Every tag ID must belong to only ONE cluster.
 *        The IDs must match what the HuskyLens reports (see HuskyTest). If you used
 *        "Learn Multiple", the IDs are assigned in training order (1, 2, 3, ...), NOT the
 *        printed AprilTag number. Train the tags in cluster order so the IDs line up.
 */
public class TagClusters {

    // Check tagIDs in each cluster. These numbers are placeholders - change them to the
    // IDs HuskyLens reports (run HuskyTest to check).
    public static final Cluster[] CLUSTERS = {
            new Cluster("blue 1",  5,  6,  7,  8),
            new Cluster("blue 2",  9, 10, 11, 12),
            new Cluster("red 1",  13, 14, 15, 16), // confirm in HuskyTest: red 1 (13-16) vs red 2 (1-4)
            new Cluster("red 2",   1,  2,  3,  4),
    };

    // TUNE: how many tags from a cluster must be visible before we call it "found".
    // 1 = any single tag is enough. As long as we arent getting false
    public static int MIN_TAGS_TO_MATCH = 1;

    /** A named group of tag IDs. */
    public static class Cluster {
        public final String name;
        public final int[] tagIds;

        public Cluster(String name, int... tagIds) {
            this.name = name;
            this.tagIds = tagIds;
        }
    }

    /** What the camera sees this loop. name is null when no cluster was found. */
    public static class Result {
        public final String name;       // "blue 1", "red 2", ... or null
        public final int[] tagIds;      // the tag IDs of the winning cluster (empty if no match)
        public final int tagsFound;     // how many tags of that cluster are visible
        public final int tagsInCluster; // how many tags that cluster has in total

        Result(String name, int[] tagIds, int tagsFound, int tagsInCluster) {
            this.name = name;
            this.tagIds = tagIds;
            this.tagsFound = tagsFound;
            this.tagsInCluster = tagsInCluster;
        }

        /** Like the SDK's "Percent tags found": 0 to 100. */
        public int percentFound() {
            return tagsInCluster == 0 ? 0 : (100 * tagsFound) / tagsInCluster;
        }
    }

    /** Any alliance: look at every cluster. */
    public static Result identify(HuskyLens.Block[] blocks) {
        return identify(blocks, null, 0);
    }

    /**
     * Pick the cluster that has the most of its tags visible.
     * @param blocks what the HuskyLens sees (from TagCamera.getBlocks())
     * @param alliance "red" or "blue": only clusters whose name starts with this are considered.
     *                 null = consider every cluster.
     */
    public static Result identify(HuskyLens.Block[] blocks, String alliance) {
        return identify(blocks, alliance, 0);
    }

    /**
     * Pick the best matching cluster filtered by alliance and optional Hive index.
     * @param blocks           what the HuskyLens sees (from TagCamera.getBlocks())
     * @param alliance         "red" or "blue" (null = any alliance)
     * @param targetHiveNumber 1 or 2 to restrict matching to that specific Hive, or <= 0 for any Hive
     */
    public static Result identify(HuskyLens.Block[] blocks, String alliance, int targetHiveNumber) {
        if (blocks == null || blocks.length == 0) {
            return new Result(null, new int[0], 0, 0);
        }
        String requiredCluster = (alliance != null && (targetHiveNumber == 1 || targetHiveNumber == 2))
                ? (alliance.toLowerCase() + " " + targetHiveNumber)
                : null;

        String bestName = null;
        int[] bestTagIds = new int[0];
        int bestFound = 0;
        int bestTotal = 0;

        for (Cluster cluster : CLUSTERS) {
            // Skip the other alliance's clusters, so the robot never targets them.
            if (alliance != null && !cluster.name.toLowerCase().startsWith(alliance.toLowerCase())) {
                continue;
            }
            if (requiredCluster != null && !cluster.name.equalsIgnoreCase(requiredCluster)) {
                continue;
            }
            int found = 0;
            for (int tagId : cluster.tagIds) {
                if (seen(blocks, tagId)) found++;   // count each tag once, even if it shows up twice
            }
            // Keep the cluster with the most tags visible. On a tie, the first one in the list wins.
            if (found > bestFound) {
                bestFound = found;
                bestTotal = cluster.tagIds.length;
                bestName = cluster.name;
                bestTagIds = cluster.tagIds;
            }
        }

        if (bestFound < MIN_TAGS_TO_MATCH) {
            return new Result(null, new int[0], 0, 0);     // no cluster in view
        }
        return new Result(bestName, bestTagIds, bestFound, bestTotal);
    }

    /** True if a block with this tag ID is in the list. */
    private static boolean seen(HuskyLens.Block[] blocks, int tagId) {
        if (blocks == null) return false;
        for (HuskyLens.Block block : blocks) {
            if (block != null && block.id == tagId) return true;
        }
        return false;
    }
}
