package org.firstinspires.ftc.team2844.helpers;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.team2844.autos.AutoPaths;
import org.firstinspires.ftc.team2844global.collision.CollisionBox;

/**
 * Hot Zones are areas of the field where the teleop shoots on its own.
 * <p>The corners live in Constants.HOT_ZONES and are written in BLUE coordinates only.
 * This class turns them into CollisionBoxes for whichever alliance we are, mirroring red
 * through AutoPaths.getField(alliance) so it always matches how the autos mirror.
 * <p>Build the zones ONCE (after MatchInfo.changeAlliance) and keep the array,
 * don't rebuild them every loop.
 */
public final class HotZones {
    private HotZones(){}

    /**
     * Builds every hot zone for the given alliance.
     * @param alliance GlobalConstants.BLUE_ALLIANCE or GlobalConstants.RED_ALLIANCE
     * @return one CollisionBox per zone in Constants.HOT_ZONES, already mirrored for red
     */
    public static CollisionBox[] forAlliance(int alliance){
        PoseFactory f = AutoPaths.getField(alliance);
        CollisionBox[] zones = new CollisionBox[Constants.HOT_ZONES.length];

        for(int i = 0; i < Constants.HOT_ZONES.length; i++){
            Pose[] blueCorners = Constants.HOT_ZONES[i];
            Pose[] corners = new Pose[blueCorners.length];
            for(int j = 0; j < blueCorners.length; j++){
                //?heading doesn't matter for a zone, the factory just needs one
                corners[j] = f.of(blueCorners[j].x(), blueCorners[j].y(), 0.0);
            }
            zones[i] = new CollisionBox(corners);
        }
        return zones;
    }

    /**
     * @param zones zones from forAlliance(...)
     * @param pose the robot pose (only x and y are used, the robot center)
     * @return the index of the first zone the robot is in, or -1 if it isn't in one
     */
    public static int zoneAt(CollisionBox[] zones, Pose pose){
        for(int i = 0; i < zones.length; i++){
            if(zones[i].contains(pose)){
                return i;
            }
        }
        return -1;
    }

    /**True if the robot center is inside any of the zones (touching the edge counts).*/
    public static boolean inHotZone(CollisionBox[] zones, Pose pose){
        return zoneAt(zones, pose) >= 0;
    }
}
