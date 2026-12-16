package org.firstinspires.ftc.team2844.autos.routines;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.core.command.InstantCommand;
import com.vcs.valleylib.core.command.WaitCommand;
import com.vcs.valleylib.core.command.decorators.ConditionalCommand;
import com.vcs.valleylib.core.command.decorators.DeadlineCommand;
import com.vcs.valleylib.core.command.decorators.SequentialCommandGroup;
import com.vcs.valleylib.core.fsm.StateMachine;
import com.vcs.valleylib.core.scheduler.CommandScheduler;

import org.firstinspires.ftc.team2844.autos.AutoPaths;
import org.firstinspires.ftc.team2844.commands.drive.GoToCmd;
import org.firstinspires.ftc.team2844.commands.drive.TrackCmd;
import org.firstinspires.ftc.team2844.commands.drive.TurnToCmd;
import org.firstinspires.ftc.team2844.commands.shoot.ShootCmd;
import org.firstinspires.ftc.team2844.helpers.Constants;
import org.firstinspires.ftc.team2844.helpers.Subsystems;
import org.firstinspires.ftc.team2844global.vision.Ball;
import org.firstinspires.ftc.team2844global.GlobalConstants;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;

//TODO Make auto route more consistent
//TODO Make desirePath that combines multiple auto routes to pick up multiple balls in one path
public class DetectionFactory {
    public enum Cycle{SEARCH, INTAKE, FULL}
    Subsystems subsystems;
    int alliance;
    int intookBalls = 0;
    private List<Ball> currentBalls;

    private Set<Pose> usedBackups;

    private PoseFactory field;
    private final Pose[] backupPoses;


    public DetectionFactory(Subsystems subsystems, PoseFactory field, int alliance){
        this.subsystems = subsystems;
        this.field = field;
        this.alliance = alliance;
        currentBalls = new ArrayList<>();
        usedBackups = new HashSet<>();

        //Size doesn't matter
        backupPoses = new Pose[]{
                field.of(126.0, 126.0, Math.PI),
//                field.of(84.0, 126.0, Math.PI),
                field.of(126.0, 18.0, -Math.PI)//,
//                field.of(84.0, 18.0, -Math.PI)
        };
    }

    public StateMachine<Cycle> getStateMachine(){
        return new StateMachine<>(Cycle.SEARCH)
                .state(Cycle.SEARCH, new SequentialCommandGroup(
                        updateBalls(),
                        new GoToCmd(subsystems.drive, ()->subsystems.drive.autoRoute(subsystems.drive.getPose(), nextClosestBackup()))
                ))

                .onEnter(Cycle.INTAKE, ()->{
                    subsystems.intake.intake();
                    usedBackups.clear();
                })
                //TODO INTAKE freezes when there's no route to the closest ball (TrackCmd ends and nothing leaves INTAKE)
                .state(Cycle.INTAKE, new TrackCmd(subsystems.drive, ()->getBallPath(10), Constants.AUTO_PICKUP_SPEED))
                .onExit(Cycle.INTAKE, ()->subsystems.intake.stopIntake())


//                .onEnter(Cycle.FULL,
//                        //new ConditionalCommand(
////                                subsystems.vision::valid,
////                                new InstantCommand(()->{}),
////                                new GoToCmd(subsystems.drive, ()->subsystems.drive.autoRoute(subsystems.drive.getPose(), farShoot()))
////                        ))
//                )
                .state(Cycle.FULL,
                        new SequentialCommandGroup(
                                new GoToCmd(subsystems.drive, ()->subsystems.drive.autoRoute(subsystems.drive.getPose(), closestShoot())),
                                new ShootCmd(subsystems.intake, subsystems.nectar, subsystems.pollen, subsystems.transfer),
                                new DeadlineCommand(new WaitCommand(0.5), new InstantCommand(()->subsystems.intake.intake(-1.0))),
                                new InstantCommand(()->subsystems.intake.stopIntake())
                        )
                )
                .onExit(Cycle.FULL, ()->intookBalls = 0)

//                //search to intake
                .transitionFromAny(Cycle.FULL, ()-> currentBalls.isEmpty() && intookBalls>0 || intookBalls>=3)
                .transitionOnFinish(Cycle.FULL, Cycle.SEARCH)
                .transitionFromAny(Cycle.SEARCH, ()-> currentBalls.isEmpty() && intookBalls==0)
                //TODO FULL is left without shooting, because this INTAKE transition is also true once 3 balls are counted
                .transitionFromAny(Cycle.INTAKE, ()-> !currentBalls.isEmpty() && intookBalls < 4);
//                //intake to shoot
//                .transition()
//                //shoot to search
//                .transition();
    }

    private Command updateBalls(){
        //if there are already balls in currentBalls, don't even worry about trying to find more
        if(currentBalls == null || currentBalls.isEmpty()){
            //face toward empty space where there could be balls.
            //then update the list with the newest balls
            return new TurnToCmd(subsystems.drive, subsystems.drive.getFaceRadians(getEmptySpace()))
                    .andThen(()->{
                //TODO drive.stop() cancels the SEARCH turn
                subsystems.drive.stop();
                currentBalls = subsystems.detection.getFilteredBalls();
                filterForSide(currentBalls);
            });
        } else {
            return new InstantCommand(()->{});
        }
    }

    private void filterForSide(List<Ball> balls){
        //TODO Implement detection within specific areas only (with easy config)
        for (int i = balls.size()-1; i >= 0; i--) {
            if(alliance == GlobalConstants.BLUE_ALLIANCE){
                //get rid of it if it is close to the midline
                if(balls.get(i).getPose().x() < 81.0){
                    balls.remove(i);
                }
            } else {
                //get rid of it if it is close to the midline
                if(balls.get(i).getPose().x() > 63.0){
                    balls.remove(i);
                }
            }
        }
    }


    public Path getBallPath(int loops){
        //TODO Change end pose to pick up with the side of the intake if it needs to avoid a collision
        //!after it has been check a lot, just error because there is no possible route, to park, to ball, to anything.
        if(loops < 0){
            return null;
        }
        //try to route to a ball
        Path ballPath = subsystems.drive.autoRoute(subsystems.drive.getPose(), ballPose());
        if(ballPath != null){
            //?if the path is possible, go to it
            return ballPath;
        } else {
            //!if the path is not possible, remove it from the list and try with the next ball.
            if(!currentBalls.isEmpty()){
                currentBalls.remove(0);
            }
            return getBallPath(loops-1);
        }
    }

    /* ---------- FINDING POSES ---------- */

    private Pose ballPose(){
        //TODO Don't drive the bot to the center of the pollen, just to the start of the intake
        Pose currentPose = subsystems.drive.getPose();
        List<Ball> filteredBalls = subsystems.detection.getFilteredBalls();

        //!remove the duplicates
        Set<Integer> filteredIDs = filteredBalls.stream()
                .map(Ball::getTrackID)
                .collect(Collectors.toSet());
        filterForSide(filteredBalls);
        currentBalls.removeIf(b -> filteredIDs.contains(b.getTrackID()));
        //!while the array is full of only old balls, remove the ones that have not been seen in a while
        currentBalls.removeIf(b -> b.getSinceSeen() > 1000);
        //get all the filtered balls, add the new ones and replace the old balls with the new ones
        currentBalls.addAll(filteredBalls);
        //!get rid of any that the robot has already intook
        //TODO This counts one ball several times, it adds 1 every loop while the robot is within 6 inches
        currentBalls.forEach(b -> {if(b.distance(currentPose) < 6.0)intookBalls++;});
        currentBalls.removeIf(b -> b.distance(currentPose) < 6.0);
        //?sort by the closest
        //TODO Give desire score to balls. Most points for in hot zone, points for distance, and points for nearby balls (scaled with distance to nearby balls)
        currentBalls.sort(Comparator.comparingDouble(b -> b.distance(currentPose)));

        if(!currentBalls.isEmpty())
            return currentBalls.get(0).getPose();
        return AutoPaths.park(AutoPaths.getField());
    }


    private Pose getEmptySpace(){
        if(alliance == GlobalConstants.BLUE_ALLIANCE){
            if(subsystems.drive.getPose().x() < 96.0){
                return new Pose(84.0,72.0);
            } else {
                return new Pose(120.0, 72.0);
            }
        } else {
            if(subsystems.drive.getPose().x() < 48.0){
                return new Pose(24.0,72.0);
            } else {
                return new Pose(60.0, 72.0);
            }
        }
    }

    private Pose nextClosestBackup(){
        return closestUnused(new ArrayList<>(Arrays.asList(backupPoses)), usedBackups);
    }

    private Pose closestUnused(List<Pose> poseList, Set<Pose> usedPoses){
        Pose drivePose = subsystems.drive.getPose();
        poseList.removeIf(usedPoses::contains);
        poseList.sort(Comparator.comparingDouble(b -> b.distance(drivePose)));
        if(!poseList.isEmpty()) {
            usedPoses.add(poseList.get(0));
            return poseList.get(0);
        }
        return AutoPaths.park(AutoPaths.getField());
    }

    private Pose closestShoot(){
        Pose drivePose = subsystems.drive.getPose();
        if(drivePose.distance(AutoPaths.downShoot(field)) < drivePose.distance(AutoPaths.upShoot(field))){
            return AutoPaths.downShoot(field);
        } else {
            return AutoPaths.upShoot(field);
        }
    }

    private Pose farShoot(){
        Pose drivePose = subsystems.drive.getPose();
        if(drivePose.distance(AutoPaths.downShoot(field)) > drivePose.distance(AutoPaths.upShoot(field))){
            return AutoPaths.downShoot(field);
        } else {
            return AutoPaths.upShoot(field);
        }
    }
}
