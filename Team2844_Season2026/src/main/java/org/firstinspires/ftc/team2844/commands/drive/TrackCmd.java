package org.firstinspires.ftc.team2844.commands.drive;

import com.pedropathing.paths.Path;
import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.ftc.pedro.PedroSubsystem;

import org.firstinspires.ftc.team2844.helpers.Constants;

import java.util.function.Supplier;

public class TrackCmd implements Command {
    private final PedroSubsystem drive;
    private final Supplier<Path> path;
    private Path previousPath;
    private final double maxSpeed;

    public TrackCmd(PedroSubsystem drive, Supplier<Path> path, double maxSpeed){
        this.drive = drive;
        this.path = path;
        this.maxSpeed = maxSpeed;
    }

    public TrackCmd(PedroSubsystem drive, Supplier<Path> path){
        this(drive, path, 1.0);
    }

    @Override
    public void initialize() {
        Path p = path.get();
        previousPath = p;
        if(p!=null)
            drive.getFollower().follow(drive.withSpeedLimit(p, maxSpeed));
    }

    @Override
    public void execute() {
        Path p = path.get();
        if(p != null && (previousPath == null || previousPath.endPose().distance(p.endPose()) > Constants.REPATH_THRESHOLD)){
            drive.getFollower().follow(drive.withSpeedLimit(p, maxSpeed));
            previousPath = p;
        }
    }

    @Override
    public boolean isFinished() {
        return drive.isIdle();
    }

    @Override
    public void end(boolean interrupted) {
        if(interrupted) drive.stop();
    }
}
