package org.firstinspires.ftc.team2844.commands.drive;

import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.core.subsystem.Subsystem;

import org.firstinspires.ftc.team2844.subsystems.DriveSubsystem;

import java.util.Collections;
import java.util.Set;
import java.util.function.DoubleSupplier;

public class TurnToCmd implements Command {
    private final DriveSubsystem drive;
    private final DoubleSupplier radians;
    public TurnToCmd(DriveSubsystem drive, double radians){
        this.drive = drive;
        this.radians = ()->radians;
    }

    public TurnToCmd(DriveSubsystem drive, DoubleSupplier radians){
        this.drive = drive;
        this.radians = radians;
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(drive);
    }

    @Override
    public void initialize() {
        drive.turnTo(radians.getAsDouble());
    }

    @Override
    public void execute() {}

    @Override
    public boolean isFinished() {
        //TODO This finishes right away, because holding a heading doesn't make the follower busy, so turns don't wait
        return drive.isIdle();
    }

    @Override
    public void end(boolean interrupted) {
        if(interrupted) drive.stop();
    }
}
