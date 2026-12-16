package org.firstinspires.ftc.team2844.commands.drive;

import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.core.subsystem.Subsystem;

import org.firstinspires.ftc.team2844.helpers.Constants;
import org.firstinspires.ftc.team2844.subsystems.DriveSubsystem;
import org.firstinspires.ftc.team2844global.BotMath;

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
        //?If it within a velocity threshold and a degree threshold, you're done
        return (Math.abs(BotMath.normalizeRadians(drive.getHeadingRadians()-radians.getAsDouble())) < Constants.TURN_THRESHOLD)
                && Math.abs(drive.getAngularVelocity()) < Constants.ANGLE_VEL_THRESHOLD;
    }

    @Override
    public void end(boolean interrupted) {
        if(interrupted) drive.stop();
    }
}
