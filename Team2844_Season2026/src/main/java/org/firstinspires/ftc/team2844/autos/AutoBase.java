package org.firstinspires.ftc.team2844.autos;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.core.scheduler.CommandScheduler;
import com.vcs.valleylib.ftc.opmode.CommandOpMode;

import org.firstinspires.ftc.team2844.commands.drive.GoToCmd;
import org.firstinspires.ftc.team2844.commands.drive.TurnToCmd;
import org.firstinspires.ftc.team2844.commands.turret.DefaultTurretCmd;
import org.firstinspires.ftc.team2844.helpers.SavedVars;
import org.firstinspires.ftc.team2844.helpers.Subsystems;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;

//TODO Use vision in autos
//TODO Use follower ramp
//TODO Eliminate unnecessary stopping
//TODO Combine actions
//TODO Variants with and without detection
//TODO Take @Disabled off the turret bot's autos when it's ready
public abstract class AutoBase extends CommandOpMode {
    protected Subsystems subsystems;
    DefaultTurretCmd turretCmd;
    public abstract Pose startingPose();
    public abstract int alliance();
    public abstract int target();
    protected abstract Command routine();
    FieldManager panelsField;
    protected PoseFactory field() {
        return (alliance() == GlobalConstants.BLUE_ALLIANCE) ? AutoPaths.BLUE : AutoPaths.RED;
    }

    @Override
    protected void initialize() {
        SavedVars.reset();
        int target = alliance()+target();
        MatchInfo.changeAlliance(alliance());
        MatchInfo.changeSide(target());
        subsystems = new Subsystems(hardwareMap, startingPose(), target);
        subsystems.detection.startCamera(()->subsystems.drive.getPose());

        //setup the field on panels
        panelsField = PanelsField.INSTANCE.getField();
        panelsField.setBackground(PanelsField.INSTANCE.getImages().getBIOBUZZ().getDARK());
        panelsField.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());

        //Keeps the turret tracking the entire auto
        turretCmd = new DefaultTurretCmd(subsystems.turret, subsystems.vision);
        subsystems.turret.setDefaultCommand(turretCmd);
        turretCmd.setTrack(true);
    }

    @Override
    protected void initLoop() {
        subsystems.detection.periodic();
    }

    @Override
    protected void onStart() {
        CommandScheduler.getInstance().schedule(
            routine().withTimeout(25.0)
                    .andThen(() -> {
                        subsystems.nectar.idleShoot();
                        subsystems.pollen.idleShoot();
                        subsystems.intake.stopIntake();
                        subsystems.transfer.stop();
                        subsystems.transfer.closeGates();
                        subsystems.detection.stopCameras();
                        turretCmd.setTrack(false);
                    })
                    .andThen(new GoToCmd(subsystems.drive,
                            ()->subsystems.drive.autoRoute(subsystems.drive.getPose(), AutoPaths.park(field())))
                            .andThen(new TurnToCmd(subsystems.drive, (alliance() == GlobalConstants.BLUE_ALLIANCE)? Math.PI: 0.0)).withTimeout(4.75))
                    .finallyDo(this::handOffToTeleop)
        );
    }

    protected void handOffToTeleop(){
        //TODO Fix pose pass off to teleop
        subsystems.drive.getFollower().update();
        Pose end = subsystems.drive.getPose();
        SavedVars.startingX = end.x();
        SavedVars.startingY = end.y();
        SavedVars.startingHeading = end.heading();
    }

    @Override
    protected void run() {
        //TODO Automatically handle detection whenever the robot is stopped
        updatePanelsField();
        subsystems.update();
        //Where the robot thinks it is
        Pose p = subsystems.drive.getPose();
        telemetryBus.put("X ", p.x());
        telemetryBus.put("Y ", p.y());
        telemetryBus.put("Heading in degrees", Math.toDegrees(p.heading()));
    }

    /**Draws the robot (circle) and which way it is facing (line) on the Panels field*/
    private void updatePanelsField(){
        Pose p = subsystems.drive.getPose();
        panelsField.setStyle(PanelsField.INSTANCE.getBLUE(), PanelsField.INSTANCE.getWHITE(), 1.0);
        panelsField.moveCursor(p.x(), p.y());
        panelsField.circle(7.0);
        panelsField.line(p.x() + 7.0 * Math.cos(p.heading()), p.y() + 7.0 * Math.sin(p.heading()));
        panelsField.update();
    }

    public DefaultTurretCmd getTurretCmd(){
        return turretCmd;
    }
}
