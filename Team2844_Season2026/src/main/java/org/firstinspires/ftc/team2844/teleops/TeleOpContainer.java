package org.firstinspires.ftc.team2844.teleops;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.core.command.Commands;
import com.vcs.valleylib.core.command.InstantCommand;
import com.vcs.valleylib.core.fsm.StateMachine;
import com.vcs.valleylib.ftc.RobotContainer;
import com.vcs.valleylib.ftc.input.CommandGamepad;
import com.vcs.valleylib.ftc.input.Trigger;

import org.firstinspires.ftc.team2844.autos.AutoPaths;
import org.firstinspires.ftc.team2844.commands.CommandFactory;
import org.firstinspires.ftc.team2844.commands.drive.GoToCmd;
import org.firstinspires.ftc.team2844.commands.turret.DefaultTurretCmd;
import org.firstinspires.ftc.team2844.helpers.Constants;
import org.firstinspires.ftc.team2844.helpers.HotZones;
import org.firstinspires.ftc.team2844.helpers.Subsystems;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.team2844global.collision.CollisionBox;

//TODO Driver practice time with the finished teleop
public class TeleOpContainer extends RobotContainer {
    public enum Cycle {IDLE, INTAKE, PREPARE, SHOOT, OUTTAKE}

    Subsystems subsystems;

    /* ---------- Controller and Buttons ---------- */
    CommandGamepad driver;
    CommandGamepad operator;

    /*--- driver ---*/
    final Trigger shootButton;
    final Trigger flowerRampButton;
    final Trigger intakeButton;
    final Trigger outtakeButton;
    final Trigger resetIMUButton;
    final Trigger resetPoseButton;
    final Trigger parkButton;
    final Trigger goToButton;

    /*--- operator/oh crap ---*/
    final Trigger aimButton;
    final Trigger turretLeftButton;
    final Trigger turretRightButton;
    final Trigger turretCenterButton;
    final Trigger switchManual;
    final Trigger relativeSwitch;
    final Trigger autoShootSwitch;

    /* ---------- Hot Zones ---------- */
    /**This alliance's hot zones, mirrored from Constants.HOT_ZONES once at startup.*/
    final CollisionBox[] hotZones;
    /**Operator can turn automatic shooting off if it starts doing something dumb.*/
    boolean autoShoot;
    /**True while auto shooting is on and the robot center is in a hot zone.*/
    final Trigger inHotZone;


    StateMachine<Cycle> teleOpCycle;
    CommandFactory factory;

    final Pose resetPose;
    DefaultTurretCmd defaultTurretCmd;
    private ElapsedTime transferTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);

    public TeleOpContainer(Subsystems subsystems, Gamepad gamepad1, Gamepad gamepad2) {
        this.subsystems = subsystems;
        factory = new CommandFactory(subsystems);
        defaultTurretCmd = new DefaultTurretCmd(subsystems.turret, subsystems.vision);
        resetPose = (MatchInfo.alliance == GlobalConstants.BLUE_ALLIANCE)
                ?new Pose(144.0-(Constants.ROBOT_LENGTH/2.0), Constants.ROBOT_WIDTH/2.0, Math.toRadians(180.0))
                :new Pose(Constants.ROBOT_LENGTH/2.0, (144-Constants.ROBOT_WIDTH/2.0), Math.toRadians(0.0));

        this.driver = CommandGamepad.forLogitechF310(gamepad1);
        this.operator = CommandGamepad.forLogitechF310(gamepad2);

        /* ---------- CONTROLLER BINDINGS ---------- */
        // ----- DRIVER ----- //
        this.shootButton = driver.rightBumper();
        this.flowerRampButton = driver.leftBumper();
        this.intakeButton = driver.rightTriggerButton(0.05); //runs the intake
        this.outtakeButton = driver.leftTriggerButton(0.05); //runs the intake backwards
        this.resetIMUButton = driver.guide();
        this.resetPoseButton = driver.start();
        this.parkButton = driver.dpadDown();
        this.goToButton = driver.a();

        // ----- OPERATOR ----- //
        this.aimButton = operator.rightBumper();//Automatically aims at expected target position, then apriltag target position
        this.turretLeftButton = operator.x();   //turns the turret to the Left of robot
        this.turretCenterButton = operator.a(); //turns the turret to face center of robot
        this.turretRightButton = operator.b();  //turns the turret to face Right of robot
        this.switchManual = operator.y();      //Lets the state Machine take back over
        this.relativeSwitch = operator.leftBumper();
        this.autoShootSwitch = operator.dpadUp(); //Turns hot zone auto shooting on/off


        /* ---------- HOT ZONES ---------- */
        //TODO Automatically shoot within hot zones (make a completely seperate state machine that runs just the shooter) Using these triggers
        //!MatchInfo.alliance has to be set before this (TeleOpBase does it first thing)
        hotZones = HotZones.forAlliance(MatchInfo.alliance);
        autoShoot = Constants.AUTO_SHOOT_DEFAULT;
        inHotZone = new Trigger(
                () -> autoShoot && HotZones.inHotZone(hotZones, subsystems.drive.getPose()));

        //?An auto shot also needs the turret on target, so it doesn't dump balls while the turret is still swinging.
        //?The shoot button skips that check, the driver is trusted to know what they're doing.
        Trigger autoShootReady = inHotZone
                .and(() -> subsystems.turret.aimedAtTarget(Constants.AUTO_SHOOT_AIM_TOLERANCE));

        //?Shoot when the driver holds the button OR the robot is ready in a hot zone, as long as a shooter is at speed
        Trigger readyToShoot = shootButton.or(autoShootReady)
                        .and(() -> subsystems.nectar.atVelocity() ||
                        subsystems.pollen.atVelocity());

        Trigger ballToTransfer = new Trigger(() ->
                teleOpCycle.getTimeInState() > 0.5
                        && subsystems.intake.getCurrent() > subsystems.intake.getAverageCurrent() + (Constants.CURRENT_THRESHOLD)
        );
        ballToTransfer.onTrue(new InstantCommand(()->transferTimer.reset()));

        //TODO Implement sensorless transfer: run the transfer until its current spikes instead of on a timer
        Trigger runTransfer = new Trigger(()->
                (teleOpCycle.isIn(Cycle.INTAKE)
                || teleOpCycle.isIn(Cycle.IDLE))
                && transferTimer.milliseconds() <= 400);
        runTransfer.whileTrue(subsystems.transfer.runEnd(subsystems.transfer::fastTransfer, subsystems.transfer::stop));

        teleOpCycle = new StateMachine<>(Cycle.IDLE) //initial state
                /*--- states ---*/
                //?IDLE: close the gates then turn on the transfer
                .onEnter(Cycle.IDLE, () ->{
                    subsystems.transfer.closeGates();
                    defaultTurretCmd.setTrack(false);
                })
                .state(Cycle.IDLE, () -> {
                    if(!subsystems.intake.overfull()) {
                        subsystems.intake.stopIntake();
                    }
                    subsystems.nectar.idleShoot();
                    subsystems.pollen.idleShoot();
                })
                //?INTAKE: turn on the intake
                .state(Cycle.INTAKE, subsystems.intake::intake)

                //?PREPARE: turn off transfer, open gates, aim the turret to the target, spinup both shooters
                .onEnter(Cycle.PREPARE, () -> {
                    subsystems.transfer.stop();
                    subsystems.intake.stopIntake();
                })
                .state(Cycle.PREPARE, () -> {
                    subsystems.nectar.shoot();
                    subsystems.pollen.shoot();
                    defaultTurretCmd.setTrack(true);
                })
                //?SHOOT: transfers balls into shooter when at velocity(due to transition requirements)
                .state(Cycle.SHOOT, () -> {
                    if(subsystems.nectar.atVelocity()){
                        subsystems.transfer.openNectarGate();
                    } else {
                        subsystems.transfer.closeNectarGate();
                    }
                    if(subsystems.pollen.atVelocity()){
                        subsystems.transfer.openPollenGate();
                    } else {
                        subsystems.transfer.closePollenGate();
                    }
                    subsystems.nectar.shoot();
                    subsystems.pollen.shoot();
                    defaultTurretCmd.setTrack(true);
                    subsystems.transfer.fastTransfer();
                    subsystems.intake.intake();
                })

                //?OUTTAKE: spits out the balls
                // Reached by force state on button press
                .state(Cycle.OUTTAKE, () ->{
                    subsystems.transfer.spitTransfer();
                    subsystems.intake.outtake();
                })
                .onExit(Cycle.OUTTAKE, ()-> {
                    subsystems.intake.stopIntake();
                    subsystems.transfer.stop();
                })

                /*--- transition buttons ---*/
                //?Intake
                //acts like an intake button with proper procedure
                .transition(Cycle.IDLE, Cycle.INTAKE, intakeButton)
                .transition(Cycle.INTAKE, Cycle.IDLE, intakeButton.negate())
                //?Shooter
                //Acts like a shoot button with proper procedure
                .transition(Cycle.PREPARE, Cycle.SHOOT, readyToShoot)
                .transition(Cycle.SHOOT, Cycle.PREPARE, readyToShoot.negate())

                /*--- auto transitions ---*/
                //Switches from idling or intaking to preparing for the shooter when it has 4 balls
                .transition(Cycle.INTAKE, Cycle.PREPARE, subsystems.intake::full)
                .transition(Cycle.IDLE, Cycle.PREPARE, subsystems.intake::full)
                //Switches from shooting or preparing to idling when it is empty
                .transition(Cycle.PREPARE, Cycle.IDLE, subsystems.intake::empty)

                /*--- fast tracks ---*/
                //Fast track to shooting/intaking
                .transition(Cycle.IDLE, Cycle.PREPARE, shootButton.and(() -> !subsystems.intake.empty()))
                .transition(Cycle.PREPARE, Cycle.IDLE, intakeButton.and(() -> !subsystems.intake.full()))

                /*--- hot zones ---*/
                //Driving into a hot zone with balls acts like pressing the shoot button.
                //Declared last so the intake button and the normal transitions always win.
                //Only from IDLE, so it never interrupts the driver while they're holding intake.
                .transition(Cycle.IDLE, Cycle.PREPARE, inHotZone.and(() -> !subsystems.intake.empty()));

        configureBindings();
    }

    @Override
    public void configureBindings() {
        configureDefaults();
        configureDriving();
        configureIntake();
        configureShooting();
        configureOperator();
    }

    @Override
    public Command getAutonomousCommand() {
        return null;
    }

    public void configureDefaults(){
        /*--- defaults ---*/
        //drive in fieldCentric
        subsystems.drive.setDefaultCommand(subsystems.drive.run(
                () -> subsystems.drive.driveFieldCentric(
                        -driver.leftY(),
                        -driver.leftX(),
                        -driver.rightX()
                )
        ));
        subsystems.turret.setDefaultCommand(defaultTurretCmd);


        /*--- triggers ---*/
        //?Change Target Trigger
        //Always checks the position of the robot and changes the pipeline and target based on that
        Trigger audienceSide = new Trigger(
                () -> subsystems.drive.getPose().y() < 72);

        //when the robot goes to the audience side, set the pipeline and target
        audienceSide.onTrue(
                new InstantCommand(() ->subsystems.vision.setPipeline(MatchInfo.alliance + GlobalConstants.AUDIENCE_SIDE))
                .andThen(() ->MatchInfo.changeSide(GlobalConstants.AUDIENCE_SIDE)));
        //when the robot goes to the back side, set the pipeline and target
        audienceSide.onFalse(new InstantCommand(() ->subsystems.vision.setPipeline(MatchInfo.alliance + GlobalConstants.BACK_SIDE))
                .andThen(() ->MatchInfo.changeSide(GlobalConstants.BACK_SIDE)));


        //?Lock Turret Trigger
        //Locks the turret if it is under the targets so that the turret doesn't spin rapidly
        Trigger lockTurret = new Trigger(
                () -> (48.0 < subsystems.drive.getPose().x() && subsystems.drive.getPose().x() < 96.0)
                        && (54.0 < subsystems.drive.getPose().y() && subsystems.drive.getPose().y() < 90.0)
        );

        lockTurret.onTrue(new InstantCommand(
                ()->defaultTurretCmd.setLocked(true)));
        lockTurret.onFalse(new InstantCommand(
                ()->defaultTurretCmd.setLocked(false)));


    }

    public void configureDriving(){
        resetIMUButton.onTrue(
                Commands.runOnce(subsystems.drive::resetHeading)
        );

        resetPoseButton.onTrue(
                Commands.runOnce(()->subsystems.drive.setPose(resetPose))
        );

        parkButton.whileTrue(
                new GoToCmd(subsystems.drive,
                        () ->subsystems.drive.autoRoute(subsystems.drive.getPose(), AutoPaths.park(AutoPaths.getField())), 1.0)
                        .andThen(Commands.run(() -> {}, subsystems.drive))
        );

        goToButton.whileTrue(
                new GoToCmd(subsystems.drive,
                        () ->subsystems.drive.autoRoute(subsystems.drive.getPose(),
                                (MatchInfo.side == GlobalConstants.BACK_SIDE)
                                        ? AutoPaths.backShoot(MatchInfo.alliance)
                                        : AutoPaths.audienceShoot(MatchInfo.alliance)), 1.0)
                        .andThen(Commands.run(() -> {}, subsystems.drive))
        );
    }

    public void configureIntake(){
        outtakeButton.onTrue(new InstantCommand(() ->{
            if(!teleOpCycle.isIn(Cycle.OUTTAKE)){
                teleOpCycle.forceState(Cycle.OUTTAKE);
            }
        }));

        outtakeButton.onFalse(new InstantCommand(()->{
            if(teleOpCycle.isIn(Cycle.OUTTAKE)){
                Cycle back = teleOpCycle.getPreviousState();
                teleOpCycle.forceState((back == null || back == Cycle.OUTTAKE)? Cycle.IDLE: back);
            }
        }));

        flowerRampButton.onTrue(Commands.runOnce(() -> {
            if (subsystems.intake.isFlowerRampUp())
                subsystems.intake.flowerRampDown();
            else
                subsystems.intake.flowerRampUp();
        }));
    }

    public void configureShooting(){
        //!Uses a single default command that can be modified to do different things so that the statemachine can't steal the requirement

        turretLeftButton.onTrue(new InstantCommand(() -> {
            defaultTurretCmd.setDegrees(90.0);
            defaultTurretCmd.setManual(true);
        }));
        turretCenterButton.onTrue(new InstantCommand(() -> {
            defaultTurretCmd.setDegrees(0.0);
            defaultTurretCmd.setManual(true);
        }));
        turretRightButton.onTrue(new InstantCommand(() -> {
            defaultTurretCmd.setDegrees(-90.0);
            defaultTurretCmd.setManual(true);
        }));
        switchManual.onTrue(new InstantCommand(() -> defaultTurretCmd.setManual(!defaultTurretCmd.getManual())));
        relativeSwitch.onTrue(new InstantCommand(() -> defaultTurretCmd.setRelative(!defaultTurretCmd.getRelative())));

        aimButton.onTrue(new InstantCommand(() -> {
            defaultTurretCmd.setManual(false);
            defaultTurretCmd.setTrack(true);
        }));

        autoShootSwitch.onTrue(new InstantCommand(() -> autoShoot = !autoShoot));
    }

    public void configureOperator(){

    }

    private Trigger when(TeleOpContainer.Cycle c, Trigger button){
        return button.and(teleOpCycle.in(c));
    }

    public Command getStateMachine(){
        return teleOpCycle;
    }

    /* ---------- GETTERS FOR TELEMETRY ---------- */
    public boolean isAutoShootOn(){
        return autoShoot;
    }

    public boolean isInHotZone(){
        return inHotZone.getAsBoolean();
    }

    public CollisionBox[] getHotZones(){
        return hotZones;
    }
}