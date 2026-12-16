package org.firstinspires.ftc.team2844.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.vcs.valleylib.ftc.hardware.FtcSubsystem;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.team2844.helpers.Constants;

import java.util.ArrayList;
import java.util.concurrent.TimeUnit;

public class IntakeSubsystem extends FtcSubsystem {
    private final DcMotor intakeMotor;
    private final Servo flowerRamp;
    private boolean flowerUp;

    private final DigitalChannel[] nectar, pollen;
    private final ElapsedTime emptyFor = new ElapsedTime();
    boolean overflowed = false;
    int pollenCount, nectarCount;
    private ArrayList<Double> currentCache;
    public IntakeSubsystem(HardwareMap hardwareMap) {
        super(hardwareMap);
        intakeMotor = hardwareMap.get(DcMotor.class, Constants.EHM0);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        currentCache = new ArrayList<>(10);

        flowerRamp = hardwareMap.get(Servo.class, Constants.EHS0);
        flowerUp = true;


        final DigitalChannel n0, n1, n2, n3, p0, p1, p2, p3;
        n0 = hardwareMap.get(DigitalChannel.class, Constants.EHDD0);
        n1 = hardwareMap.get(DigitalChannel.class, Constants.EHDD1);
        n2 = hardwareMap.get(DigitalChannel.class, Constants.EHDD2);
        n3 = hardwareMap.get(DigitalChannel.class, Constants.EHDD3);
        nectar = new DigitalChannel[]{n0, n1, n2, n3};
        for (DigitalChannel n : nectar){
            n.setMode(DigitalChannel.Mode.INPUT);
        }

        p0 = hardwareMap.get(DigitalChannel.class, Constants.EHDD4);
        p1 = hardwareMap.get(DigitalChannel.class, Constants.EHDD5);
        p2 = hardwareMap.get(DigitalChannel.class, Constants.EHDD6);
        p3 = hardwareMap.get(DigitalChannel.class, Constants.EHDD7);
        pollen = new DigitalChannel[]{p0, p1, p2};
        for (DigitalChannel p : pollen){
            p.setMode(DigitalChannel.Mode.INPUT);
        }
    }

    /**
     * Run the Intake
     * */
    public void intake(){
        intakeMotor.setPower(Constants.INTAKE_SPEED);
    }
    public void intake(double speed){intakeMotor.setPower(speed);}

    /**
     * Stop the intake
     * */
    public void stopIntake(){
        intakeMotor.setPower(0.0);
    }

    /**
     * Run the intake backwards
     * */
    public void outtake(){
        intakeMotor.setPower(Constants.OUTTAKE_SPEED);
    }

    /** Returns the current of the motor in milliamps for this loop*/
    public double getCurrent(){
        return currentCache.get(0);
    }

    /** Returns the average of the last 9 currents before this loop*/
    public double getAverageCurrent(){
        double sum = 0.0;
        for (int i = 1; i < currentCache.size(); i++){
            if(currentCache.get(i) != null)
                sum += currentCache.get(i);
        }
        return sum/(double)(currentCache.size()-1);
    }

    public void flowerRampDown(){
        flowerRamp.setPosition(Constants.FLOWER_DOWN);
        flowerUp = false;
    }

    public void flowerRampUp(){
        flowerRamp.setPosition(Constants.FLOWER_UP);
        flowerUp = true;
    }
    public boolean isFlowerRampUp(){
        return flowerUp;
    }

    /**
     * Stop the intake if four limit switches are tripped
     * */
    public boolean stopIfFull(){
        if(full()){
            stopIntake();
            return true;
        }
        return false;
    }

    public boolean full(){
        return ballCount() == 4;
    }

    public boolean empty(){
        return emptyFor.time(TimeUnit.MILLISECONDS) > Constants.EMPTY_TIME;
    }

    /**
     * More than four total limit switches are tripped
     * */
    public boolean overfull(){
        return ballCount() > 4;
    }

    public int nectarCount(){
        return nectarCount;
    }

    public int pollenCount(){
        return pollenCount;
    }

    /**
     * Total limit switches tripped inside the robot
     * */
    public int ballCount(){
        //TODO Count incoming and outgoing balls
        return nectarCount() + pollenCount();
    }

    @Override
    public void periodic() {
        //if there are too many balls in the robot, spit them out. Once there are no longer too many, stop outtaking
        if(overfull() && (intakeMotor.getPower() == 0.0)){
            outtake();
            overflowed = true;
        } else if(overflowed && !overfull()){
            stopIntake();
            overflowed = false;
        }

        //counts the nectar switches once per loop instead of every time the method is called
        /*nectarCount = 0;
        for(DigitalChannel n: nectar){ //for each limit switch
            if(n.getState()){
                nectarCount++; //count how many are tripped
            }
        }*/

        //counts the pollen switches once per loop instead of every time the method is called
        pollenCount = 0;
        for(DigitalChannel p: pollen){
            if(p.getState()){
                pollenCount++;
            }
        }

        if(ballCount() != 0){
            emptyFor.reset();
        }

        currentCache.add(0, ((DcMotorEx)intakeMotor).getCurrent(CurrentUnit.MILLIAMPS));
        if(currentCache.size()>10)currentCache.remove(currentCache.size()-1);
    }
}
