package org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Biobuzz.Wrapers.CachedMotor;
import org.firstinspires.ftc.teamcode.Biobuzz.Wrapers.CrServoPlus;
import org.firstinspires.ftc.teamcode.Biobuzz.Wrapers.ServoPlus;

@Config
public class Storage {

    public static CrServoPlus motorfata,motorspate;
    public static Servo ramp;

    public static DigitalChannel bb1, bb2, bb3, bb4;

    public static double upPos=0.957, downPos=0;
    private static boolean rampDown = false;

    public static boolean putaBlock = true;
    public static double blockPos = 249;
    public static double transferSpeed = 1;

    public void takeIn(double power){
        motorfata.setPower(power);
        motorspate.setPower(power);
    }

    public void takeFull(){
        motorspate.setPower(0);
        motorfata.setPower(-0.5);
    }

    public void takeIn(){takeIn(1);}
    public void spit(){takeIn(-1);}
    public void stop(){takeIn(0);}



    public void unlockPuta(){putaBlock = false;}
    public void lockPuta(){putaBlock = true;}


    public void switchRamp(){
        if(rampDown){
            rampDown = false;
            ramp.setPosition(upPos);
        }else{
            rampDown = true;
            ramp.setPosition(downPos);
        }
    }

    public boolean check4(){
        return !bb1.getState() && !bb2.getState() && !bb3.getState() && !bb4.getState();
    }

}
