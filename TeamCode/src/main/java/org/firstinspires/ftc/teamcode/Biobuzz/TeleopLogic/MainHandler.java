package org.firstinspires.ftc.teamcode.Biobuzz.TeleopLogic;

import static org.firstinspires.ftc.teamcode.Biobuzz.TeleopLogic.Commands.ShootAllSequence.ShootTasks;
import static org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter.gm1;
import static org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter.gm2;
import static org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter.normalRot;
import static org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter.normalSpeed;
import static org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter.prevgm1;
import static org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter.prevgm2;
import static org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter.shooter;
import static org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter.storage;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;

import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Scheduler;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Chassis;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Localizer;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Shooter;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.ShooterCalculator;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Storage;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Turret;
import org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter;

public class MainHandler {


    Scheduler tasks;

    public static boolean PinpointDown = false;

    public MainHandler()
    {
        tasks = new Scheduler();
    }

    public void ActionIntake()
    {
        if(gm1.circle && gm1.circle!=prevgm1.circle){
            storage.switchRamp();
        }
        if(gm1.right_bumper!= prevgm1.right_bumper || gm1.left_bumper!= prevgm1.left_bumper || gm1.triangle != prevgm1.triangle){
            if(gm1.right_bumper && gm1.left_bumper) {
                if(TeleopsStarter.prepareShoot){ TeleopsStarter.speedMult = normalSpeed;
                TeleopsStarter.rotMult = normalRot;}
                storage.stop();
            }
            else if(gm1.right_bumper) {
                if(TeleopsStarter.prepareShoot) {
                    TeleopsStarter.speedMult = 0.6;
                    TeleopsStarter.rotMult = normalRot;
                    storage.takeIn(storage.transferSpeed);
                }else{
                    if(storage.check4()){
                        storage.takeFull();
                    }else storage.takeIn();
                }

            }
            else if(gm1.left_bumper) {
                if(TeleopsStarter.prepareShoot){ TeleopsStarter.speedMult = normalSpeed;
                TeleopsStarter.rotMult = normalRot;}
                storage.spit();
            }
            else {
                if(TeleopsStarter.prepareShoot){ TeleopsStarter.speedMult = normalSpeed;
                TeleopsStarter.rotMult = normalRot;}
                storage.stop();

            }
        }

        if(storage.check4() && !TeleopsStarter.prepareShoot && gm1.right_bumper) storage.takeFull();

    }

    public void resetStuff(){
        Shooter.manualRPM = 0;
        ShooterCalculator.goalPosition1.y -= ShooterCalculator.pos1Mod;
        ShooterCalculator.pos1Mod = 0;
        ShooterCalculator.goalPosition2.y -= ShooterCalculator.pos2Mod;
        ShooterCalculator.pos2Mod = 0;
    }

    public void update()
    {

        ActionIntake();

        if(gm1.cross && gm1.cross != prevgm1.cross){
            Localizer.setPosition(new SparkFunOTOS.Pose2D(0,0,0));
            Chassis.kinematics.resetHoldHeading();
            resetStuff();

        }


        if(prevgm1.square != gm1.square && gm1.square){
            TeleopsStarter.speedMult = normalSpeed;
            TeleopsStarter.rotMult = normalRot;
            if(TeleopsStarter.prepareShoot){

                storage.lockPuta();
                TeleopsStarter.prepareShoot = false;
                shooter.Pitch.setAngle(Storage.blockPos);
                shooter.setPowerEquilibrated(0.61);
            }else{
                storage.unlockPuta();
                TeleopsStarter.prepareShoot = true;
            }


        }

        if(gm2.square &&gm2.square!=prevgm2.square){

            PinpointDown = !PinpointDown;
        }

        if(gm2.left_bumper && gm2.left_bumper!=prevgm2.left_bumper){
            Shooter.manualRPM+=25;
        }
        if(gm2.left_bumper && gm2.left_bumper!=prevgm2.left_bumper){
            Shooter.manualRPM-=25;
        }

        if(gm2.dpad_left &&gm2.dpad_left!=prevgm2.dpad_left){
            Storage.upPos -= 5;
            Storage.downPos -= 5;
        }

        if(gm2.dpad_right &&gm2.dpad_right!=prevgm2.dpad_right){
            Storage.upPos += 5;
            Storage.downPos += 5;
        }
        if(gm2.circle && gm2.circle != prevgm2.circle){
            storage.lockPuta();
            TeleopsStarter.prepareShoot = false;
            shooter.setPowerEquilibrated(0);
            shooter.Pitch.setAngle(Storage.blockPos);
        }

        if(gm2.dpad_up && gm2.dpad_up!= prevgm2.dpad_up){
            ShooterCalculator.goalPosition1.y -= 10;
            ShooterCalculator.pos1Mod -=10;
            updateGoalPos();
        }
        if(gm2.dpad_down && gm2.dpad_down!= prevgm2.dpad_down){
            ShooterCalculator.goalPosition1.y += 10;
            ShooterCalculator.pos1Mod +=10;
            updateGoalPos();
        }
        if(gm2.triangle && gm2.triangle!= prevgm2.triangle){
            ShooterCalculator.goalPosition2.y -= 10;
            ShooterCalculator.pos2Mod -=10;
            updateGoalPos();
        }
        if(gm2.cross && gm2.cross!= prevgm2.cross){
            ShooterCalculator.goalPosition2.y += 10;
            ShooterCalculator.pos2Mod +=10;
            updateGoalPos();
        }




        //tasks.update();


    }

    public static void updateGoalPos(){
        if(ShooterCalculator.usedPos1){
            Turret.goalPosition = ShooterCalculator.goalPosition1;
        }

        if(!ShooterCalculator.usedPos1){
            Turret.goalPosition = ShooterCalculator.goalPosition2;
        }
    }


}
