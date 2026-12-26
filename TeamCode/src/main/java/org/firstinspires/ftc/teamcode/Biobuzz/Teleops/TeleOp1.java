package org.firstinspires.ftc.teamcode.Biobuzz.Teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Chassis;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.RobotInitializers;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.ShooterCalculator;

@TeleOp(name = ".one")
public class TeleOp1 extends LinearOpMode {

    public boolean detected = false;

    @Override
    public void runOpMode() throws InterruptedException {
        TeleopsStarter opmode = new TeleopsStarter(hardwareMap, TEAM.RED);
        TeleopsStarter.team = TEAM.RED;


        while(opModeInInit()){
            TeleopsStarter.gm1.copy(gamepad1);
            TeleopsStarter.gm2.copy(gamepad2);
            opmode.InitUpdate();
        }

        waitForStart();
        RobotInitializers.enable();
        Chassis.inAuto = false;


        while (opModeIsActive()){

            TeleopsStarter.gm1.copy(gamepad1);
            TeleopsStarter.gm2.copy(gamepad2);
            opmode.update();
            if(TeleopsStarter.storage.check4()){
                if(!detected) {Vibrate(); detected = true;}
            }else{
                detected = false;
            }

        }
    }

    public void Vibrate(){
        gamepad1.rumble(1);
    }
}
