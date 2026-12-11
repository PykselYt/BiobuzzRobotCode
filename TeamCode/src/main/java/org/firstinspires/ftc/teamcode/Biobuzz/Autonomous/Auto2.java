package org.firstinspires.ftc.teamcode.Biobuzz.Autonomous;

import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.MoveCustom;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.MoveRightFlower;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.ParkLeft;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.ParkRight;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.OtherSequences.WaitSequence;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.ShootSequences.ShootSequence;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.TakeSequences.ShootLeftFlowerSequence;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.TakeSequences.TakeGarden;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.TakeSequences.TakeRightFlowerSequence;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Scheduler;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Chassis;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Localizer;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.RobotInitializers;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Shooter;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Storage;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Turret;
import org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter;


@Autonomous(name = "-A2")
public class Auto2 extends LinearOpMode {



    Scheduler tasks;
    public static Storage storage;
    public static Shooter shooter;
    public static Turret turret;

    public static ElapsedTime timer = new ElapsedTime();
    public static boolean failsafe = false;

    public void runOpMode() throws InterruptedException{

        RobotInitializers.InitializeFull(hardwareMap);

        tasks = new Scheduler();
        storage = new Storage();
        shooter = new Shooter();
        turret = new Turret();
        Chassis.setTargetPosition(new SparkFunOTOS.Pose2D(0,0,0));

        tasks.AddAnotherScheduler(WaitSequence(1))
                //.AddAnotherScheduler(ShootSequence(storage))
                .AddAnotherScheduler(ParkRight());
        Chassis.inAuto = true;
        Chassis.slowAuto = false;
        Turret.updateTurret = true;
        failsafe = false;
        TeleopsStarter.resetPosition = new SparkFunOTOS.Pose2D(0, 0, 0);
        Localizer.setPosition(new SparkFunOTOS.Pose2D(3246, 196, 0));
        while(opModeInInit()){
            RobotInitializers.Dashtelemetry.addData("loc", Localizer.getCurrentPosition());
            RobotInitializers.clearCache(true);
        }

        waitForStart();
        RobotInitializers.enable();



        while(opModeIsActive()){
            tasks.update();

            Localizer.Update();
            Chassis.Update();
            turret.updateTurret(Localizer.getCurrentPosition());
            shooter.UpdateTurretAndPitch();
            shooter.updateFlyWheelSpeed();
            RobotInitializers.clearCache(false);

        }

    }

}
