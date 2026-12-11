package org.firstinspires.ftc.teamcode.Biobuzz.Autonomous;

import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.MoveCustom;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.MoveLeftFlower;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.MoveLeftThrough;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.MoveLeftThroughRotation;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.MoveRightFlower;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.MoveRightThrough;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.MoveRightThroughRotation;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.ParkLeft;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences.ParkRight;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.OtherSequences.WaitSequence;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.ShootSequences.ShootSequence;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.TakeSequences.ShootLeftFlowerSequence;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.TakeSequences.TakeGarden;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.TakeSequences.TakeLeftFlowerSequence;
import static org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.TakeSequences.TakeRightFlowerSequence;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Scheduler;
import org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.MoveSequences;
import org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences.ShootSequences;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Chassis;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Localizer;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.RobotInitializers;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Shooter;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Storage;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Turret;
import org.firstinspires.ftc.teamcode.Biobuzz.Teleops.TeleopsStarter;

@Autonomous(name = "-A1")
public class Auto1 extends LinearOpMode {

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
        Localizer.Reset();

        tasks.AddAnotherScheduler(WaitSequence(1))
                .AddAnotherScheduler(ShootSequence(storage))
                .AddAnotherScheduler(TakeGarden(storage))
                //.AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(300,-490,Math.toRadians(90)), 100, 5, false))
                //.AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(2400, -510, Math.toRadians(90)), 100))
                .AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(1250,150,Math.toRadians(90)), 300, false))
                .AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(2500, 150, Math.toRadians(90)), 300, false))
                .AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(2900,-230,Math.toRadians(0)), 300, false))
                .AddAnotherScheduler(ShootLeftFlowerSequence(storage))
                //.AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(2400, -550, Math.toRadians(-90)), 100, 5, false))
                //.AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(200,-565,Math.toRadians(-90)), 400))
                .AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(2900,-230,Math.toRadians(0)), 300, false))
                .AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(2500, 150, Math.toRadians(0)), 300, false))
                .AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(1250,150,Math.toRadians(0)), 300, false))
                .AddAnotherScheduler(MoveRightFlower())
                .AddAnotherScheduler(TakeRightFlowerSequence(storage))
                .AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(1250,150,Math.toRadians(90)), 300, false))
                .AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(2500, 150, Math.toRadians(90)), 300, false))
                .AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(2900,-230,Math.toRadians(0)), 300, false))
                .AddAnotherScheduler(ShootSequence(storage))
                .AddAnotherScheduler(ParkRight());
        Chassis.inAuto = true;
        Chassis.slowAuto = false;
        Turret.updateTurret = true;
        failsafe = false;
        TeleopsStarter.resetPosition = new SparkFunOTOS.Pose2D(0, 0, 0);
        while(opModeInInit()){
            Localizer.Update();
            telemetry.addData("Loc", Localizer.getCurrentPosition());
            telemetry.update();
            RobotInitializers.clearCache();

        }

        waitForStart();
        //timer.reset();
        RobotInitializers.enable();



        while(opModeIsActive()){
            tasks.update();

            Localizer.Update();
            Chassis.Update();
            turret.updateTurret(Localizer.getCurrentPosition());
            shooter.UpdateTurretAndPitch();
            shooter.updateFlyWheelSpeed();
            RobotInitializers.clearCache(false);
            /*
            if(30.0 - timer.seconds() < 3 && !failsafe){
                failsafe = true;
                tasks.clear();
                tasks.AddAnotherScheduler(MoveCustom(new SparkFunOTOS.Pose2D(2850,680,0), 50));
            }
            */

        }

    }

}
