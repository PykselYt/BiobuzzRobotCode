package org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;

import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Scheduler;
import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Task;
import org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Locations;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Chassis;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Storage;

public class MoveSequences {

    public static Scheduler MoveCustom(SparkFunOTOS.Pose2D pose, double error){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        if(Chassis.getTargetPosition().h == pose.h){
                            Chassis.StopRotation(true);
                        }else{
                            Chassis.StopRotation(false);
                        }
                        Chassis.setTargetPosition(pose);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(error);
                    }
                });
    }

    public static Scheduler MoveCustom(SparkFunOTOS.Pose2D pose, double error, boolean ok){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        if(ok){
                            Chassis.StopRotation(true);
                        }else{
                            Chassis.StopRotation(false);
                        }
                        Chassis.setTargetPosition(pose);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(error);
                    }
                });
    }

    public static Scheduler MoveCustom(SparkFunOTOS.Pose2D pose, double error, double angerr){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        if(Chassis.getTargetPosition().h == pose.h){
                            Chassis.StopRotation(true);
                        }else{
                            Chassis.StopRotation(false);
                        }
                        Chassis.setTargetPosition(pose);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(error) && Chassis.IsHeadingDone(angerr);
                    }
                });
    }

    public static Scheduler MoveCustom(SparkFunOTOS.Pose2D pose, double error, double angerr, boolean ok){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        if(ok){
                            Chassis.StopRotation(true);
                        }else{
                            Chassis.StopRotation(false);
                        }
                        Chassis.setTargetPosition(pose);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(error) && Chassis.IsHeadingDone(angerr);
                    }
                });
    }

    public static Scheduler MoveLeftThrough(){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetPosition(Locations.shootLeftPos); Chassis.StopRotation(false);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(50);
                    }
                });
    }

    public static Scheduler MoveLeftThroughRotation(){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetHeading(Math.toRadians(90)); Chassis.StopRotation(false);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsHeadingDone(10);
                    }
                })
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetPosition(Locations.shootLeftPos);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(50);
                    }
                });
    }

    public static Scheduler MoveRightThrough(){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetPosition(Locations.shootRightPos); Chassis.StopRotation(false);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(100);
                    }
                });
    }


    public static Scheduler MoveRightThroughRotation(){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetHeading(Math.toRadians(-90)); Chassis.StopRotation(false);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsHeadingDone(10);
                    }
                })
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetPosition(Locations.shootRightPos);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(100);
                    }
                });
    }

    public static Scheduler ParkLeft(){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetPosition(Locations.parkLeft); Chassis.StopRotation(false);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(50);
                    }
                });
    }

    public static Scheduler ParkRight(){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.StopRotation(false);
                        Chassis.setTargetPosition(new SparkFunOTOS.Pose2D(2200, 200, Math.toRadians(0)));
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(200);
                    }
                })
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetPosition(Locations.parkRight);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(50);
                    }
                });
    }

    public static Scheduler MoveLeftFlower(){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.StopRotation(false);
                        Chassis.setTargetPosition(Locations.prepareLeftFlower);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(30);
                    }
                });
    }

    public static Scheduler MoveRightFlower(){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.StopRotation(false);
                        Chassis.setTargetPosition(Locations.prepareRightFlower);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(50);
                    }
                });
    }

}
