package org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences;

import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Scheduler;
import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Task;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Chassis;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Storage;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Turret;

public class ShootSequences {

    public static Scheduler ShootSequence(Storage storage){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Turret.updateTurret = true; Chassis.StopRotation(false); storage.stop();
                    }

                    @Override
                    protected boolean Conditions() {
                        return true;
                    }
                })
                .waitSeconds(0.2)
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        storage.unlockPuta();
                    }

                    @Override
                    protected boolean Conditions() {
                        return true;
                    }
                })
                .waitSeconds(0.8)
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        storage.takeIn(storage.transferSpeed);
                    }

                    @Override
                    protected boolean Conditions() {
                        return true;
                    }
                })
                .waitSeconds(1)
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        storage.stop();
                        storage.lockPuta();
                        Turret.updateTurret = false;
                    }

                    @Override
                    protected boolean Conditions() {
                        return true;
                    }
                });
    }

}
