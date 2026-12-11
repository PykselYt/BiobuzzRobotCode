package org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences;

import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Scheduler;
import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Task;
import org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Locations;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Chassis;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Storage;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Turret;

public class TakeSequences {

    public static Scheduler TakeLeftFlowerSequence(Storage storage){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        storage.switchRamp(); Chassis.StopRotation(false);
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
                        Chassis.setTargetPosition(Locations.takeLeftFlower);
                        storage.takeIn(storage.transferSpeed);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(30);
                    }
                })
                .waitSeconds(1.2)
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetPosition(Locations.prepareLeftFlower);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(40);
                    }
                })
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        storage.switchRamp();
                        storage.stop();
                    }

                    @Override
                    protected boolean Conditions() {
                        return true;
                    }
                });
    }

    public static Scheduler ShootLeftFlowerSequence(Storage storage){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.StopRotation(false);
                        Chassis.setTargetPosition(Locations.prepareLeftFlower);
                        storage.switchRamp();
                        storage.stop();
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(50) && Chassis.IsHeadingDone(10);
                    }
                })
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.WaitAndPrepare(true);
                        Chassis.setTargetPosition(Locations.takeLeftFlower);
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
                        Chassis.WaitAndPrepare(false);
                        Turret.updateTurret = true;
                        storage.takeIn(storage.transferSpeed);
                        //Chassis.BadPID();

                    }

                    @Override
                    protected boolean Conditions() {
                        return true;
                    }
                })
                .waitSeconds(0.4)
                .DoingTaskUntilSeconds(1, new Task() {
                    @Override
                    protected void Actions() {
                        storage.unlockPuta();

                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(50);
                    }
                })
                .waitSeconds(2)
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetPosition(Locations.prepareLeftFlower);
                        //Chassis.GoodPID();
                        storage.lockPuta();
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(40);
                    }
                })
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        storage.switchRamp();
                        Turret.updateTurret = false;
                        storage.stop();
                    }

                    @Override
                    protected boolean Conditions() {
                        return true;
                    }
                });
    }

    public static Scheduler TakeRightFlowerSequence(Storage storage){
        return new Scheduler()
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.StopRotation(false);
                        storage.switchRamp();
                        Chassis.WaitAndPrepare(true);
                        Chassis.setTargetPosition(Locations.takeRightFlower);
                        //Chassis.BadPID();
                    }

                    @Override
                    protected boolean Conditions() {
                        return true;
                    }
                })
                .waitSeconds(0.2)
                .DoingTaskUntilSeconds(2, new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.WaitAndPrepare(false);
                        storage.takeIn(storage.transferSpeed);

                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(40);
                    }
                })
                .waitSeconds(1.2)
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetPosition(Locations.prepareRightFlower);
                        //Chassis.GoodPID();
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(40);
                    }
                })
                .waitSeconds(0.2)
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        storage.switchRamp();
                        storage.stop();
                        //storage.takeIn(storage.transferSpeed);
                        Turret.updateTurret = true;
                    }

                    @Override
                    protected boolean Conditions() {
                        return true;
                    }
                });
    }


    public static Scheduler TakeGarden(Storage storage){
        return new Scheduler()
                .DoingTaskUntilSeconds(2 ,new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.StopRotation(false);
                        //Chassis.SlowPids();
                        Chassis.setTargetPosition(Locations.prepareTakeGarden);

                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(50);
                    }
                })
                .DoingTaskUntilSeconds(1.5, new Task() {
                    @Override
                    protected void Actions() {
                        Chassis.setTargetPosition(Locations.takeGarden);
                        storage.takeIn(storage.transferSpeed);
                    }

                    @Override
                    protected boolean Conditions() {
                        return Chassis.IsPositionDone(30);
                    }
                })
                .waitSeconds(1)
                .addTask(new Task() {
                    @Override
                    protected void Actions() {
                        //storage.takeIn(0.5);
                        storage.stop();
                        //Chassis.NormalPids();
                    }

                    @Override
                    protected boolean Conditions() {
                        return true;
                    }
                });
    }

}
