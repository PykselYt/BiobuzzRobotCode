package org.firstinspires.ftc.teamcode.Biobuzz.Autonomous.Sequences;

import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Scheduler;
import org.firstinspires.ftc.teamcode.Biobuzz.ActionsCommandLineImplementation.Task;
import org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents.Storage;

public class OtherSequences {

    public static Scheduler WaitSequence(double time){
        return new Scheduler()
                .waitSeconds(time);
    }
}
