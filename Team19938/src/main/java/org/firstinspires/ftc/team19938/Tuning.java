package org.firstinspires.ftc.team19938;

import com.pedropathing.tuning.autotune.Procedure;

import org.firstinspires.ftc.team19938.procedures.MecanumTuner;

public class Tuning {
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }
}
