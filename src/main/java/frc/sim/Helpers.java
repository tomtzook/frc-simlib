package frc.sim;

import edu.wpi.first.math.system.plant.DCMotor;

public class Helpers {

    private Helpers() {}

    public static boolean areMotorsSame(DCMotor one, DCMotor two) {
        return one.freeSpeedRadPerSec == two.freeSpeedRadPerSec &&
                one.freeCurrentAmps == two.freeCurrentAmps &&
                one.KtNMPerAmp == two.KtNMPerAmp &&
                one.rOhms == two.rOhms &&
                one.KvRadPerSecPerVolt == two.KvRadPerSecPerVolt &&
                one.stallCurrentAmps == two.stallCurrentAmps &&
                one.stallTorqueNewtonMeters == two.stallTorqueNewtonMeters;
    }
}
