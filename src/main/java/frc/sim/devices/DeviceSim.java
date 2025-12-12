package frc.sim.devices;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;

import java.lang.reflect.Array;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BiFunction;
import java.util.function.Function;

public class DeviceSim {

    private DeviceSim() {}

    public static MotorSim talonFx(TalonFX controller, DCMotor motor) {
        return new TalonFXMotorSim(controller, motor);
    }

    public static GroupBuilder<TalonFX, TalonFXMotorSim, TalonFXMotorGroupSim> talonFxGroup() {
        return new GroupBuilder<>(TalonFXMotorSim::new, TalonFXMotorGroupSim::new, TalonFXMotorSim.class);
    }

    public static MotorSim sparkMax(SparkMax controller, DCMotor motor) {
        return new SparkMaxMotorSim(controller, motor);
    }

    public static GroupBuilder<SparkMax, SparkMaxMotorSim, SparkMaxMotorGroupSim> sparkMaxGroup() {
        return new GroupBuilder<>(SparkMaxMotorSim::new, SparkMaxMotorGroupSim::new, SparkMaxMotorSim.class);
    }

    public static AbsEncoderSim canCoder(CANcoder encoder) {
        return new CanCoderEncoderSim(encoder);
    }

    public static GyroSim pigeonGyro(Pigeon2 gyro) {
        return new Pigeon2GyroSim(gyro);
    }

    public static class GroupBuilder<Controller, Sim extends MotorSim, Group> {

        private final BiFunction<Controller, DCMotor, Sim> simCreator;
        private final BiFunction<Sim[], DCMotor, Group> creator;
        private final Class<Sim> simClass;
        private final List<Sim> controllers;

        public GroupBuilder(BiFunction<Controller, DCMotor, Sim> simCreator,
                            BiFunction<Sim[], DCMotor, Group> creator,
                            Class<Sim> simClass) {
            this.simCreator = simCreator;
            this.creator = creator;
            this.simClass = simClass;

            controllers = new ArrayList<>();
        }

        public GroupBuilder<Controller, Sim, Group> add(Controller controller, DCMotor singularMotor, boolean inverted) {
            Sim sim = simCreator.apply(controller, singularMotor);
            sim.setInverted(inverted);
            controllers.add(sim);
            return this;
        }

        public GroupBuilder<Controller, Sim, Group> add(Controller controller, DCMotor singularMotor) {
            return add(controller, singularMotor, false);
        }

        public Group build(DCMotor motorAll) {
            //noinspection unchecked
            Sim[] sims = (Sim[]) Array.newInstance(simClass, controllers.size());
            sims = controllers.toArray(sims);

            return creator.apply(sims, motorAll);
        }
    }
}
