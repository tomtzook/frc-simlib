package frc.sim.devices;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class TalonFXMotorGroupSim implements MotorSim {

    private final TalonFXMotorSim[] sims;
    private final DCMotor attachedMotor;

    public TalonFXMotorGroupSim(TalonFXMotorSim[] sims, DCMotor attachedMotor) {
        this.sims = sims;
        this.attachedMotor = attachedMotor;
    }

    @Override
    public DCMotor getAttachedMotor() {
        return attachedMotor;
    }

    @Override
    public void setInverted(boolean inverted) {
        for (TalonFXMotorSim sim : sims) {
            sim.setInverted(inverted);
        }
    }

    @Override
    public Voltage updateOutput(Voltage busVoltage) {
        MutVoltage totalOutput = Units.Volts.mutable(0);
        for (TalonFXMotorSim sim : sims) {
            totalOutput.mut_plus(sim.updateOutput(busVoltage));
        }

        return totalOutput.copy();
    }

    @Override
    public void updateState(Voltage busVoltage, Time dt, Angle position, AngularVelocity velocity, AngularAcceleration acceleration) {
        for (TalonFXMotorSim sim : sims) {
            sim.updateState(busVoltage, dt, position, velocity, acceleration);
        }
    }

    @Override
    public void setState(Angle position, AngularVelocity velocity, AngularAcceleration acceleration) {
        for (TalonFXMotorSim sim : sims) {
            sim.setState(position, velocity, acceleration);
        }
    }

    @Override
    public void setLimitSwitchState(boolean forwardPressed, boolean reversedPressed) {
        for (TalonFXMotorSim sim : sims) {
            sim.setLimitSwitchState(forwardPressed, reversedPressed);
        }
    }
}
