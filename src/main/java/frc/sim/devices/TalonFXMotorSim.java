package frc.sim.devices;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class TalonFXMotorSim implements MotorSim {

    private final TalonFXSimState sim;
    private final DCMotor attachedMotor;

    public TalonFXMotorSim(TalonFX motor, DCMotor attachedMotor) {
        sim = motor.getSimState();
        this.attachedMotor = attachedMotor;
    }

    @Override
    public DCMotor getAttachedMotor() {
        return attachedMotor;
    }

    @Override
    public void setInverted(boolean inverted) {
        sim.Orientation = inverted ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
    }

    @Override
    public Voltage updateOutput(Voltage busVoltage) {
        sim.setSupplyVoltage(busVoltage);
        return sim.getMotorVoltageMeasure();
    }

    @Override
    public void updateState(Voltage busVoltage, Time dt, Angle position, AngularVelocity velocity, AngularAcceleration acceleration) {
        sim.setRawRotorPosition(position);
        sim.setRotorVelocity(velocity);
        sim.setRotorAcceleration(acceleration);
    }

    @Override
    public void setState(Angle position, AngularVelocity velocity, AngularAcceleration acceleration) {
        sim.setRawRotorPosition(position);
        sim.setRotorVelocity(velocity);
        sim.setRotorAcceleration(acceleration);
    }

    @Override
    public void setLimitSwitchState(boolean forwardPressed, boolean reversedPressed) {
        sim.setForwardLimit(forwardPressed);
        sim.setReverseLimit(reversedPressed);
    }
}
