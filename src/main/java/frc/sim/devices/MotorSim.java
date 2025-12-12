package frc.sim.devices;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public interface MotorSim {

    DCMotor getAttachedMotor();

    void setInverted(boolean inverted);

    Voltage updateOutput(Voltage busVoltage);

    void updateState(Voltage busVoltage, Time dt, Angle position, AngularVelocity velocity, AngularAcceleration acceleration);
    void setState(Angle position, AngularVelocity velocity, AngularAcceleration acceleration);
    void setLimitSwitchState(boolean forwardPressed, boolean reversedPressed);
}
