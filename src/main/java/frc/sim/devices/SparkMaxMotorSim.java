package frc.sim.devices;

import com.revrobotics.sim.SparkLimitSwitchSim;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class SparkMaxMotorSim implements MotorSim {

    private final SparkMax motor;
    private final DCMotor attachedMotor;

    private final SparkMaxSim sim;
    private final SparkLimitSwitchSim forwardSwitchSim;
    private final SparkLimitSwitchSim reverseSwitchSim;

    public SparkMaxMotorSim(SparkMax motor, DCMotor dcMotor) {
        this.motor = motor;
        this.attachedMotor = dcMotor;

        sim = new SparkMaxSim(motor, dcMotor);
        forwardSwitchSim = sim.getForwardLimitSwitchSim();
        reverseSwitchSim = sim.getReverseLimitSwitchSim();
    }

    @Override
    public DCMotor getAttachedMotor() {
        return attachedMotor;
    }

    @Override
    public void setInverted(boolean inverted) {
        // todo: support
    }

    @Override
    public Voltage updateOutput(Voltage busVoltage) {
        return busVoltage.times(sim.getAppliedOutput());
    }

    @Override
    public void updateState(Voltage busVoltage, Time dt, Angle position, AngularVelocity velocity, AngularAcceleration acceleration) {
        double busVoltageVolts = busVoltage.in(Units.Volts);
        double dtSeconds = dt.in(Units.Seconds);

        // spark sim expects the velocity in post conversion factor values
        double velocityConversionFactor = getVelocityConversionFactor();
        double velocityRpm = velocity.times(velocityConversionFactor).in(Units.RPM);

        sim.iterate(velocityRpm, busVoltageVolts, dtSeconds);
    }

    @Override
    public void setState(Angle position, AngularVelocity velocity, AngularAcceleration acceleration) {
        sim.setPosition(position.in(Units.Rotations) * getPositionConversionFactor());
        sim.setVelocity(velocity.in(Units.RPM) * getVelocityConversionFactor());
    }

    @Override
    public void setLimitSwitchState(boolean forwardPressed, boolean reversedPressed) {
        forwardSwitchSim.setPressed(forwardPressed);
        reverseSwitchSim.setPressed(reversedPressed);
    }

    private double getPositionConversionFactor() {
        // get user defined conversion factor so that no matter which factor is used, it will work
        if (motor.configAccessor.closedLoop.getFeedbackSensor()
                == FeedbackSensor.kAbsoluteEncoder) {
            return motor.configAccessor.absoluteEncoder.getPositionConversionFactor();
        } else {
            return motor.configAccessor.encoder.getPositionConversionFactor();
        }
    }

    private double getVelocityConversionFactor() {
        // get user defined conversion factor so that no matter which factor is used, it will work
        if (motor.configAccessor.closedLoop.getFeedbackSensor()
                == FeedbackSensor.kAbsoluteEncoder) {
            return motor.configAccessor.absoluteEncoder.getVelocityConversionFactor();
        } else {
            return motor.configAccessor.encoder.getVelocityConversionFactor();
        }
    }
}
