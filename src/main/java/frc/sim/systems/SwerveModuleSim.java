package frc.sim.systems;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.sim.MathUtil;
import frc.sim.devices.AbsEncoderSim;
import frc.sim.devices.MotorSim;

public class SwerveModuleSim implements SystemSim<SwerveModuleState> {

    public static class Config {

        public final double driveMomentOfInertia;
        public final double driveToWheelGearRatio;
        public final double driveWheelRadiusMeters;
        public final double steerMomentOfInertia;
        public final double steerToWheelGearRatio;

        public Config(double driveMomentOfInertia, double driveToWheelGearRatio, double driveWheelRadiusMeters, double steerMomentOfInertia, double steerToWheelGearRatio) {
            this.driveMomentOfInertia = driveMomentOfInertia;
            this.driveToWheelGearRatio = driveToWheelGearRatio;
            this.driveWheelRadiusMeters = driveWheelRadiusMeters;
            this.steerMomentOfInertia = steerMomentOfInertia;
            this.steerToWheelGearRatio = steerToWheelGearRatio;
        }
    }

    private final MotorSim driveMotor;
    private final MotorSim steerMotor;
    private final AbsEncoderSim absEncoder;
    private final Config config;

    private final DCMotorSim driveSim;
    private final DCMotorSim steerSim;

    public SwerveModuleSim(MotorSim driveMotor, MotorSim steerMotor, AbsEncoderSim absEncoder, Config config) {
        this.driveMotor = driveMotor;
        this.steerMotor = steerMotor;
        this.absEncoder = absEncoder;
        this.config = config;

        driveSim = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(
                        driveMotor.getAttachedMotor(),
                        config.driveMomentOfInertia,
                        config.driveToWheelGearRatio),
                driveMotor.getAttachedMotor()
        );
        steerSim = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(
                        steerMotor.getAttachedMotor(),
                        config.steerMomentOfInertia,
                        config.steerToWheelGearRatio),
                steerMotor.getAttachedMotor()
        );

        driveMotor.setState(Units.Degrees.zero(), Units.DegreesPerSecond.zero(), Units.DegreesPerSecondPerSecond.zero());
        steerMotor.setState(Units.Degrees.zero(), Units.DegreesPerSecond.zero(), Units.DegreesPerSecondPerSecond.zero());
    }

    @Override
    public SystemOutput<SwerveModuleState> update(Voltage busVoltage, Time dt) {
        double dtSeconds = dt.in(Units.Second);

        Voltage driveOutput = driveMotor.updateOutput(busVoltage);
        driveSim.setInputVoltage(driveOutput.in(Units.Volts));

        Voltage steerOutput = steerMotor.updateOutput(busVoltage);
        steerSim.setInputVoltage(steerOutput.in(Units.Volts));

        if (driveOutput.abs(Units.Volts) < 0.001) {
            driveSim.setState(driveSim.getAngularPositionRad(), 0);
        }
        if (steerOutput.abs(Units.Volts) < 0.001) {
            steerSim.setState(steerSim.getAngularPositionRad(), 0);
        }

        driveSim.update(dtSeconds);
        steerSim.update(dtSeconds);

        Angle drivePosition = Units.Rotations.of(driveSim.getAngularPositionRotations() * config.driveToWheelGearRatio);
        AngularVelocity driveVelocity = Units.RPM.of(driveSim.getAngularVelocityRPM() * config.driveToWheelGearRatio);
        AngularAcceleration driveAcceleration = Units.RotationsPerSecondPerSecond.zero();
        driveMotor.updateState(busVoltage, dt, drivePosition, driveVelocity, driveAcceleration);

        Angle steerPosition = Units.Rotations.of(steerSim.getAngularPositionRotations() * config.steerToWheelGearRatio);
        AngularVelocity steerVelocity = Units.RPM.of(steerSim.getAngularVelocityRPM() * config.steerToWheelGearRatio);
        AngularAcceleration steerAcceleration = Units.RotationsPerSecondPerSecond.zero();
        steerMotor.updateState(busVoltage, dt, steerPosition, steerVelocity, steerAcceleration);

        absEncoder.setPosition(steerSim.getAngularPosition());

        double driveVelocityMps = MathUtil.velocityRpmToVelocityMps(driveSim.getAngularVelocityRPM(), 1, config.driveWheelRadiusMeters);
        double steerPositionDegrees = MathUtil.positionRotationsToDegrees(steerSim.getAngularPositionRotations(), 1);
        return new SystemOutput<>(
                new SwerveModuleState(
                        driveVelocityMps,
                        Rotation2d.fromDegrees(steerPositionDegrees)
                ),
                Units.Amps.of(driveSim.getCurrentDrawAmps() + steerSim.getCurrentDrawAmps())
        );
    }
}
