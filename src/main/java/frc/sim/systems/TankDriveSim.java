package frc.sim.systems;

import edu.wpi.first.math.MatBuilder;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NTSendable;
import edu.wpi.first.networktables.NTSendableBuilder;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import frc.sim.Helpers;
import frc.sim.MathUtil;
import frc.sim.devices.GyroSim;
import frc.sim.devices.MotorSim;

public class TankDriveSim implements SystemSim<TankDriveSim.State>, NTSendable {

    public static class Config {

        public final double motorToWheelGearRatio;
        public final double momentOfInertiaJkgMSquared;
        public final double weightKg;
        public final double wheelRadiusMeters;
        public final double trackWidthMeters;

        public Config(double motorToWheelGearRatio, double momentOfInertiaJkgMSquared, double weightKg, double wheelRadiusMeters, double trackWidthMeters) {
            this.motorToWheelGearRatio = motorToWheelGearRatio;
            this.momentOfInertiaJkgMSquared = momentOfInertiaJkgMSquared;
            this.weightKg = weightKg;
            this.wheelRadiusMeters = wheelRadiusMeters;
            this.trackWidthMeters = trackWidthMeters;
        }
    }

    public static class State {

        public final double leftPositionMeters;
        public final double rightPositionMeters;
        public final Rotation2d rotation;

        public State(double leftPositionMeters, double rightPositionMeters, Rotation2d rotation) {
            this.leftPositionMeters = leftPositionMeters;
            this.rightPositionMeters = rightPositionMeters;
            this.rotation = rotation;
        }
    }

    private final MotorSim leftMotor;
    private final MotorSim rightMotor;
    private final GyroSim gyro;

    private final Config config;
    private final DifferentialDrivetrainSim sim;

    private final Field2d field;

    private boolean canSendEntries;
    private DoublePublisher leftPositionEntryPub;
    private DoublePublisher leftVelocityEntryPub;
    private DoublePublisher rightPositionEntryPub;
    private DoublePublisher rightVelocityEntryPub;
    private DoublePublisher gyroYawEntryPub;

    public TankDriveSim(MotorSim leftMotor,
                        MotorSim rightMotor,
                        GyroSim gyro,
                        Config config) {
        this.leftMotor = leftMotor;
        this.rightMotor = rightMotor;
        this.gyro = gyro;
        this.config = config;

        assert Helpers.areMotorsSame(leftMotor.getAttachedMotor(), rightMotor.getAttachedMotor());
        sim = new DifferentialDrivetrainSim(
                leftMotor.getAttachedMotor(),
                config.motorToWheelGearRatio,
                config.momentOfInertiaJkgMSquared,
                config.weightKg,
                config.wheelRadiusMeters,
                config.trackWidthMeters,
                // [x, y, heading, left velocity, right velocity, left distance, right distance]
                MatBuilder.fill(Nat.N7(), Nat.N1(), 0, 0, 0, 0, 0, 0, 0)
        );

        field = new Field2d();

        leftMotor.setState(Units.Degrees.zero(), Units.DegreesPerSecond.zero(), Units.DegreesPerSecondPerSecond.zero());
        rightMotor.setState(Units.Degrees.zero(), Units.DegreesPerSecond.zero(), Units.DegreesPerSecondPerSecond.zero());
        gyro.setYaw(Units.Degrees.zero());
    }

    @Override
    public SystemOutput<TankDriveSim.State> update(Voltage busVoltage, Time dt) {
        double dtSeconds = dt.in(Units.Second);

        Voltage leftFrontOutput = leftMotor.updateOutput(busVoltage);
        Voltage rightFrontOutput = rightMotor.updateOutput(busVoltage);

        double leftOutput = leftFrontOutput.in(Units.Volts);
        double rightOutput = rightFrontOutput.in(Units.Volts);
        sim.setInputs(leftOutput, rightOutput);
        sim.update(dtSeconds);

        Angle leftPosition = MathUtil.positionMetersToRotorPosition(sim.getLeftPositionMeters(), config.motorToWheelGearRatio, config.wheelRadiusMeters);
        AngularVelocity leftVelocity = MathUtil.velocityMpsToRotorVelocity(sim.getLeftVelocityMetersPerSecond(), config.motorToWheelGearRatio, config.wheelRadiusMeters);
        AngularAcceleration leftAcceleration = Units.RotationsPerSecondPerSecond.zero();
        leftMotor.updateState(busVoltage, dt, leftPosition, leftVelocity, leftAcceleration);

        Angle rightPosition = MathUtil.positionMetersToRotorPosition(sim.getRightPositionMeters(), config.motorToWheelGearRatio, config.wheelRadiusMeters);
        AngularVelocity rightVelocity = MathUtil.velocityMpsToRotorVelocity(sim.getRightVelocityMetersPerSecond(), config.motorToWheelGearRatio, config.wheelRadiusMeters);
        AngularAcceleration rightAcceleration = Units.RotationsPerSecondPerSecond.zero();
        rightMotor.updateState(busVoltage, dt, rightPosition, rightVelocity, rightAcceleration);

        Angle gyroYaw = Units.Degrees.of(sim.getHeading().getDegrees());
        gyro.setYaw(gyroYaw);

        field.setRobotPose(sim.getPose());

        if (canSendEntries) {
            leftPositionEntryPub.set(sim.getLeftPositionMeters());
            leftVelocityEntryPub.set(sim.getLeftVelocityMetersPerSecond());
            rightPositionEntryPub.set(sim.getRightPositionMeters());
            rightVelocityEntryPub.set(sim.getRightVelocityMetersPerSecond());
            gyroYawEntryPub.set(sim.getHeading().getDegrees());
        }

        return new SystemOutput<>(
                new State(sim.getLeftPositionMeters(), sim.getRightPositionMeters(), sim.getHeading()),
                Units.Amps.of(sim.getCurrentDrawAmps())
        );
    }

    @Override
    public void initSendable(NTSendableBuilder builder) {
        NetworkTable table = builder.getTable().getSubTable("Values");
        NetworkTable leftTable = table.getSubTable("Left");
        NetworkTable rightTable = table.getSubTable("Right");

        leftPositionEntryPub = leftTable.getDoubleTopic("PositionMeters").publish();
        leftVelocityEntryPub = leftTable.getDoubleTopic("VelocityMps").publish();
        rightPositionEntryPub = rightTable.getDoubleTopic("PositionMeters").publish();
        rightVelocityEntryPub = rightTable.getDoubleTopic("VelocityMps").publish();
        gyroYawEntryPub = table.getDoubleTopic("YawDegrees").publish();
        canSendEntries = true;

        field.initSendable(builder);
    }
}
