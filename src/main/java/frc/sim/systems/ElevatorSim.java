package frc.sim.systems;

import edu.wpi.first.networktables.BooleanPublisher;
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
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.sim.MathUtil;
import frc.sim.devices.MotorSim;

public class ElevatorSim implements SystemSim<ElevatorSim.State>, NTSendable {

    private static final double BASE_MECHANISM_ROOT_X = 0.3;
    private static final double BASE_MECHANISM_ROOT_HEIGHT = 0.2;
    private static final Color8Bit MECHANISM_COLOR_SWITCH_OFF = new Color8Bit(Color.kRed);
    private static final Color8Bit MECHANISM_COLOR_SWITCH_ON = new Color8Bit(Color.kGreen);

    public static class Config {

        public final double motorToDrumGearRatio;
        public final double carriageMassKg;
        public final double drumRadiusMeters;
        public final double minHeightMeters;
        public final double maxHeightMeters;

        public Config(double motorToDrumGearRatio, double carriageMassKg, double drumRadiusMeters, double minHeightMeters, double maxHeightMeters) {
            this.motorToDrumGearRatio = motorToDrumGearRatio;
            this.carriageMassKg = carriageMassKg;
            this.drumRadiusMeters = drumRadiusMeters;
            this.minHeightMeters = minHeightMeters;
            this.maxHeightMeters = maxHeightMeters;
        }
    }

    public static class State {

        public final double heightMeters;

        public State(double heightMeters) {
            this.heightMeters = heightMeters;
        }
    }

    private final MotorSim motor;
    private final Config config;
    private final edu.wpi.first.wpilibj.simulation.ElevatorSim sim;

    private final Mechanism2d mechanism;
    private final MechanismRoot2d mechanismCarriageRoot;
    private final MechanismLigament2d mechanismSwitchBottom;
    private final MechanismLigament2d mechanismSwitchTop;

    private boolean canSendEntries;
    private DoublePublisher positionEntryPub;
    private DoublePublisher velocityEntryPub;
    private BooleanPublisher hitBottomEntryPub;
    private BooleanPublisher hitTopEntryPub;

    public ElevatorSim(MotorSim motor, Config config) {
        this.motor = motor;
        this.config = config;

        sim = new edu.wpi.first.wpilibj.simulation.ElevatorSim(
                motor.getAttachedMotor(),
                config.motorToDrumGearRatio,
                config.carriageMassKg,
                config.drumRadiusMeters,
                config.minHeightMeters,
                config.maxHeightMeters,
                true,
                0
        );

        mechanism = new Mechanism2d(2, config.maxHeightMeters + 2);
        MechanismRoot2d mechanismRoot = mechanism.getRoot("base", BASE_MECHANISM_ROOT_X, BASE_MECHANISM_ROOT_HEIGHT);
        mechanismRoot.append(new MechanismLigament2d("shaft", config.maxHeightMeters + 0.05, 90, 10, new Color8Bit(Color.kPaleVioletRed)));
        mechanismRoot.append(new MechanismLigament2d("lineRight", 1.7, 0, 10, new Color8Bit(Color.kCyan)));
        mechanismRoot.append(new MechanismLigament2d("lineLeft", 0.7, 180, 10, new Color8Bit(Color.kCyan)));
        mechanismCarriageRoot = mechanism.getRoot("carriage", BASE_MECHANISM_ROOT_X, BASE_MECHANISM_ROOT_HEIGHT);
        mechanismCarriageRoot.append(new MechanismLigament2d("carriage", 0.3, 0, 7, new Color8Bit(Color.kPink)));
        mechanismSwitchBottom = mechanism.getRoot("bottomRoot", BASE_MECHANISM_ROOT_X - 0.1, BASE_MECHANISM_ROOT_HEIGHT + 0.1)
                .append(new MechanismLigament2d("switchBottom", 0.15, 180, 6, MECHANISM_COLOR_SWITCH_OFF));
        mechanismSwitchTop = mechanism.getRoot("topRoot", BASE_MECHANISM_ROOT_X - 0.1, BASE_MECHANISM_ROOT_HEIGHT + config.maxHeightMeters)
                .append(new MechanismLigament2d("switchTop", 0.15, 180, 6, MECHANISM_COLOR_SWITCH_OFF));

        motor.setState(Units.Degrees.zero(), Units.DegreesPerSecond.zero(), Units.DegreesPerSecondPerSecond.zero());
    }

    @Override
    public SystemOutput<State> update(Voltage busVoltage, Time dt) {
        double dtSeconds = dt.in(Units.Second);

        Voltage output = motor.updateOutput(busVoltage);
        sim.setInputVoltage(output.in(Units.Volts));
        sim.update(dtSeconds);

        double posMeters = sim.getPositionMeters();
        double velMps = sim.getVelocityMetersPerSecond();
        boolean atBottom = sim.hasHitLowerLimit();
        boolean atTop = sim.hasHitUpperLimit();

        Angle position = MathUtil.positionMetersToRotorPosition(posMeters, config.motorToDrumGearRatio, config.drumRadiusMeters);
        AngularVelocity velocity = MathUtil.velocityMpsToRotorVelocity(velMps, config.motorToDrumGearRatio, config.drumRadiusMeters);
        AngularAcceleration acceleration = Units.RotationsPerSecondPerSecond.zero();
        motor.updateState(busVoltage, dt, position, velocity, acceleration);

        //motor.setLimitSwitchState(atTop, atBottom);

        if (canSendEntries) {
            positionEntryPub.set(posMeters);
            velocityEntryPub.set(velMps);
            hitBottomEntryPub.set(atBottom);
            hitTopEntryPub.set(atTop);

            mechanismCarriageRoot.setPosition(BASE_MECHANISM_ROOT_X, BASE_MECHANISM_ROOT_HEIGHT + posMeters);
            mechanismSwitchBottom.setColor(atBottom ? MECHANISM_COLOR_SWITCH_ON : MECHANISM_COLOR_SWITCH_OFF);
            mechanismSwitchTop.setColor(atTop ? MECHANISM_COLOR_SWITCH_ON : MECHANISM_COLOR_SWITCH_OFF);
        }

        return new SystemOutput<>(
                new State(posMeters),
                Units.Amps.of(sim.getCurrentDrawAmps())
        );
    }

    @Override
    public void initSendable(NTSendableBuilder builder) {
        NetworkTable table = builder.getTable().getSubTable("Values");

        positionEntryPub = table.getDoubleTopic("PositionMeters").publish();
        velocityEntryPub = table.getDoubleTopic("VelocityMps").publish();
        hitBottomEntryPub = table.getBooleanTopic("HitBottom").publish();
        hitTopEntryPub = table.getBooleanTopic("HitTop").publish();
        canSendEntries = true;

        mechanism.initSendable(builder);
    }
}
