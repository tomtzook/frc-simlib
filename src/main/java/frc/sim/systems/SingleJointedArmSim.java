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

public class SingleJointedArmSim implements SystemSim<SingleJointedArmSim.State>, NTSendable {

    private static final double BASE_MECHANISM_ROOT_X = 0.3;
    private static final double BASE_MECHANISM_ROOT_HEIGHT = 0.2;
    private static final Color8Bit MECHANISM_COLOR_SWITCH_OFF = new Color8Bit(Color.kRed);
    private static final Color8Bit MECHANISM_COLOR_SWITCH_ON = new Color8Bit(Color.kGreen);

    public static class Config {

        public final double motorToShaftGearRatio;
        public final double momentOfInertiaJkgMs;
        public final double armLengthMeters;
        public final double minAngleDegrees;
        public final double maxAngleDegrees;

        public Config(double motorToShaftGearRatio, double momentOfInertiaJkgMs, double armLengthMeters, double minAngleDegrees, double maxAngleDegrees) {
            this.motorToShaftGearRatio = motorToShaftGearRatio;
            this.momentOfInertiaJkgMs = momentOfInertiaJkgMs;
            this.armLengthMeters = armLengthMeters;
            this.minAngleDegrees = minAngleDegrees;
            this.maxAngleDegrees = maxAngleDegrees;
        }
    }

    public static class State {

        public final double angleDegrees;

        public State(double angleDegrees) {
            this.angleDegrees = angleDegrees;
        }
    }

    private final MotorSim motor;
    private final Config config;
    private final edu.wpi.first.wpilibj.simulation.SingleJointedArmSim sim;

    private final Mechanism2d mechanism;
    private final MechanismLigament2d mechanismArm;
    private final MechanismLigament2d mechanismSwitchBottom;
    private final MechanismLigament2d mechanismSwitchTop;

    private boolean canSendEntries;
    private DoublePublisher positionEntryPub;
    private DoublePublisher velocityEntryPub;
    private BooleanPublisher hitBottomEntryPub;
    private BooleanPublisher hitTopEntryPub;

    public SingleJointedArmSim(MotorSim motor, Config config) {
        this.motor = motor;
        this.config = config;

        sim = new edu.wpi.first.wpilibj.simulation.SingleJointedArmSim(
                motor.getAttachedMotor(),
                config.motorToShaftGearRatio,
                config.momentOfInertiaJkgMs,
                config.armLengthMeters,
                Math.toRadians(config.minAngleDegrees),
                Math.toRadians(config.maxAngleDegrees),
                true,
                0
        );

        mechanism = new Mechanism2d(2, 2);
        MechanismRoot2d mechanismRoot = mechanism.getRoot("base", BASE_MECHANISM_ROOT_X, BASE_MECHANISM_ROOT_HEIGHT);
        mechanismRoot.append(new MechanismLigament2d("lineRight", 1.7, 0, 10, new Color8Bit(Color.kCyan)));
        mechanismRoot.append(new MechanismLigament2d("lineLeft", 0.7, 180, 10, new Color8Bit(Color.kCyan)));
        MechanismRoot2d mechanismArmRoot = mechanism.getRoot("armBase", BASE_MECHANISM_ROOT_X, BASE_MECHANISM_ROOT_HEIGHT);
        mechanismArm = mechanismArmRoot.append(new MechanismLigament2d("arm", 0.3, 0, 7, new Color8Bit(Color.kPink)));
        mechanismSwitchBottom = mechanism.getRoot("bottomRoot", BASE_MECHANISM_ROOT_X - 0.1, BASE_MECHANISM_ROOT_HEIGHT + 0.1)
                .append(new MechanismLigament2d("switchBottom", 0.15, 180, 6, MECHANISM_COLOR_SWITCH_OFF));
        mechanismSwitchTop = mechanism.getRoot("topRoot", BASE_MECHANISM_ROOT_X - 0.1, BASE_MECHANISM_ROOT_HEIGHT + config.maxAngleDegrees)
                .append(new MechanismLigament2d("switchTop", 0.15, 180, 6, MECHANISM_COLOR_SWITCH_OFF));

        motor.setState(Units.Degrees.zero(), Units.DegreesPerSecond.zero(), Units.DegreesPerSecondPerSecond.zero());
    }

    @Override
    public SystemOutput<State> update(Voltage busVoltage, Time dt) {
        double dtSeconds = dt.in(Units.Second);

        Voltage output = motor.updateOutput(busVoltage);
        sim.setInputVoltage(output.in(Units.Volts));
        sim.update(dtSeconds);

        double posDegrees = Math.toDegrees(sim.getAngleRads());
        double velDps = Math.toDegrees(sim.getVelocityRadPerSec());
        boolean atBottom = sim.hasHitLowerLimit();
        boolean atTop = sim.hasHitUpperLimit();

        Angle position = MathUtil.positionDegreesToRotorPosition(posDegrees, config.motorToShaftGearRatio);
        AngularVelocity velocity = MathUtil.velocityDpsToRotorPosition(velDps, config.motorToShaftGearRatio);
        AngularAcceleration acceleration = Units.RotationsPerSecondPerSecond.zero();
        motor.updateState(busVoltage, dt, position, velocity, acceleration);

        motor.setLimitSwitchState(atTop, atBottom);

        if (canSendEntries) {
            positionEntryPub.set(posDegrees);
            velocityEntryPub.set(velDps);
            hitBottomEntryPub.set(atBottom);
            hitTopEntryPub.set(atTop);

            mechanismArm.setAngle(posDegrees);
            mechanismSwitchBottom.setColor(atBottom ? MECHANISM_COLOR_SWITCH_ON : MECHANISM_COLOR_SWITCH_OFF);
            mechanismSwitchTop.setColor(atTop ? MECHANISM_COLOR_SWITCH_ON : MECHANISM_COLOR_SWITCH_OFF);
        }

        return new SystemOutput<>(
                new State(posDegrees),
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
