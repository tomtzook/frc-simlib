package frc.sim.world.shapes;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public class Cylinder extends Shape {

    private Distance radius = Units.Meters.zero();
    private Distance length = Units.Meters.zero();

    public Cylinder(String name, Transform3d position) {
        super(name, position);
    }

    public Cylinder() {
        super();
    }

    @Override
    public Cylinder setName(String name) {
        super.setName(name);
        return this;
    }

    @Override
    public Cylinder setPosition(Transform3d position) {
        super.setPosition(position);
        return this;
    }

    public Distance getRadius() {
        return radius;
    }

    public Cylinder setRadius(Distance radius) {
        this.radius = radius;
        return this;
    }

    public Cylinder setRadius(double radiusMeters) {
        this.radius = Units.Meters.of(radiusMeters);
        return this;
    }

    public Distance getLength() {
        return length;
    }

    public Cylinder setLength(Distance length) {
        this.length = length;
        return this;
    }

    public Cylinder setLength(double lengthMeters) {
        this.length = Units.Meters.of(lengthMeters);
        return this;
    }
}
