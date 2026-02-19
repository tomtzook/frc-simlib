package frc.sim.world.shapes;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public class Sphere extends Shape {

    private Distance radius = Units.Meters.zero();

    public Sphere(String name, Transform3d position) {
        super(name, position);
    }

    public Sphere() {
        super();
    }

    @Override
    public Sphere setName(String name) {
        super.setName(name);
        return this;
    }

    @Override
    public Sphere setPosition(Transform3d position) {
        super.setPosition(position);
        return this;
    }

    public Distance getRadius() {
        return radius;
    }

    public Sphere setRadius(Distance radius) {
        this.radius = radius;
        return this;
    }
}
