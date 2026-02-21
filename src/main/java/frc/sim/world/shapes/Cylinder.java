package frc.sim.world.shapes;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.measure.Distance;

public class Cylinder extends Shape {

    private final Distance radius;
    private final Distance length;

    public Cylinder(String name, Transform3d position, Distance radius, Distance length) {
        super(name, position);
        this.radius = radius;
        this.length = length;
    }

    public Distance getRadius() {
        return radius;
    }

    public Distance getLength() {
        return length;
    }
}
