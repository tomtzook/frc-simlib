package frc.sim.world.shapes;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.measure.Distance;

public class Sphere extends Shape {

    private final Distance radius;

    public Sphere(String name, Transform3d position, Distance radius) {
        super(name, position);
        this.radius = radius;
    }

    public Distance getRadius() {
        return radius;
    }
}
