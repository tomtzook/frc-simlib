package frc.sim.world.shapes;

import edu.wpi.first.math.geometry.Transform3d;

public class Shape {

    private final String name;
    private final Transform3d position;

    public Shape(String name, Transform3d position) {
        this.name = name;
        this.position = position;
    }

    public String getName() {
        return name;
    }

    public Transform3d getPosition() {
        return position;
    }
}
