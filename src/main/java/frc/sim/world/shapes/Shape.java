package frc.sim.world.shapes;

import edu.wpi.first.math.geometry.Transform3d;

public class Shape {

    private String name;
    private Transform3d position;

    public Shape(String name, Transform3d position) {
        this.name = name;
        this.position = position;
    }

    public Shape() {
        this("", new Transform3d());
    }

    public String getName() {
        return name;
    }

    public Shape setName(String name) {
        this.name = name;
        return this;
    }

    public Transform3d getPosition() {
        return position;
    }

    public Shape setPosition(Transform3d position) {
        this.position = position;
        return this;
    }
}
