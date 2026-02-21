package frc.sim.world.shapes;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.measure.Distance;

public class Box extends Shape {

    private final Distance lengthX;
    private final Distance lengthY;
    private final Distance lengthZ;

    public Box(String name, Transform3d position, Distance lengthX, Distance lengthY, Distance lengthZ) {
        super(name, position);
        this.lengthX = lengthX;
        this.lengthY = lengthY;
        this.lengthZ = lengthZ;
    }

    public Distance getLengthX() {
        return lengthX;
    }

    public Distance getLengthY() {
        return lengthY;
    }

    public Distance getLengthZ() {
        return lengthZ;
    }
}
