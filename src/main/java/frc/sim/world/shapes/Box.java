package frc.sim.world.shapes;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public class Box extends Shape {

    private Distance lengthX = Units.Meters.zero();
    private Distance lengthY = Units.Meters.zero();
    private Distance lengthZ = Units.Meters.zero();

    public Box(String name, Transform3d position) {
        super(name, position);
    }

    public Box() {
        super();
    }

    @Override
    public Box setName(String name) {
        super.setName(name);
        return this;
    }

    @Override
    public Box setPosition(Transform3d position) {
        super.setPosition(position);
        return this;
    }

    public Distance getLengthX() {
        return lengthX;
    }

    public Box setLengthX(Distance lengthX) {
        this.lengthX = lengthX;
        return this;
    }

    public Box setLengthX(double lengthXMeters) {
        this.lengthX = Units.Meters.of(lengthXMeters);
        return this;
    }

    public Distance getLengthY() {
        return lengthY;
    }

    public Box setLengthY(Distance lengthY) {
        this.lengthY = lengthY;
        return this;
    }

    public Box setLengthY(double lengthYMeters) {
        this.lengthY = Units.Meters.of(lengthYMeters);
        return this;
    }

    public Distance getLengthZ() {
        return lengthZ;
    }

    public Box setLengthZ(Distance lengthZ) {
        this.lengthZ = lengthZ;
        return this;
    }

    public Box setLengthZ(double lengthZMeters) {
        this.lengthZ = Units.Meters.of(lengthZMeters);
        return this;
    }
}
