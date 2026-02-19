package frc.sim.world;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.sim.world.shapes.Box;
import frc.sim.world.shapes.Cylinder;
import frc.sim.world.shapes.Sphere;

public interface BodyBuilder {

    BodyBuilder setName(String name);

    BodyBuilder setPosition(Translation3d position);
    BodyBuilder setRotation(Rotation3d rotation);

    BodyBuilder addBox(Box box);
    BodyBuilder addSphere(Sphere sphere);
    BodyBuilder addCylinder(Cylinder cylinder);

    Body build();
}
