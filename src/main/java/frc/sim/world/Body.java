package frc.sim.world;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.measure.Force;

public interface Body {

    String getName();

    void listenForCollisions(CollisionHandler handler);

    Translation3d getPosition();
    void setPosition(Translation3d translation);
    Rotation3d getRotation();
    void setRotation(Rotation3d rotation);

    Pose3d getPose();
    void setPose(Pose3d pose);

    void applyForce(Force magnitude); // TODO: COMPLETE, what params

    Body copyTo(World newWorld);
    void remove();
}
