package frc.sim.field;

import edu.wpi.first.math.geometry.Pose3d;

public interface Robot {

    Pose3d getPosition();
    void setPosition(Pose3d pose);
}
