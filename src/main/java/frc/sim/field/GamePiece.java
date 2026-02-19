package frc.sim.field;

import edu.wpi.first.math.geometry.Translation3d;

public interface GamePiece extends FieldItem {

    Translation3d getVelocity();
    Translation3d getAcceleration();
}
