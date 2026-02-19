package frc.sim.world;

import edu.wpi.first.units.measure.Time;

public interface World {

    BodyBuilder addBody();

    void update(Time dt);
}
