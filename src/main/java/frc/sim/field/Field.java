package frc.sim.field;

import edu.wpi.first.units.measure.Time;
import frc.sim.world.World;

public class Field {

    private final World world;

    public Field(World world) {
        this.world = world;
    }

    public void update(Time dt) {
        world.update(dt);
    }
}
