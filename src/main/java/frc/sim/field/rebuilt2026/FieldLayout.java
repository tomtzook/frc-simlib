package frc.sim.field.rebuilt2026;

import edu.wpi.first.math.geometry.Translation3d;
import frc.sim.world.World;
import frc.sim.world.shapes.Cylinder;

public class FieldLayout {

    private static final double HUB_BLUE_CENTER_X = 4.69;
    private static final double HUB_BLUE_CENTER_Y = 4.0;
    private static final double HUB_HEIGHT = 2.642;
    private static final double HUB_DIAMETER = 1.372;

    public void load(World world) {
        world.addBody()
                .setName("hub_blue")
                .setPosition(new Translation3d(HUB_BLUE_CENTER_X - HUB_DIAMETER / 2, HUB_BLUE_CENTER_Y - HUB_DIAMETER / 2, 0))
                .addCylinder(new Cylinder()
                        .setName("perimeter")
                        .setRadius(HUB_DIAMETER / 2)
                        .setLength(HUB_HEIGHT))
                .build();
    }
}
