package frc.sim.world;

public class CollisionEvent {

    public final Body body;
    public final String shapeName;

    public CollisionEvent(Body body, String shapeName) {
        this.body = body;
        this.shapeName = shapeName;
    }
}
