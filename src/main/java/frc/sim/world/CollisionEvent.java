package frc.sim.world;

import frc.sim.world.shapes.Shape;

public class CollisionEvent {

    public final Body body;
    public final Shape shape;

    public CollisionEvent(Body body, Shape shape) {
        this.body = body;
        this.shape = shape;
    }
}
