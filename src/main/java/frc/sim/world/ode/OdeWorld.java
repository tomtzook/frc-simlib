package frc.sim.world.ode;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import frc.sim.world.BodyBuilder;
import frc.sim.world.CollisionEvent;
import frc.sim.world.World;
import org.ode4j.ode.DBody;
import org.ode4j.ode.DGeom;
import org.ode4j.ode.DSpace;
import org.ode4j.ode.DWorld;
import org.ode4j.ode.OdeHelper;

public class OdeWorld implements World {

    private static final CollideCallback COLLIDE_CALLBACK = new CollideCallback();

    private final DWorld world;
    private final DSpace space;

    public OdeWorld() {
        world = OdeHelper.createWorld();
        space = OdeHelper.createHashSpace();
    }

    @Override
    public BodyBuilder addBody() {
        DBody body = OdeHelper.createBody(world);
        return new OdeBodyBuilder(body, space);
    }

    @Override
    public void update(Time dt) {
        double dtSeconds = dt.in(Units.Second);
        world.quickStep(dtSeconds);
        OdeHelper.spaceCollide(space, null, COLLIDE_CALLBACK);
    }

    private static class CollideCallback implements DGeom.DNearCallback {

        @Override
        public void call(Object data, DGeom o1, DGeom o2) {
            Object d1 = o1.getBody().getData();
            if (!(d1 instanceof OdeBody)) {
                return;
            }

            Object d2 = o2.getBody().getData();
            if (!(d2 instanceof OdeBody)) {
                return;
            }

            OdeBody body1 = (OdeBody) d1;
            OdeBody body2 = (OdeBody) d2;

            d1 = o1.getData();
            d2 = o2.getData();

            String name1 = d1 instanceof String ? (String) d1 : null;
            String name2 = d2 instanceof String ? (String) d2 : null;

            // todo: responses to colliding
            CollisionEvent event = new CollisionEvent(body2, name1);
            body1.onCollision(event);
            event = new CollisionEvent(body1, name2);
            body2.onCollision(event);
        }
    }
}
