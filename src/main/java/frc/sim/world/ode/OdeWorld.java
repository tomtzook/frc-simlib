package frc.sim.world.ode;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import frc.sim.world.BodyBuilder;
import frc.sim.world.CollisionEvent;
import frc.sim.world.World;
import frc.sim.world.shapes.Shape;
import org.ode4j.ode.DBody;
import org.ode4j.ode.DContact;
import org.ode4j.ode.DContactBuffer;
import org.ode4j.ode.DGeom;
import org.ode4j.ode.DJoint;
import org.ode4j.ode.DJointGroup;
import org.ode4j.ode.DSpace;
import org.ode4j.ode.DWorld;
import org.ode4j.ode.OdeConstants;
import org.ode4j.ode.OdeHelper;

import java.util.Collections;
import java.util.LinkedList;
import java.util.List;

public class OdeWorld implements World {

    private final DWorld world;
    private final DSpace space;
    private final DJointGroup contactGroup;
    private final CollideCallback collideCallback;
    private final List<OdeBody> bodies;

    public OdeWorld() {
        world = OdeHelper.createWorld();
        space = OdeHelper.createHashSpace();
        contactGroup = OdeHelper.createJointGroup();
        collideCallback = new CollideCallback(world, contactGroup);
        bodies = new LinkedList<>();
    }

    public List<OdeBody> getBodies() {
        return Collections.unmodifiableList(bodies);
    }

    public void addBody(OdeBody body) {
        bodies.add(body);
    }

    @Override
    public BodyBuilder addBody() {
        DBody body = OdeHelper.createBody(world);
        return new OdeBodyBuilder(this, body, space);
    }

    @Override
    public void update(Time dt) {
        double dtSeconds = dt.in(Units.Second);
        OdeHelper.spaceCollide(space, null, collideCallback);
        world.quickStep(dtSeconds);

        contactGroup.empty();
    }

    private static class CollideCallback implements DGeom.DNearCallback {

        private final DWorld world;
        private final DJointGroup contactGroup;

        private CollideCallback(DWorld world, DJointGroup contactGroup) {
            this.world = world;
            this.contactGroup = contactGroup;
        }

        @Override
        public void call(Object data, DGeom o1, DGeom o2) {
            DBody b1 = o1.getBody();
            DBody b2 = o2.getBody();

            if (b1 == null || b2 == null) {
                return;
            }

            if (OdeHelper.areConnected(b1, b2)) {
                return;
            }

            Object d1 = b1.getData();
            if (!(d1 instanceof OdeBody)) {
                return;
            }

            Object d2 = b2.getData();
            if (!(d2 instanceof OdeBody)) {
                return;
            }

            handleCollision(b1, o1, b2, o2);
            emitEvent((OdeBody) d1, o1, (OdeBody) d2, o2);
        }

        private void handleCollision(DBody b1, DGeom o1, DBody b2, DGeom o2) {
            DContactBuffer contacts = new DContactBuffer(8);
            int numContacts = OdeHelper.collide(o1, o2, 8, contacts.getGeomBuffer());

            for (int i = 0; i < numContacts; i++) {
                DContact contact = contacts.get(i);

                contact.surface.mode = OdeConstants.dContactBounce | OdeConstants.dContactSoftCFM;
                contact.surface.mu = 0.6;      // Friction (0 = ice, 100 = sandpaper)
                contact.surface.bounce = 0.2;  // Bounciness (0 = no bounce, 1 = superball)
                contact.surface.soft_cfm = 0.001; // Tiny bit of 'give' to prevent jitter

                DJoint cj = OdeHelper.createContactJoint(world, contactGroup, contact);
                cj.attach(b1, b2);
            }
        }

        private void emitEvent(OdeBody b1, DGeom o1, OdeBody b2, DGeom o2) {
            Object d1 = o1.getData();
            Object d2 = o2.getData();

            Shape shape1 = (Shape) d1;
            Shape shape2 = (Shape) d2;

            b1.onCollision(new CollisionEvent(b2, shape1));
            b2.onCollision(new CollisionEvent(b1, shape2));
        }
    }
}
