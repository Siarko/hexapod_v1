package pl.siarko.di;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class ObjectManagerTest {

    public static class Engine {
    }

    public static class Car {
        @AutoDependency
        Engine engine;
    }

    public static class Garage {
        public final Car car;

        public Garage(Car car) {
            this.car = car;
        }
    }

    public static class Broken {
        public Broken() {
            throw new IllegalStateException("boom");
        }
    }

    public static class Ambiguous {
        public Ambiguous(String a) {
        }

        public Ambiguous(Integer b) {
        }
    }

    public static class HasBrokenDependency {
        @AutoDependency
        Broken broken;
    }

    /** Like HexLeg and its LegLimitsRenderer: a new child per parent, given its parent */
    public static class Wheel {
        public final Axle parent;

        public Wheel(Axle parent) {
            this.parent = parent;
        }
    }

    public static class Axle {
        @AutoDependency(instanceType = InstanceType.NEW, injectParent = true)
        Wheel wheel;
    }

    @Test
    void createMakesNewInstancesAndLeavesTheSingletonAlone() {
        ObjectManager om = new ObjectManager();
        Axle singleton = om.get(Axle.class);
        Axle a = om.create(Axle.class);
        Axle b = om.create(Axle.class);
        assertNotSame(a, b);
        assertSame(singleton, om.get(Axle.class));
    }

    @Test
    void injectParentGivesEachChildItsOwnParent() {
        ObjectManager om = new ObjectManager();
        Axle a = om.create(Axle.class);
        Axle b = om.create(Axle.class);
        assertSame(a, a.wheel.parent);
        assertSame(b, b.wheel.parent);
    }

    @Test
    void getReturnsSameInstance() {
        ObjectManager om = new ObjectManager();
        assertSame(om.get(Engine.class), om.get(Engine.class));
    }

    @Test
    void injectsAnnotatedFields() {
        ObjectManager om = new ObjectManager();
        Car car = om.get(Car.class);
        assertNotNull(car.engine);
        assertSame(om.get(Engine.class), car.engine);
    }

    @Test
    void injectsConstructorParameters() {
        ObjectManager om = new ObjectManager();
        Garage garage = om.get(Garage.class);
        assertSame(om.get(Car.class), garage.car);
    }

    @Test
    void boundObjectIsReturned() {
        ObjectManager om = new ObjectManager();
        Engine engine = new Engine();
        om.bindObject(Engine.class, engine);
        assertSame(engine, om.get(Engine.class));
    }

    @Test
    void constructorFailureReportsRealCause() {
        ObjectManager om = new ObjectManager();
        DependencyInjectionException e = assertThrows(DependencyInjectionException.class, () -> om.get(Broken.class));
        assertTrue(e.getMessage().contains(Broken.class.getName()));
        assertInstanceOf(IllegalStateException.class, e.getCause());
        assertEquals("boom", e.getCause().getMessage());
    }

    @Test
    void failingFieldDependencyIsNotSilentlyNull() {
        ObjectManager om = new ObjectManager();
        assertThrows(DependencyInjectionException.class, () -> om.get(HasBrokenDependency.class));
    }

    @Test
    void noSuitableConstructorThrows() {
        ObjectManager om = new ObjectManager();
        DependencyInjectionException e = assertThrows(DependencyInjectionException.class, () -> om.get(Ambiguous.class));
        assertTrue(e.getMessage().contains("no suitable constructor"));
    }
}
