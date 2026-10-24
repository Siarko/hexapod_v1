package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

class LinkLagTest {

    @Test
    void lagIsTheDelayOverTheBestSeen() {
        LinkLag lag = new LinkLag();
        assertEquals(0, lag.getLagMs());
        lag.onSample(100_050, 1000);    // the clocks 99 s apart, 50 ms on the way
        assertEquals(0, lag.getLagMs());
        lag.onSample(100_120, 1100);    // 20 ms on the way: the new best
        assertEquals(0, lag.getLagMs());
        lag.onSample(103_220, 1200);    // a queue: 3 s later
        assertEquals(3000, lag.getLagMs());
        lag.onSample(100_340, 1300);    // caught up
        assertEquals(20, lag.getLagMs());
    }

    @Test
    void aRobotRestartStartsAgain() {
        LinkLag lag = new LinkLag();
        lag.onSample(10_000, 5000);
        lag.onSample(12_000, 6000);
        assertEquals(1000, lag.getLagMs());
        lag.onSample(50_000, 100);      // millis went back: rebooted
        assertEquals(0, lag.getLagMs());
    }
}
