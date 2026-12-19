package org.firstinspires.ftc.teamcode.hive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import org.firstinspires.ftc.teamcode.hive.Alliance;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Tag;

import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class HiveCellDetectorTest {
    private static final int RED_FAR = 31, RED_AUD = 35, BLUE_FAR = 43, BLUE_AUD = 39;

    /** A tag at a given height above the tiles and forward distance, for the current camera mount. */
    private static Tag at(int id, double heightIn, double forwardIn) {
        double p = Math.toRadians(HiveCellDetector.CAMERA_PITCH_DEG);
        double up = (heightIn - HiveCellDetector.CAMERA_HEIGHT_IN - forwardIn * Math.sin(p)) / Math.cos(p);
        return Tag.with3d(id, 0, up, forwardIn);
    }

    private static Tag high(int id) {
        return at(id, HiveCellDetector.raisedTagHeightIn(), 50);
    }

    private static Tag low(int id) {
        return at(id, HiveCellDetector.loweredTagHeightIn(), 40);
    }

    private static Cell decide(Tag... tags) {
        return HiveCellDetector.decide(Arrays.asList(tags), Alliance.RED);
    }

    private static final List<Tag> FAR_UP = Arrays.asList(high(RED_FAR), low(RED_AUD));
    private static final List<Tag> AUD_UP = Arrays.asList(low(RED_FAR), high(RED_AUD));
    private static final List<Tag> NONE = Collections.emptyList();

    private long frame;

    private void feed(HiveCellDetector d, List<Tag> tags, int times) {
        for (int i = 0; i < times; i++) {
            d.update(tags, Alliance.RED, ++frame);
        }
    }

    @Test
    public void tagHeightsMatchFieldCad() {
        assertEquals(49.787, HiveCellDetector.raisedTagHeightIn(), 0.01);
        assertEquals(35.518, HiveCellDetector.loweredTagHeightIn(), 0.01);
    }

    @Test
    public void bothVisibleHigherWins() {
        assertEquals(Cell.FAR, HiveCellDetector.decide(FAR_UP, Alliance.RED));
        assertEquals(Cell.AUDIENCE, HiveCellDetector.decide(AUD_UP, Alliance.RED));
    }

    @Test
    public void bothVisibleTooCloseIsUnknown() {
        assertEquals(Cell.UNKNOWN, decide(at(RED_FAR, 44, 40), at(RED_AUD, 40, 40)));
    }

    @Test
    public void heightBeatsTy() {
        Tag far = Tag.with3d(RED_FAR, -10, high(RED_FAR).upIn, high(RED_FAR).forwardIn);
        Tag aud = Tag.with3d(RED_AUD, 10, low(RED_AUD).upIn, low(RED_AUD).forwardIn);
        assertEquals(Cell.FAR, decide(far, aud));
    }

    @Test
    public void bothVisibleWithoutFull3dUsesTy() {
        boolean was = HiveCellDetector.ALLOW_TY_ONLY;
        try {
            HiveCellDetector.ALLOW_TY_ONLY = false;
            assertEquals(Cell.UNKNOWN, decide(Tag.angleOnly(RED_FAR, 10), Tag.angleOnly(RED_AUD, -2)));
            HiveCellDetector.ALLOW_TY_ONLY = true;
            assertEquals(Cell.FAR, decide(Tag.angleOnly(RED_FAR, 10), Tag.angleOnly(RED_AUD, -2)));
            assertEquals(Cell.AUDIENCE, decide(low(RED_FAR), Tag.angleOnly(RED_AUD, 12)));
            assertEquals(Cell.UNKNOWN, decide(Tag.angleOnly(RED_FAR, 3), Tag.angleOnly(RED_AUD, 1)));
        } finally {
            HiveCellDetector.ALLOW_TY_ONLY = was;
        }
    }

    @Test
    public void oneClusterUpOrDown() {
        assertEquals(Cell.FAR, decide(high(RED_FAR)));
        assertEquals(Cell.AUDIENCE, decide(low(RED_FAR)));
        assertEquals(Cell.AUDIENCE, decide(high(RED_AUD)));
        assertEquals(Cell.FAR, decide(low(RED_AUD)));
    }

    @Test
    public void oneClusterAmbiguousOrNoRangeIsUnknown() {
        assertEquals(Cell.UNKNOWN, decide(at(RED_FAR, 43, 40)));
        assertEquals(Cell.UNKNOWN, decide(Tag.angleOnly(RED_FAR, 20)));
        assertEquals(Cell.UNKNOWN, decide());
    }

    @Test
    public void otherAllianceIgnored() {
        assertEquals(Cell.UNKNOWN, decide(high(BLUE_FAR), low(BLUE_AUD)));
        assertEquals(Cell.AUDIENCE, decide(high(BLUE_FAR), low(RED_FAR)));
        assertEquals(Cell.FAR, HiveCellDetector.decide(Arrays.asList(high(BLUE_FAR), low(RED_FAR)), Alliance.BLUE));
        assertEquals(Cell.AUDIENCE, HiveCellDetector.decide(Arrays.asList(high(BLUE_AUD)), Alliance.BLUE));
    }

    @Test
    public void debounceNeedsConsecutiveNewFrames() {
        HiveCellDetector d = new HiveCellDetector();
        int n = HiveCellDetector.DEBOUNCE_FRAMES;
        feed(d, FAR_UP, n - 1);
        assertNull(d.farCellUp());
        feed(d, NONE, 1); // a blank frame breaks the streak
        feed(d, FAR_UP, n - 1);
        assertEquals(Cell.UNKNOWN, d.latched());
        feed(d, FAR_UP, 1);
        assertEquals(Boolean.TRUE, d.farCellUp());
        feed(d, AUD_UP, n - 1);
        feed(d, FAR_UP, 1);
        feed(d, AUD_UP, n - 1);
        assertEquals(Cell.FAR, d.latched());
        feed(d, AUD_UP, 1);
        assertEquals(Boolean.FALSE, d.farCellUp());
    }

    @Test
    public void repeatedFrameAndNoFrameAreNotCounted() {
        HiveCellDetector d = new HiveCellDetector();
        for (int i = 0; i < 50; i++) {
            d.update(FAR_UP, Alliance.RED, 7);
        }
        assertEquals(Cell.UNKNOWN, d.latched());
        feed(d, FAR_UP, HiveCellDetector.DEBOUNCE_FRAMES - 2);
        d.update(null, Alliance.RED, 0); // no frame: streak held
        feed(d, FAR_UP, 1);
        assertEquals(Cell.FAR, d.latched());
    }

    @Test
    public void latchKeptWhenTagsVanishAndClearedByReset() {
        HiveCellDetector d = new HiveCellDetector();
        feed(d, AUD_UP, HiveCellDetector.DEBOUNCE_FRAMES);
        feed(d, NONE, 100);
        d.update(null, Alliance.RED, 0);
        assertEquals(Cell.AUDIENCE, d.latched());
        d.reset();
        assertEquals(Cell.UNKNOWN, d.latched());
        assertNull(d.farCellUp());
    }

    @Test
    public void allianceChangeForgetsLatch() {
        HiveCellDetector d = new HiveCellDetector();
        feed(d, AUD_UP, HiveCellDetector.DEBOUNCE_FRAMES);
        d.update(null, Alliance.BLUE, 0);
        assertEquals(Cell.UNKNOWN, d.latched());
    }
}
