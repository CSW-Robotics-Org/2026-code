package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Checks {@link HubTargeting} against the real 2026 field.
 *
 * <p>The ground truth is the official tag coordinates (2026-rebuilt-welded.json, WPILib 2026.2.1),
 * not the lookup table in HubTargeting. Each test builds a camera in the field, computes where the
 * Limelight WOULD report a tag, and checks that HubTargeting recovers the true HUB center. It does
 * this under both axis conventions Limelight's tag frame could be using, and with the camera rolled
 * 0 and +/-90 degrees (a sideways-mounted Limelight).
 */
class HubTargetingTest {

    /** {tag ID, field x (m), field y (m), layout yaw (deg)}. Layout yaw is the direction the tag faces. */
    private static final double[][] TAGS = {
        {2, 11.9154194, 4.6380400, 90.0},
        {3, 11.3118646, 4.3902376, 180.0},
        {4, 11.3118646, 4.0346376, 180.0},
        {5, 11.9154194, 3.4312352, -90.0},
        {8, 12.2710194, 3.4312352, -90.0},
        {9, 12.5191774, 3.6790376, 0.0},
        {10, 12.5191774, 4.0346376, 0.0},
        {11, 12.2710194, 4.6380400, 90.0},
        {18, 4.6256194, 3.4312352, -90.0},
        {19, 5.2291742, 3.6790376, 0.0},
        {20, 5.2291742, 4.0346376, 0.0},
        {21, 4.6256194, 4.6380400, 90.0},
        {24, 4.2700194, 4.6380400, 90.0},
        {25, 4.0218614, 4.3902376, 180.0},
        {26, 4.0218614, 4.0346376, 180.0},
        {27, 4.2700194, 3.4312352, -90.0},
    };

    private static final double TAG_HEIGHT_METERS = 1.12395;
    private static final double[] RED_HUB_XY = {11.91552, 4.03464};   // tags 2-11
    private static final double[] BLUE_HUB_XY = {4.62552, 4.03464};  // tags 18-27

    // ---- small vector helpers ----

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static double[] cross(double[] a, double[] b) {
        return new double[] {
            a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]
        };
    }

    private static double[] scale(double[] a, double k) {
        return new double[] {a[0] * k, a[1] * k, a[2] * k};
    }

    private static double[] add(double[] a, double[] b) {
        return new double[] {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
    }

    private static double[] sub(double[] a, double[] b) {
        return new double[] {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    }

    private static double[] unit(double[] a) {
        return scale(a, 1.0 / Math.sqrt(dot(a, a)));
    }

    // ---- synthetic Limelight ----

    /** A camera in the field. Axes follow the OpenCV camera convention: x right, y down, z forward. */
    private static final class Camera {
        final double[] position;
        final double[] right;
        final double[] down;
        final double[] forward;

        Camera(double[] position, double[] lookAt, double rollDegrees) {
            this.position = position;
            this.forward = unit(sub(lookAt, position));
            double[] worldUp = {0, 0, 1};
            double[] level = unit(cross(forward, worldUp));
            double[] up = cross(level, forward);
            double[] baseDown = scale(up, -1);
            double roll = Math.toRadians(rollDegrees);
            this.right = add(scale(level, Math.cos(roll)), scale(baseDown, Math.sin(roll)));
            this.down = add(scale(level, -Math.sin(roll)), scale(baseDown, Math.cos(roll)));
        }

        /** Writes a field-frame vector in this camera's axes. */
        double[] toCamera(double[] v) {
            return new double[] {dot(v, right), dot(v, down), dot(v, forward)};
        }
    }

    /**
     * What a Limelight would report for a tag: {x, y, z, rollDeg, pitchDeg, yawDeg} of the tag in the
     * camera's frame, given the tag's three axes in the field frame.
     */
    private static double[] limelightTagPose(Camera cam, double[] tagPosition, double[] axisX, double[] axisY, double[] axisZ) {
        // right-handed frames only
        double[] check = cross(axisX, axisY);
        assertEquals(0.0, Math.abs(dot(check, axisZ) - 1.0), 1e-9, "tag axes must be right-handed");

        double[] t = cam.toCamera(sub(tagPosition, cam.position));
        double[] cx = cam.toCamera(axisX);
        double[] cy = cam.toCamera(axisY);
        double[] cz = cam.toCamera(axisZ);
        // Rotation matrix with the tag's axes as columns, then back to Rz(yaw) * Ry(pitch) * Rx(roll)
        double r00 = cx[0], r10 = cx[1], r20 = cx[2];
        double r21 = cy[2], r22 = cz[2];
        double pitch = -Math.asin(r20);
        double roll = Math.atan2(r21, r22);
        double yaw = Math.atan2(r10, r00);
        return new double[] {
            t[0], t[1], t[2], Math.toDegrees(roll), Math.toDegrees(pitch), Math.toDegrees(yaw)
        };
    }

    /** Which way Limelight's tag frame might point. Both are right-handed with Y down. */
    private enum Convention {
        /** X = viewer's right, Y = down, Z = INTO the tag (OpenCV / AprilTag library style). */
        Z_INTO_TAG,
        /** X = viewer's left, Y = down, Z = OUT of the tag (what Limelight's page says about Z). */
        Z_OUT_OF_TAG
    }

    @Test
    void recoversTheTrueHubCenterForEveryTagFromManyViewpoints() {
        double[] up = {0, 0, 1};
        int checked = 0;

        for (double[] tag : TAGS) {
            int id = (int) tag[0];
            double[] hubXY = id < 18 ? RED_HUB_XY : BLUE_HUB_XY;
            double[] hubCenter = {hubXY[0], hubXY[1], TAG_HEIGHT_METERS};
            double[] tagPosition = {tag[1], tag[2], TAG_HEIGHT_METERS};
            double yaw = Math.toRadians(tag[3]);
            double[] normal = {Math.cos(yaw), Math.sin(yaw), 0};            // out of the face
            double[] viewerRight = cross(scale(normal, -1), up);              // facing the tag, upright

            for (Convention convention : Convention.values()) {
                double[] axisX = convention == Convention.Z_INTO_TAG ? viewerRight : scale(viewerRight, -1);
                double[] axisY = scale(up, -1);
                double[] axisZ = convention == Convention.Z_INTO_TAG ? scale(normal, -1) : normal;

                for (double distance : new double[] {1.5, 3.0, 5.0}) {
                    for (double sideways : new double[] {-1.5, -0.5, 0.0, 0.5, 1.5}) {
                        for (double rollDegrees : new double[] {0, 90, -90}) {
                            double[] cameraPosition = add(
                                add(tagPosition, scale(normal, distance)),
                                scale(viewerRight, sideways * distance));
                            cameraPosition[2] = 0.6; // camera below the tag, like on a turret
                            Camera cam = new Camera(cameraPosition, tagPosition, rollDegrees);

                            double[] pose = limelightTagPose(cam, tagPosition, axisX, axisY, axisZ);
                            double[] expected = cam.toCamera(sub(hubCenter, cam.position));
                            double[] actual = HubTargeting.hubCenterFromTagPose(pose, id);

                            String where = "tag " + id + ", " + convention + ", distance " + distance
                                + " m, sideways " + sideways + ", roll " + rollDegrees;
                            assertNotNull(actual, where);
                            assertEquals(expected[0], actual[0], 1e-3, where + " (x)");
                            assertEquals(expected[1], actual[1], 1e-3, where + " (y)");
                            assertEquals(expected[2], actual[2], 1e-3, where + " (z)");
                            checked++;
                        }
                    }
                }
            }
        }
        assertEquals(16 * 2 * 3 * 5 * 3, checked);
    }

    @Test
    void headOnViewOfACenteredTagPutsTheHubCenterStraightBehindIt() {
        // Identity rotation: tag axes equal camera axes, so the tag's Z points away from the camera.
        double[] pose = {0, 0, 3.0, 0, 0, 0};
        double[] hub = HubTargeting.hubCenterFromTagPose(pose, 4);
        assertEquals(0.0, hub[0], 1e-9);
        assertEquals(0.0, hub[1], 1e-9);
        assertEquals(3.0 + HubTargeting.HUB_CENTER_DEPTH_METERS, hub[2], 1e-9);

        // Same physical scene, but with a tag frame whose Z points back at the camera (180 deg about Y).
        double[] flipped = {0, 0, 3.0, 0, 180, 0};
        double[] hub2 = HubTargeting.hubCenterFromTagPose(flipped, 4);
        assertEquals(0.0, hub2[0], 1e-9);
        assertEquals(3.0 + HubTargeting.HUB_CENTER_DEPTH_METERS, hub2[2], 1e-9);
    }

    @Test
    void exactlyTheSixteenHubTagsAreAccepted() {
        int count = 0;
        for (int id = -5; id <= 40; id++) {
            if (HubTargeting.isHubTag(id)) {
                count++;
            }
        }
        assertEquals(16, count);
        for (double[] tag : TAGS) {
            assertTrue(HubTargeting.isHubTag((int) tag[0]));
        }
        // Tower, trench, outpost and similar tags are not HUB tags.
        for (int id : new int[] {-1, 0, 1, 6, 7, 12, 13, 14, 15, 16, 17, 22, 23, 28, 29, 32, 99}) {
            assertFalse(HubTargeting.isHubTag(id), "tag " + id);
            assertNull(HubTargeting.hubCenterFromTagPose(new double[] {0, 0, 3, 0, 0, 0}, id), "tag " + id);
        }
    }

    @Test
    void rejectsPosesThatCannotBeTrusted() {
        assertNull(HubTargeting.hubCenterFromTagPose(null, 4));
        assertNull(HubTargeting.hubCenterFromTagPose(new double[] {0, 0, 3}, 4));
        assertNull(HubTargeting.hubCenterFromTagPose(new double[] {0, 0, 0, 0, 0, 0}, 4));
        assertNull(HubTargeting.hubCenterFromTagPose(new double[] {0, 0, Double.NaN, 0, 0, 0}, 4));
        assertNull(HubTargeting.hubCenterFromTagPose(new double[] {0, 0, 3, 0, Double.POSITIVE_INFINITY, 0}, 4));
        // Tag turned edge-on to the camera: its Z axis is perpendicular to the line of sight.
        assertNull(HubTargeting.hubCenterFromTagPose(new double[] {0, 0, 3, 0, 90, 0}, 4));
    }
}
