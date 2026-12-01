package frc.robot;

/**
 * Finds the center of a 2026 REBUILT HUB from a Limelight AprilTag measurement.
 *
 * <p>The Limelight reports where the AprilTag it is looking at is. The tag is mounted on the outside
 * of the HUB, so aiming at the tag aims at the HUB's wall, not its center. This class moves the aim
 * point from the tag to the HUB's vertical centerline.
 *
 * <h2>The geometry (all numbers from official FIRST data)</h2>
 * Each HUB has 8 AprilTags: two on each of its four faces. On every face one tag is centered and the
 * other is offset sideways. The HUB's center is therefore
 * <ul>
 *   <li>{@link #HUB_CENTER_DEPTH_METERS} straight back from the tag, into the HUB, and</li>
 *   <li>0 or +/-{@link #OFFSET_TAG_LATERAL_METERS} sideways, depending on which of the 8 tags it is.</li>
 * </ul>
 * Aiming the way the old code did (a single fixed offset) is only right for the centered tags, and only
 * if the offset points back into the HUB.
 *
 * <p>Sources: the official 2026 AprilTag field layout shipped with WPILib 2026.2.1
 * ({@code 2026-rebuilt-welded.json} and {@code 2026-rebuilt-andymark.json}, which agree on every
 * tag-to-HUB distance to within 0.02 mm), cross-checked against the 2026 Game Manual section 5.4
 * (HUB is 47 in square, face 158.6 in from the alliance wall) and section 5.11 (tag IDs, tags 44.25 in
 * off the floor).
 *
 * <h2>Why this does not trust Limelight's axis signs</h2>
 * Limelight's documentation lists the tag frame as "X right, Y down, Z out of the tag". Those three
 * cannot all be true in a right-handed frame, so this class works out the directions itself:
 * <ol>
 *   <li>A tag can only be seen from its front, so the tag's normal axis ("Z") pointing toward the
 *       camera is the "out" direction. That is checked every call from the reported pose.</li>
 *   <li>The tag's Y axis is vertical and points down (Limelight's page and the OpenCV/AprilTag
 *       convention agree on this).</li>
 *   <li>The X axis is then fixed by right-handedness.</li>
 * </ol>
 * The only assumption left is "Y is down". If the Limelight ever turns out to use Y up, the HUB-depth
 * part stays correct but the sideways part is mirrored.
 *
 * <h2>On-robot check (do this once before trusting it in a match)</h2>
 * Enable turret tracking with the robot a few meters from the HUB, in front of one face.
 * <ol>
 *   <li>Centered tags (2, 4, 5, 10, 18, 20, 21, 26): the turret should settle pointing at the MIDDLE of
 *       the HUB face, directly in line with the tag.</li>
 *   <li>Offset tags (3, 8, 9, 11, 19, 24, 25, 27): the turret should settle pointing at the middle of the
 *       face too, which is 14 inches to one side of the tag. If it points at the tag, or at the far
 *       side of it, the sideways part is mirrored: report it, do not shoot with it.</li>
 *   <li>"Hub distance (m)" on the dashboard should be about the tape-measured distance to the middle
 *       of the HUB (the camera-to-robot offset aside), from several angles, not only head-on.</li>
 * </ol>
 *
 * <h2>Frames</h2>
 * Pass in a Limelight 6-number pose {@code [x, y, z, rollDeg, pitchDeg, yawDeg]} of the tag (for
 * example {@code LimelightHelpers.getTargetPose_CameraSpace}). The result is the HUB center in the
 * SAME frame. The rotation is composed the same way as WPILib's {@code Rotation3d(roll, pitch, yaw)},
 * which is what {@code LimelightHelpers.toPose3D} builds.
 *
 * <p>The aim point is at the tag's height on purpose: the callers only use the horizontal bearing and
 * the ground distance to the HUB.
 *
 * <p>This class has no WPILib dependencies so it can be unit tested on a laptop.
 */
public final class HubTargeting {

    private HubTargeting() {}

    /**
     * Distance from the face of a HUB tag straight back to the HUB's vertical centerline, in meters.
     *
     * <p>Derived from the official layout: tags on opposite faces are 1.2073 m apart (east-west) and
     * 1.2068 m apart (north-south), so each is 0.6034 to 0.6037 m from the center. The manual's 47 in
     * footprint gives 0.5969 m to the wall; the tag plate sits about 6.5 mm outside the wall.
     */
    public static final double HUB_CENTER_DEPTH_METERS = 0.6035;

    /**
     * How far an offset tag is from the center of its face, in meters (14.0 in). From the official
     * layout: 0.3556 m to within 0.1 mm for all 8 offset tags.
     */
    public static final double OFFSET_TAG_LATERAL_METERS = 0.3556;

    /**
     * If the tag's face is turned this far from edge-on (cosine of the angle between the tag's normal
     * and the line of sight), treat the reading as unusable. 0.05 is about 87 degrees off head-on.
     */
    private static final double MIN_FACING_COSINE = 0.05;

    /**
     * Sideways position of the HUB center relative to a tag, in meters, as seen by a person standing
     * in front of that face looking at it: positive means the HUB center is to that person's right.
     *
     * @return the signed distance, or NaN if {@code tagId} is not a HUB tag
     */
    public static double lateralOffsetMeters(int tagId) {
        switch (tagId) {
            // Centered tags. Red HUB: 2, 4, 5, 10. Blue HUB: 18, 20, 21, 26.
            case 2: case 4: case 5: case 10:
            case 18: case 20: case 21: case 26:
                return 0.0;
            // Offset tags that sit left of their face center, so the HUB center is to the viewer's right.
            case 3: case 9: case 11:
            case 19: case 25: case 27:
                return OFFSET_TAG_LATERAL_METERS;
            // The offset tag on "side 4" of each HUB sits right of its face center.
            case 8: case 24:
                return -OFFSET_TAG_LATERAL_METERS;
            default:
                return Double.NaN;
        }
    }

    /** @return true if {@code tagId} is one of the 16 AprilTags on the two HUBs */
    public static boolean isHubTag(int tagId) {
        return !Double.isNaN(lateralOffsetMeters(tagId));
    }

    /**
     * Moves a measured HUB tag to the HUB's center.
     *
     * @param tagPose Limelight pose of the tag {@code [x, y, z, rollDeg, pitchDeg, yawDeg]}
     * @param tagId   AprilTag ID that pose belongs to
     * @return {@code [x, y, z]} of the HUB center in the same frame as {@code tagPose}, or
     *         {@code null} if the tag is not a HUB tag, the pose is missing or not a number, or the
     *         tag is too edge-on to tell which way it faces. Callers must treat null as "no target".
     */
    public static double[] hubCenterFromTagPose(double[] tagPose, int tagId) {
        double lateral = lateralOffsetMeters(tagId);
        if (Double.isNaN(lateral)) {
            return null;
        }
        if (tagPose == null || tagPose.length < 6) {
            return null;
        }
        for (int i = 0; i < 6; i++) {
            if (Double.isNaN(tagPose[i]) || Double.isInfinite(tagPose[i])) {
                return null;
            }
        }

        double tx = tagPose[0];
        double ty = tagPose[1];
        double tz = tagPose[2];

        double roll = Math.toRadians(tagPose[3]);
        double pitch = Math.toRadians(tagPose[4]);
        double yaw = Math.toRadians(tagPose[5]);
        double cosRoll = Math.cos(roll);
        double sinRoll = Math.sin(roll);
        double cosPitch = Math.cos(pitch);
        double sinPitch = Math.sin(pitch);
        double cosYaw = Math.cos(yaw);
        double sinYaw = Math.sin(yaw);

        // Rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll). Its columns are the tag's X, Y and Z
        // axes written in the frame of the pose.
        double r00 = cosYaw * cosPitch;
        double r01 = cosYaw * sinPitch * sinRoll - sinYaw * cosRoll;
        double r02 = cosYaw * sinPitch * cosRoll + sinYaw * sinRoll;
        double r10 = sinYaw * cosPitch;
        double r11 = sinYaw * sinPitch * sinRoll + cosYaw * cosRoll;
        double r12 = sinYaw * sinPitch * cosRoll - cosYaw * sinRoll;
        double r20 = -sinPitch;
        double r21 = cosPitch * sinRoll;
        double r22 = cosPitch * cosRoll;

        double distance = Math.sqrt(tx * tx + ty * ty + tz * tz);
        if (distance < 1e-6) {
            return null;
        }

        // Cosine of the angle between the tag's Z axis and the vector from the origin to the tag.
        // Negative: the Z axis points back toward the viewer, so +Z is "out of the face".
        double facing = (r02 * tx + r12 * ty + r22 * tz) / distance;
        if (Math.abs(facing) < MIN_FACING_COSINE) {
            return null;
        }
        double zIsOut = (facing < 0) ? 1.0 : -1.0;

        // HUB center relative to the tag, written in the tag's own axes:
        //   out of the face: -depth (the center is behind the tag)  ->  Z component = -zIsOut * depth
        //   sideways:        X = Y x Z with Y down, which is -zIsOut times the viewer's right
        double offsetX = -zIsOut * lateral;
        double offsetZ = -zIsOut * HUB_CENTER_DEPTH_METERS;

        return new double[] {
            tx + r00 * offsetX + r02 * offsetZ,
            ty + r10 * offsetX + r12 * offsetZ,
            tz + r20 * offsetX + r22 * offsetZ
        };
    }
}
