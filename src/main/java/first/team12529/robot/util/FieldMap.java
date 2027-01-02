// MIT License
//
// Copyright (c) 2026 - FRC 12529 (Lucas Fletcher)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

package first.team12529.robot.util;

import java.util.HashMap;
import java.util.Map;
import java.util.Optional;

import org.wpilib.driverstation.Alliance;
import org.wpilib.fields.Fields;
import org.wpilib.fields.Field;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.shape.Rectangle2d;
import org.wpilib.telemetry.Telemetry;


public class FieldMap {
    private final Rectangle2d blueAllianceZoneRect = new Rectangle2d(new Pose2d(new Translation2d(2, 4), new Rotation2d()), 4, 8);
    private final Rectangle2d redAllianceZoneRect = new Rectangle2d(new Pose2d(new Translation2d(14.5, 4), new Rotation2d()), 4, 8);
    private final Rectangle2d centerFieldZoneRect = new Rectangle2d(new Pose2d(new Translation2d(8.25, 4), new Rotation2d()), 8.5, 8); // TODO: field center transform

    public static enum FieldZone {
        RED,
        BLUE,
        CENTER,
        NONE
    }
    public Map<FieldZone, Rectangle2d> fieldZoneMap = new HashMap<>();

    // TODO: refine and make simpler IF POSSIBLE HASDIHAODSIAHDIOSAHI
    public static enum Reef {
        RED(6, 7, 8, 11, 9, 10),
        BLUE(19, 18, 17, 20, 22, 21);

        public final ReefFacePositions CLOSEMIDDLE = new ReefFacePositions();
        public final ReefFacePositions CLOSELEFT = new ReefFacePositions();
        public final ReefFacePositions CLOSERIGHT = new ReefFacePositions();
        public final ReefFacePositions FARLEFT = new ReefFacePositions();
        public final ReefFacePositions FARRIGHT = new ReefFacePositions();
        public final ReefFacePositions FARMIDDLE = new ReefFacePositions();

        Reef(int closeLeftTagId, int closeMiddleTagId, int closeRightTagId, int farLeftTagId, int farRightTagId, int farMiddleTagId) {
            setFacePositions(CLOSEMIDDLE, closeMiddleTagId);
            setFacePositions(CLOSELEFT, closeLeftTagId);
            setFacePositions(CLOSERIGHT, closeRightTagId);
            setFacePositions(FARLEFT, farLeftTagId);
            setFacePositions(FARRIGHT, farRightTagId);
            setFacePositions(FARMIDDLE, farMiddleTagId);
        }

        private static void setFacePositions(ReefFacePositions face, int tagId) {
            Field field = Fields.FRC_2025_REEFSCAPE_WELDED.loadField();
            Pose2d tagPose = field.getTagPose(tagId)
                .orElseThrow(() -> new IllegalArgumentException("Apriltag not found on field map! " + tagId))
                .toPose2d();
            double offsetMeters = 6.5 * 0.0254; // 6.5 inches

            face.LEFT = tagPose.transformBy(
                new Transform2d(new Translation2d(0.5, -offsetMeters), Rotation2d.PI)); // robot offset, then left/right offset, then flip apriltag direction so we point at it
            face.RIGHT = tagPose.transformBy(
                new Transform2d(new Translation2d(0.5, offsetMeters), Rotation2d.PI));
        }
    }

    public static class ReefFacePositions {
        private static Pose2d defaultPose() {
            return new Pose2d(new Translation2d(0, 0), new Rotation2d());
        }

        public Pose2d LEFT = defaultPose();
        public Pose2d RIGHT = defaultPose();
    }
    
    public static ReefFacePositions getClosestReefFace(Pose2d currentPose) {
        Reef allianceReef = getAlliance() == Alliance.BLUE ? Reef.BLUE : Reef.RED;
        ReefFacePositions[] faces = {
            allianceReef.CLOSEMIDDLE,
            allianceReef.CLOSELEFT,
            allianceReef.CLOSERIGHT,
            allianceReef.FARLEFT,
            allianceReef.FARRIGHT,
            allianceReef.FARMIDDLE
        };

        ReefFacePositions closestFace = faces[0];
        double closestDistance = Double.POSITIVE_INFINITY;
        Translation2d robotPosition = currentPose.getTranslation();

        for (ReefFacePositions face : faces) {
            double leftDistance = robotPosition.getDistance(face.LEFT.getTranslation());
            double rightDistance = robotPosition.getDistance(face.RIGHT.getTranslation());
            double faceDistance = Math.min(leftDistance, rightDistance); // get the smallest value between the two scoring positions as we haven't declared the faces' origin (the middle)

            if (faceDistance < closestDistance) {
                closestDistance = faceDistance;
                closestFace = face;
            }
        }

        return closestFace;
    }

    public FieldMap() {
        fieldZoneMap.put(FieldZone.RED, redAllianceZoneRect);
        fieldZoneMap.put(FieldZone.BLUE, blueAllianceZoneRect);
        fieldZoneMap.put(FieldZone.CENTER, centerFieldZoneRect);
    }

    public void publishReefPoses() {
        for (Reef reef : Reef.values()) {
            publishReefFace(reef, "CLOSEMIDDLE", reef.CLOSEMIDDLE);
            publishReefFace(reef, "CLOSELEFT", reef.CLOSELEFT);
            publishReefFace(reef, "CLOSERIGHT", reef.CLOSERIGHT);
            publishReefFace(reef, "FARLEFT", reef.FARLEFT);
            publishReefFace(reef, "FARRIGHT", reef.FARRIGHT);
            publishReefFace(reef, "FARMIDDLE", reef.FARMIDDLE);
        }
    }

    private static void publishReefFace(Reef reef, String faceName, ReefFacePositions positions) {
        Telemetry.log("Field/Reef/" + reef.name() + "/" + faceName + "/" + "LEFT", positions.LEFT);
        Telemetry.log("Field/Reef/" + reef.name() + "/" + faceName + "/" + "RIGHT", positions.RIGHT);
    }

    private static Alliance getAlliance() {
        Optional<Alliance> alliance = MatchState.getAlliance();
        if (alliance.isEmpty()) {
            return Alliance.RED;
        }
        return alliance.get();
    }

    public boolean isInZone(Translation2d transform, FieldZone zone) {
        boolean t = false;
        switch (zone) {
            case RED: 
                t = redAllianceZoneRect.contains(transform);
                break;
            case BLUE:
                t = blueAllianceZoneRect.contains(transform);
                break;
            case CENTER:
                boolean c = false;
                for (FieldZone fz : FieldZone.values()) {
                    if (fz == FieldZone.CENTER) {
                        continue;
                    }
                    c = c || fieldZoneMap.get(fz).contains(transform);
                }
                t = c;
                break;
            case NONE:
                boolean n = false;
                for (FieldZone fz : FieldZone.values()) {
                    if (fz == FieldZone.NONE) {
                        continue;
                    }
                    n = n || fieldZoneMap.get(fz).contains(transform);
                }
                t = !n;
                break;
            default:
                t = false;
                break;
        }
        return t;
    }
}
