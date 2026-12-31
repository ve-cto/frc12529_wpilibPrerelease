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

import java.util.Arrays;
import java.util.Collection;
import java.util.HashMap;
import java.util.Map;
import java.util.Optional;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.shape.Rectangle2d;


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

    // flat faces of the reef, as viewed from your driver station
    public static enum ReefFace {
        CLOSEMIDDLE,
        CLOSELEFT,
        CLOSERIGHT,
        FARLEFT,
        FARRIGHT,
        FARMIDDLE,
        CENTER
    }
    public Map<ReefFace, Pose2d> reefLocationsMap = new HashMap<>();

    public FieldMap() {
        fieldZoneMap.put(FieldZone.RED, redAllianceZoneRect);
        fieldZoneMap.put(FieldZone.BLUE, blueAllianceZoneRect);
        fieldZoneMap.put(FieldZone.CENTER, centerFieldZoneRect);
    }

    private Alliance getAlliance() {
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
