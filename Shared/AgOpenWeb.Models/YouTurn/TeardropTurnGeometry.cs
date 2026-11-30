// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using AgOpenWeb.Models.Base;

namespace AgOpenWeb.Models.YouTurn
{
    /// <summary>
    /// The teardrop U-turn onto a pass nearer than twice the turn radius (fork only): from the end
    /// of the pass the tractor turns away from the next pass, into the room on the other side, by
    /// half a turn and an angle more, runs straight back across its own pass and turns that angle
    /// onto the next pass. It reaches only one radius past where it leaves the pass (a sagitta turn
    /// onto a pass 8 m over at a 5.4 m radius reaches 12.7 m, a keyhole 10.7 m), so beside an
    /// obstacle that stops the pass it leaves less of it to do; it lands behind where it left the
    /// pass, and its loop drives over the crop on the free side. A tester drew it on his field
    /// (Couto da Ribeira, 27 Nov 2026): on a pass a big obstacle stops, loop into the free room
    /// beside it and come back up the pass beside.
    ///
    /// Heading convention as the rest of the guidance code: <c>atan2(easting, northing)</c>,
    /// clockwise from north.
    /// </summary>
    public static class TeardropTurnGeometry
    {
        private const double TwoPi = Math.PI * 2.0;

        /// <summary>
        /// The least straight between the loop and the arc onto the next pass, as a share of the
        /// radius: the steering goes from one lock to the other there.
        /// </summary>
        public const double MinStraightShare = 0.5;

        /// <summary>
        /// The angle past half a turn the loop turns (and the last arc turns back) for a pass
        /// <paramref name="lateral"/> m to the side, rad: the largest that leaves the straight
        /// between them <see cref="MinStraightShare"/> of the radius, as the larger the angle the
        /// nearer the end of the next pass the turn lands. NaN when there is no teardrop (the pass
        /// twice the radius away or further, or no radius).
        /// </summary>
        public static double Angle(double turningRadius, double lateral)
        {
            double d = Math.Abs(lateral);
            if (turningRadius <= 0 || d >= 2 * turningRadius) return double.NaN;
            double minStraight = MinStraightShare * turningRadius;
            // The straight shortens as the angle grows, to none at acos(-d / 2R).
            double lo = 1e-3, hi = Math.Acos(-d / (2 * turningRadius));
            for (int i = 0; i < 60; i++)
            {
                double mid = (lo + hi) / 2;
                if (Straight(turningRadius, d, mid) >= minStraight) lo = mid; else hi = mid;
            }
            return lo;
        }

        /// <summary>The straight between the loop and the arc onto the next pass, m, for the angle
        /// <paramref name="angle"/>: it must end where an arc of that angle lands on the pass.</summary>
        public static double Straight(double turningRadius, double lateral, double angle) =>
            (Math.Abs(lateral) + 2 * turningRadius * Math.Cos(angle)) / Math.Sin(angle);

        /// <summary>How far behind the point where it leaves its pass the turn lands on the next
        /// one, m (along the passes).</summary>
        public static double LandsBehind(double turningRadius, double lateral)
        {
            double angle = Angle(turningRadius, lateral);
            if (double.IsNaN(angle)) return double.NaN;
            return 2 * turningRadius * Math.Sin(angle) + Straight(turningRadius, lateral, angle) * Math.Cos(angle);
        }

        /// <summary>The whole turning of the shape, rad: the loop's half turn and the angle, and the
        /// angle back.</summary>
        public static double TotalTurn(double turningRadius, double lateral) =>
            Math.PI + 2 * Angle(turningRadius, lateral);

        /// <summary>
        /// The teardrop from <paramref name="start"/> onto the pass <paramref name="lateral"/> m to
        /// the right (<paramref name="nextPassRight"/>) or left: it ends on that pass heading back,
        /// <see cref="LandsBehind"/> behind the start. Empty when there is no teardrop for that pass.
        /// </summary>
        public static List<Vec3> Build(Vec3 start, double heading, bool nextPassRight,
            double turningRadius, double lateral)
        {
            double angle = Angle(turningRadius, lateral);
            if (double.IsNaN(angle)) return new List<Vec3>();
            double straight = Straight(turningRadius, lateral, angle);

            var points = new List<Vec3> { new Vec3(start.Easting, start.Northing, heading) };
            var pos = points[0];
            double theta = heading;
            AddArc(ref pos, ref theta, points, (Math.PI + angle) * turningRadius, !nextPassRight, turningRadius);
            AddStraight(ref pos, theta, points, straight, turningRadius * 0.1);
            AddArc(ref pos, ref theta, points, angle * turningRadius, nextPassRight, turningRadius);
            return points;
        }

        private static void AddStraight(ref Vec3 pos, double theta, List<Vec3> path, double length, double step)
        {
            if (length <= 1e-9) return;
            int segments = Math.Max(1, (int)Math.Ceiling(length / step));
            double dist = length / segments;
            double sinH = Math.Sin(theta), cosH = Math.Cos(theta);
            for (int i = 0; i < segments; i++)
            {
                pos.Easting += sinH * dist;
                pos.Northing += cosH * dist;
                pos.Heading = theta;
                path.Add(pos);
            }
        }

        // As SagittaTurnGeometry's: step to the arc's centre, turn, step back out to the rim.
        private static void AddArc(ref Vec3 pos, ref double theta, List<Vec3> path,
            double length, bool isTurningRight, double turningRadius)
        {
            if (length <= 1e-9) return;
            int segments = Math.Max(1, (int)Math.Ceiling(length / (turningRadius * 0.1)));
            double dist = length / segments;
            double turnParameter = (dist / turningRadius) * (isTurningRight ? 1.0 : -1.0);
            double radius = isTurningRight ? turningRadius : -turningRadius;
            double sinH = Math.Sin(theta), cosH = Math.Cos(theta);
            for (int i = 0; i < segments; i++)
            {
                pos.Easting += cosH * radius;
                pos.Northing -= sinH * radius;
                theta += turnParameter;
                theta %= TwoPi;
                if (theta < 0) theta += TwoPi;
                sinH = Math.Sin(theta);
                cosH = Math.Cos(theta);
                pos.Easting -= cosH * radius;
                pos.Northing += sinH * radius;
                pos.Heading = theta;
                path.Add(pos);
            }
        }
    }
}
