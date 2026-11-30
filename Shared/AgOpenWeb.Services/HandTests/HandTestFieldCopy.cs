// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Guidance;
using AgOpenWeb.Models.HandTests;
using AgOpenWeb.Services.GeoJson;

namespace AgOpenWeb.Services.HandTests;

/// <summary>
/// A hand test's copy of a field (fork only, <see cref="HandTestSetup.Copy"/>): made once, on disk, from the field the
/// test names, with the test's obstacles and tracks drawn in it, and marked as made for the tests
/// (<see cref="MarkerFile"/>). The field it is made from is only read. A folder of that name already there is used
/// as it is when it is a copy made for the tests, and refused when it is not: a field of the operator's is never
/// written. The copy is built in a folder of its own and moved into place whole, so a copy cut short (the tablet
/// switched off) is never taken for a finished one.
/// <para>Runs on the host loop (the hand test setup), as the field files are written there; not while the field is open.</para>
/// </summary>
public static class HandTestFieldCopy
{
    /// <summary>The file that marks a field folder as a copy made for the hand tests.</summary>
    public const string MarkerFile = "handtest.json";

    private const string BuildingSuffix = ".handtest-building";

    /// <summary>What <see cref="Ensure"/> did.</summary>
    public enum Outcome { Made, AlreadyThere }

    /// <summary>
    /// The test's copy in <paramref name="fieldsRoot"/>: made now if it is not there. Returns what was done, or why
    /// not (in words for the operator).
    /// </summary>
    public static (Outcome? Done, string? Refusal) Ensure(IFieldService fields, string fieldsRoot, HandTestSetup setup,
        int testId, DateTimeOffset now)
    {
        if (setup.Copy.Length == 0) throw new ArgumentException("The setup makes no copy", nameof(setup));
        var copyDir = Path.Combine(fieldsRoot, setup.Copy);
        if (Directory.Exists(copyDir))
            return File.Exists(Path.Combine(copyDir, MarkerFile))
                ? (Outcome.AlreadyThere, null)
                : (null, $"A field named {setup.Copy} is already there and was not made for the hand tests: it is left alone");
        if (FieldNames.ExistingTwin(fieldsRoot, setup.Copy) is { } twin)
            return (null, $"A field named {twin} is already there and was not made for the hand tests: it is left alone");

        var sourceDir = Path.Combine(fieldsRoot, setup.Field);
        if (!Directory.Exists(sourceDir)) return (null, $"There is no field named {setup.Field}");

        var building = copyDir + BuildingSuffix;
        try
        {
            if (Directory.Exists(building)) Directory.Delete(building, recursive: true); // ours, cut short before
            FieldCopyService.CreateFromExisting(fields, sourceDir, building, setup.Copy,
                copyFlags: false, copyMapping: false, copyHeadland: true, copyLines: true);

            if (setup.Obstacles.Count > 0 && Draw(fields, building, setup.Obstacles) is { } notDrawn)
            {
                Directory.Delete(building, recursive: true);
                return (null, notDrawn);
            }
            if (setup.Tracks.Count > 0)
            {
                var tracks = fields.PeekTracks(building);
                foreach (var t in setup.Tracks)
                {
                    tracks.RemoveAll(x => x.Name == t.Name);
                    tracks.Add(MakeTrack(t));
                }
                GeoJsonFieldService.SaveTracks(building, tracks);
            }
            File.WriteAllText(Path.Combine(building, MarkerFile), Marker(setup, testId, now), new UTF8Encoding(false));
            Directory.Move(building, copyDir);
            return (Outcome.Made, null);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or InvalidOperationException
                                       or FormatException or JsonException)
        {
            try { if (Directory.Exists(building)) Directory.Delete(building, recursive: true); } catch (IOException) { }
            return (null, $"The copy {setup.Copy} could not be made: {ex.Message}");
        }
    }

    // The obstacles in the copy's boundary, each kept to the field as an obstacle drawn on the map is. Null when drawn.
    private static string? Draw(IFieldService fields, string dir, IReadOnlyList<HandTestObstacle> obstacles)
    {
        var field = fields.PeekField(dir);
        if (field.Boundary?.OuterBoundary is not { IsValid: true } outer)
            return $"The field {field.Name} has no boundary to draw the obstacles in";
        var fence = outer.Points.Select(p => (p.Easting, p.Northing)).ToList();
        foreach (var o in obstacles)
        {
            if (o.Circle is { } circle)
            {
                var round = ObstacleDrawing.InField(circle.ToPoints().Select(p => (p.Easting, p.Northing)).ToList(), fence);
                if (round.Pieces.Count == 0) return $"{o.Name} is outside the field";
                if (round.Cut) return $"{o.Name} is not wholly inside the field";
                var tree = new BoundaryPolygon { AtObstacle = o.At };
                tree.SetCircle(circle);
                field.Boundary.AddNewObstacle(tree);
                tree.Level = o.Level;
                continue;
            }
            var part = ObstacleDrawing.InField(ObstacleDrawing.Corners(o.Points), fence);
            if (part.Pieces.Count == 0) return $"{o.Name} is outside the field";
            foreach (var piece in part.Pieces)
            {
                var polygon = new BoundaryPolygon { AtObstacle = o.At };
                foreach (var (e, n) in piece) polygon.Points.Add(new BoundaryPoint(e, n, 0));
                polygon.UpdateBounds();
                field.Boundary.AddNewObstacle(polygon);
                polygon.Level = o.Level;
            }
        }
        fields.SaveField(field);
        return null;
    }

    /// <summary>The track a test draws: two points are an AB line, more a smooth curve through them, as a curve
    /// drawn by taps on the map is made (without its run-on past the fence: the test draws it as long as it needs).</summary>
    public static Models.Track.Track MakeTrack(HandTestTrack t)
    {
        if (t.Points.Count == 2)
            return Models.Track.Track.FromABLine(t.Name, new Vec3(t.Points[0].E, t.Points[0].N, 0), new Vec3(t.Points[1].E, t.Points[1].N, 0));
        var smooth = CurveProcessing.SmoothWithCatmullRom(t.Points.Select(p => new Vec3(p.E, p.N, 0)).ToList(), pointsPerSegment: 10);
        return Models.Track.Track.FromCurve(t.Name, CurveProcessing.CalculateHeadings(smooth), isClosed: false);
    }

    private static string Marker(HandTestSetup setup, int testId, DateTimeOffset now) => JsonSerializer.Serialize(new
    {
        madeFor = "AgOpenWeb hand tests",
        test = testId,
        from = setup.Field,
        made = now.ToString("o", CultureInfo.InvariantCulture),
        obstacles = setup.Obstacles.Select(o => o.Name),
        tracks = setup.Tracks.Select(t => t.Name),
    });
}
