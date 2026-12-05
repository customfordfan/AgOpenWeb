// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.Models.Track;

/// <summary>
/// The pass a track was left on and its nudge, kept between sessions as one number,
/// <see cref="Track.NudgeDistance"/>: the pass times the pass width (the implement's width less its overlap) plus the
/// nudge. Read with another width than it was counted in, the remainder is not the nudge: a track left on pass -16
/// with an 8 m boom (-128 m), opened with a 3 m drill, read as pass -43 and a nudge of +1 m that nobody made, and every
/// pass of the day ran 1 m right of the line (a tester's field, 3 Dec 2026; the official app reads it the same way).
/// So the width is kept beside it (<see cref="Track.PassWidth"/>) and the number is read in that width: with another
/// implement the nudge stays what it was, and the pass is the one of the new width nearest where the old one ran
/// (guidance then takes the pass nearest the tractor, as before). A track with no width kept (a file from before it,
/// an AgOpenGPS or ISOXML import) is read in the width in use, as before. Fork only.
/// </summary>
public static class TrackPassPosition
{
    /// <summary>A pass width under this is no width (no implement set up): pass 0, no nudge.</summary>
    public const double MinWidth = 0.1;

    /// <summary>The pass and the nudge the track was left on, the pass in passes of
    /// <paramref name="widthMinusOverlap"/> (the width in use).</summary>
    public static (int Pass, double Nudge) Read(Track track, double widthMinusOverlap)
    {
        if (widthMinusOverlap <= MinWidth) return (0, 0);
        double counted = track.PassWidth > MinWidth ? track.PassWidth : widthMinusOverlap;
        int pass = (int)Math.Round(track.NudgeDistance / counted);
        double nudge = track.NudgeDistance - pass * counted;
        if (Math.Abs(counted - widthMinusOverlap) < 1e-6) return (pass, nudge);
        double ran = PassGeometry.Offset(track, pass, counted);
        return (PassGeometry.Nearest(track, ran, widthMinusOverlap), nudge);
    }

    /// <summary>How near a whole number of passes the number must be to be taken as one (m).</summary>
    public const double WholePassesWithin = 0.001;

    /// <summary>
    /// The width a track saved with no width kept was counted in, told from its number: the width in use when the number
    /// is a whole number of its passes (one or more), else the widest of the other implements' pass widths
    /// (<paramref name="implementWidths"/>, each tool profile's width less its overlap) it is a whole number of; 0 when
    /// none (a nudge made, or nothing to tell). The track's own width when it has one. A tester's lines saved with an
    /// 8 m sprayer before the width was kept (Couto da Ribeira: 224, 96 and -104 m, 28, 12 and -13 passes) opened with a
    /// 2.956 m drill nudged -0.656, +1.408 and -0.540 m, nudges nobody made (5 Dec 2026). A number that is whole passes of
    /// two widths is the same pass with no nudge in either: the widest is taken so the answer is one. Fork only.
    /// </summary>
    public static double CountedWidth(Track track, double widthInUse, IEnumerable<double> implementWidths)
    {
        if (track.PassWidth > MinWidth) return track.PassWidth;
        if (WholePasses(track.NudgeDistance, widthInUse)) return widthInUse;
        double found = 0;
        foreach (double width in implementWidths)
            if (width > found && WholePasses(track.NudgeDistance, width)) found = width;
        return found;
    }

    private static bool WholePasses(double nudgeDistance, double width)
    {
        if (!(width > MinWidth)) return false;
        double passes = Math.Round(nudgeDistance / width);
        return passes != 0 && Math.Abs(nudgeDistance - passes * width) < WholePassesWithin;
    }
}
