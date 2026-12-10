// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Generic;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Services.Pipeline;

namespace AgOpenWeb.Services.Tests.Pipeline;

/// <summary>An implement steering that always steers and answers a known angle, with what each path cycle gave it:
/// the tests of phase 9 see which paths the guidance hands it, and that its angle is the one steered.</summary>
internal sealed class ImplementSteerSpy : IImplementLineSteering
{
    public double LineDeg = 1.25, PathDeg = 2.75;
    public bool Wants { get; set; } = true;
    public int LineCalls, PathCalls;
    public List<Vec3>? LastPath;
    public bool LastPlanned, LastSameWay;

    public bool TrySteer(IReadOnlyList<Vec3> line, bool closed, bool sameWay, out double steerDeg)
    {
        LineCalls++;
        steerDeg = LineDeg;
        return true;
    }

    public bool TrySteerPath(IReadOnlyList<Vec3> path, bool planned, bool sameWay, out double steerDeg)
    {
        PathCalls++;
        LastPath = new List<Vec3>(path);
        LastPlanned = planned;
        LastSameWay = sameWay;
        steerDeg = PathDeg;
        return true;
    }
}
