// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.SlideSimulator;
using static AgOpenWeb.SlideSimulator.Tests.ImplementLineGateTests;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Phase 6's gate (the plan for steering a passive implement, "Map preview"): the map's slopes in the prediction beat
/// phase 5 on the terraces, and a wrong map makes nothing worse.
/// </summary>
public class MapPreviewGateTests
{
    /// <summary>How the steerer gets its ground ahead in a run.</summary>
    internal abstract record MapSource
    {
        /// <summary>Phase 5: no map.</summary>
        public sealed record None : MapSource;
        /// <summary>For looks: the true ground (what a perfect map would give).</summary>
        public sealed record Truth : MapSource;
        /// <summary>A map built for the course.</summary>
        public sealed record Built(Func<Course, TerrainSurface> Make, string Name) : MapSource;
    }

    internal static (Score Score, ImplementLineSteerer Steerer) RunWithMap(Course course, ImplementSpec implement, double mph,
        double hz, MapSource map, double from = 40, SensorSpec? sensors = null, Conditions? world = null,
        double? fixedTrust = null, Func<PlannerMachine, PlannerMachine>? machine = null)
    {
        var w = world ?? Conditions.FromEnv;
        var known = TractorSpec.RowCrop with { Steering = TractorSpec.RowCrop.PhysicsOff((1 + w.Off) * (1 + w.SteeringWrong) - 1).Steering };
        var steerer = new ImplementLineSteerer(known, implement, course.Path, Tuning, effort: EnvEffort.Effort,
            knots: EnvEffort.Knots, machine: m => (machine ?? (x => x))(EnvMachine!(m)))
        {
            FixedMapTrust = fixedTrust,
        };
        switch (map)
        {
            case MapSource.Truth: steerer.TrueGround = (e, n) => TerrainSlope.At(course.Terrain, e, n); break;
            case MapSource.Built b: steerer.Map = b.Make(course); break;
        }
        var sim = Sim.On(course, implement.PhysicsOff(w.Off), Units.Mph(mph), sensors ?? Sensors(hz),
            tractor: TractorSpec.RowCrop.PhysicsOff(w.Off), steerer: steerer, world: w.World);
        var scorer = new Scorer(from);
        sim.Run(900, scorer);
        return (scorer.Score(), steerer);
    }

    /// <summary>The maps the looks and the gates use, by name.</summary>
    internal static MapSource MapNamed(string name) => name switch
    {
        "none" => new MapSource.None(),
        "true" => new MapSource.Truth(),
        "logged" => Built("logged", c => ElevationMaps.Logged(c)),
        // the field's plane set up 15 m off: the slopes of the ground beside the path
        "shifted" => Built("shifted 15 m", c => ElevationMaps.Logged(c, ElevationMaps.Shifted(c.Terrain, 10.6, 10.6))),
        "tilted" => Built("tilted 3°", c => ElevationMaps.Logged(c, ElevationMaps.Tilted(c.Terrain, 3, 45))),
        "mirrored" => Built("another field", c => ElevationMaps.Logged(c, ElevationMaps.Mirrored(c))),
        "regraded" => Built("regraded 150-350 m", c => ElevationMaps.Logged(c, ElevationMaps.Regraded(c, 150, 350))),
        // phase 8: the same seasons through the field's files and the app's own reading of them
        "app file" => Built("this app's elevation.csv", c => ElevationFileMaps.Build(c, ElevationFileMaps.Writer.App)),
        "agopengps roll" => Built("AgOpenGPS's Elevation.txt, IMU roll", c => ElevationFileMaps.Build(c, ElevationFileMaps.Writer.AgOpenGpsWithRoll)),
        "agopengps no roll" => Built("AgOpenGPS's Elevation.txt, no roll", c => ElevationFileMaps.Build(c, ElevationFileMaps.Writer.AgOpenGpsNoRoll)),
        _ => throw new ArgumentException(name),
    };

    private static MapSource Built(string name, Func<Course, TerrainSurface> make) => new MapSource.Built(make, name);

    private static double Env(string name, double dflt) =>
        double.Parse(Environment.GetEnvironmentVariable(name) ?? dflt.ToString(System.Globalization.CultureInfo.InvariantCulture),
            System.Globalization.CultureInfo.InvariantCulture);

    /// <summary>Phase 5 against the map preview with a perfect map, by course, implement and speed, pooled over seeds.
    /// <c>ANCHOR</c>: the anchor's metres (inf: fully the change from here; 0: the map as it is).</summary>
    [Test, Explicit("a look")]
    public void Look()
    {
        double hz = Env("HZ", 10);
        int seeds = (int)Env("SEEDS", 3);
        double anchor = Env("ANCHOR", double.PositiveInfinity);
        var courses = new Func<Course>[] { () => Courses.SideHill(8), () => Courses.TerraceCurve(), () => Courses.SCurve(),
            () => Courses.SlopeChangesSides(), () => Courses.IowaTerraces(), () => Courses.IowaTerracesCoves() };
        var only = Environment.GetEnvironmentVariable("ONLY");
        var mphs = (Environment.GetEnvironmentVariable("MPHS") ?? "6,12").Split(',')
            .Select(x => double.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
        var jobs = (from c in courses from i in Implements from mph in mphs select (c, i, mph))
            .Where(j => only == null || only.Split('|').Any(o => $"{j.c().Name} {j.i.Name} {j.mph}".Contains(o))).ToList();
        var runs = (from j in Enumerable.Range(0, jobs.Count) from k in Enumerable.Range(1, seeds) select (j, k)).ToList();
        var a = new (double M, double P)[jobs.Count, seeds + 1];
        var b = new (double M, double P)[jobs.Count, seeds + 1];
        var trust = new List<double>();
        Parallel.ForEach(runs, r =>
        {
            var (c, i, mph) = jobs[r.j];
            var spec = Sensors(hz, r.k);
            var p5 = RunWithMap(c(), i, mph, hz, new MapSource.None(), sensors: spec).Score;
            var (p6, st) = RunWithMap(c(), i, mph, hz, MapNamed(Environment.GetEnvironmentVariable("MAP") ?? "true"), sensors: spec, fixedTrust: Environment.GetEnvironmentVariable("FT") is { } ft ? Env("FT", 1) : null,
                machine: m => m with { MapAnchorMetres = anchor });
            if (st.TrustSeen.Count > 0) lock (trust) trust.Add(st.TrustSeen.Average());
            a[r.j, r.k] = (p5.Mean, p5.P95);
            b[r.j, r.k] = (p6.Mean, p6.P95);
        });
        double lm = 0, lp = 0;
        for (int j = 0; j < jobs.Count; j++)
        {
            double Avg(Func<int, double> f) { double s = 0; for (int k = 1; k <= seeds; k++) s += f(k); return s / seeds; }
            double am = Avg(k => a[j, k].M), ap = Avg(k => a[j, k].P), bm = Avg(k => b[j, k].M), bp = Avg(k => b[j, k].P);
            lm += Math.Log(bm / am); lp += Math.Log(bp / ap);
            TestContext.Out.WriteLine($"{(bm > am || bp > ap ? "WORSE" : "     ")} {jobs[j].c().Name,-30} {jobs[j].i.Name[..12],-12} {jobs[j].mph,3}: " +
                $"phase 5 mean {am * 100,5:0.00} p95 {ap * 100,5:0.00} | map mean {bm * 100,5:0.00} p95 {bp * 100,5:0.00} ({bm / am:0.00} {bp / ap:0.00})");
        }
        TestContext.Out.WriteLine($"LOOK mean trust {trust.DefaultIfEmpty(0).Average():0.00}");
        TestContext.Out.WriteLine($"LOOK {Environment.GetEnvironmentVariable("MAP")} anchor {anchor}: map/phase 5 mean {Math.Exp(lm / jobs.Count):0.000} p95 {Math.Exp(lp / jobs.Count):0.000}");
    }

    private sealed class ByStation(double bin) : ISimObserver
    {
        public readonly SortedDictionary<int, List<(double Off, double Roll, double ImplRoll, double Pitch)>> Bins = new();
        public void OnFrame(in SimFrame f)
        {
            if (!f.HasTractor || f.Truth.Station < 40) return;
            int k = (int)(f.Truth.Station / bin);
            if (!Bins.TryGetValue(k, out var l)) Bins[k] = l = new();
            l.Add((Environment.GetEnvironmentVariable("SIGNED") == "1" ? f.Truth.WorkOffPath : Math.Abs(f.Truth.WorkOffPath), f.Truth.RollDeg, f.Truth.ImplementRollDeg, f.Truth.PitchDeg));
        }
    }

    /// <summary>Where along a course the implement's error comes from, phase 5 against the perfect map
    /// (<c>COURSE</c> iowa | slope | terrace, <c>IMPL</c> 0..2, <c>MPH</c>).</summary>
    [Test, Explicit("a look")]
    public void Where()
    {
        Course C() => Environment.GetEnvironmentVariable("COURSE") switch
        {
            "slope" => Courses.SlopeChangesSides(), "terrace" => Courses.TerraceCurve(), "coves" => Courses.IowaTerracesCoves(), _ => Courses.IowaTerraces(),
        };
        var impl = Implements[(int)Env("IMPL", 2)];
        double mph = Env("MPH", 12);
        double bin = Env("BIN", 20);
        var a = new ByStation(bin); var b = new ByStation(bin);
        RunObserved(C(), impl, mph, new MapSource.None(), a);
        RunObserved(C(), impl, mph, new MapSource.Truth(), b);
        foreach (var (k, l) in a.Bins)
        {
            var m = b.Bins.TryGetValue(k, out var x) ? x : l;
            TestContext.Out.WriteLine($"WHERE {k * bin,4} m: roll {l.Average(v => v.Roll),5:0.0} impl roll {l.Average(v => v.ImplRoll),5:0.0} pitch {l.Average(v => v.Pitch),5:0.0} | " +
                $"phase 5 mean {l.Average(v => v.Off) * 100,5:0.0} max {l.Max(v => v.Off) * 100,5:0.0} | map mean {m.Average(v => v.Off) * 100,5:0.0} max {m.Max(v => v.Off) * 100,5:0.0}");
        }
    }

    private static void RunObserved(Course course, ImplementSpec implement, double mph, MapSource map, ISimObserver o)
    {
        var steerer = new ImplementLineSteerer(TractorSpec.RowCrop, implement, course.Path, Tuning);
        if (map is MapSource.Truth) steerer.TrueGround = (e, n) => TerrainSlope.At(course.Terrain, e, n);
        var sim = Sim.On(course, implement, Units.Mph(mph), Sensors(10), steerer: steerer, world: Conditions.FromEnv.World);
        sim.Run(900, o);
    }

    /// <summary>T's allowance (8 Dec 2026, "If we lose a couple mm on an easy scenario, but gain a cm or two on a more
    /// difficult scenario that's ok"): against phase 5, a case's mean may be this much worse (metres) where the map gains
    /// elsewhere. Against tractor-only nothing is allowed. The one case that uses it, the tow-between at 6 mph where the
    /// slope changes sides on the first world, is 2.4 mm worse on its mean and 6 mm on its p95 (the slips learnt on one side
    /// carried across the change, as the plan now sees it coming), where that course's other cases gain 1.3 to 5 mm on the
    /// mean and 0.5 to 2.5 cm on the p95.</summary>
    internal const double MeanAllowanceM = 0.0025;
    /// <summary>The same for a case's p95: its worst moments.</summary>
    internal const double P95AllowanceM = 0.01;

    /// <summary>The worlds the gates run on: the first (sliding rig) and the second (tyres, mass, play).</summary>
    internal static Conditions WorldNamed(string world) => world == "second" ? new Conditions(DynamicWorld.Default, 0) : new Conditions(null, 0);

    /// <summary>One case pooled over seeds: tractor-only, phase 5 and the map preview, means of the seeds' means and p95s.</summary>
    internal readonly record struct Compared(string Name, double TractorMean, double TractorP95, double P5Mean, double P5P95,
        double MapMean, double MapP95)
    {
        public bool TractorLost => TractorP95 > HardeningGateTests.LostMachine;
        public override string ToString() =>
            $"{Name,-62}: tractor-only {TractorMean * 100,5:0.00} / {TractorP95 * 100,5:0.00} | phase 5 {P5Mean * 100,5:0.00} / " +
            $"{P5P95 * 100,5:0.00} | map {MapMean * 100,5:0.00} / {MapP95 * 100,5:0.00} cm (mean / p95)" +
            (TractorLost ? " (tractor-only loses the machine: not judged)" : "");
    }

    internal static Compared[] Compare(IEnumerable<Func<Course>> courses, double[] mphs, string map, Conditions world, int seeds)
    {
        var jobs = (from c in courses from i in Implements from mph in mphs select (c, i, mph)).ToList();
        var runs = (from j in Enumerable.Range(0, jobs.Count) from k in Enumerable.Range(1, seeds) select (j, k)).ToList();
        var r = new double[jobs.Count, seeds, 6];
        var source = MapNamed(map);
        Parallel.ForEach(runs, x =>
        {
            var (c, i, mph) = jobs[x.j];
            var spec = Sensors(10, x.k);
            var t = RunTractorOnly(c(), i, mph, 10, sensors: spec, world: world);
            var p = RunWithMap(c(), i, mph, 10, new MapSource.None(), sensors: spec, world: world).Score;
            var m = RunWithMap(c(), i, mph, 10, source, sensors: spec, world: world).Score;
            r[x.j, x.k - 1, 0] = t.Mean; r[x.j, x.k - 1, 1] = t.P95;
            r[x.j, x.k - 1, 2] = p.Mean; r[x.j, x.k - 1, 3] = p.P95;
            r[x.j, x.k - 1, 4] = m.Mean; r[x.j, x.k - 1, 5] = m.P95;
        });
        var res = new Compared[jobs.Count];
        for (int j = 0; j < jobs.Count; j++)
        {
            double A(int q) { double s = 0; for (int k = 0; k < seeds; k++) s += r[j, k, q]; return s / seeds; }
            res[j] = new Compared($"{jobs[j].c().Name} {jobs[j].i.Name} {jobs[j].mph} mph", A(0), A(1), A(2), A(3), A(4), A(5));
            TestContext.Out.WriteLine(res[j]);
        }
        return res;
    }

    /// <summary>A look: <see cref="Compare"/> on the level courses (<c>SEEDS</c>, 16 by default), to the micrometre.</summary>
    [Test, Explicit("a look")]
    public void LevelLook()
    {
        foreach (var c in Compare(LevelCourses, [6, 12], "logged", WorldNamed(Environment.GetEnvironmentVariable("WORLD") ?? "first"), (int)Env("SEEDS", LevelSeeds)))
            TestContext.Out.WriteLine($"LEVEL {c.Name}: map - tractor-only {(c.MapMean - c.TractorMean) * 1e6:0.0} / {(c.MapP95 - c.TractorP95) * 1e6:0.0} µm, " +
                $"phase 5 - tractor-only {(c.P5Mean - c.TractorMean) * 1e6:0.0} / {(c.P5P95 - c.TractorP95) * 1e6:0.0} µm");
    }

    private static double GeoMean(IEnumerable<double> ratios)
    {
        var l = ratios.ToList();
        return Math.Exp(l.Sum(Math.Log) / Math.Max(1, l.Count));
    }

    /// <summary>Equal to tractor-only is allowed (on level ground the plan is handed back to it whole, the same commands): a
    /// micrometre is the sums' rounding, the seeds added up in another order.</summary>
    internal const double TieM = 1e-6;

    private static List<string> WorseThanTractorOnly(IEnumerable<Compared> cases) =>
        cases.Where(c => !c.TractorLost && (c.MapMean > c.TractorMean + TieM || c.MapP95 > c.TractorP95 + TieM)).Select(c => c.Name).ToList();

    private static List<string> PastTheAllowance(IEnumerable<Compared> cases) =>
        cases.Where(c => !c.TractorLost && (c.MapMean > c.P5Mean + MeanAllowanceM || c.MapP95 > c.P5P95 + P95AllowanceM))
            .Select(c => c.Name).ToList();

    /// <summary>The plan's gate: on a terraced field whose hillside steepens and eases along the contour (coves and spurs),
    /// with a map logged as the elevation log logs it (passes 3 m apart, other seasons' tillage, a receiver's noise), the
    /// map preview beats phase 5 on the whole, and no case is worse than phase 5 past T's allowance, on both worlds.
    /// Every case was better than phase 5 until phase 5b smoothed the biases quicker on a slope (SlopeSeconds): since,
    /// the tow-between at 6 mph is 7 to 9 mm worse at its p95 (its mean no worse), and the first world's p95 on the whole
    /// 0.972 (T accepted both, 9 Dec 2026: the slope smoothing gains 9 cm on the slope that changes sides).</summary>
    [TestCase("first")]
    [TestCase("second")]
    [Category("MapPreview")]
    public void On_the_terraced_field_the_map_preview_beats_phase_5(string world)
    {
        var cases = Compare([() => Courses.IowaTerracesCoves()], [6, 12], "logged", WorldNamed(world), HardeningGateTests.Seeds);
        double mean = GeoMean(cases.Select(c => c.MapMean / c.P5Mean)), p95 = GeoMean(cases.Select(c => c.MapP95 / c.P5P95));
        TestContext.Out.WriteLine($"map preview / phase 5: mean {mean:0.000} p95 {p95:0.000}");
        Assert.Multiple(() =>
        {
            Assert.That(mean, Is.LessThan(0.97), "mean");
            Assert.That(p95, Is.LessThan(0.98), "p95");
            Assert.That(PastTheAllowance(cases), Is.Empty, "worse than phase 5 past T's allowance");
            Assert.That(WorseThanTractorOnly(cases), Is.Empty);
        });
    }

    /// <summary>With the map logged right, every course (level ground too, pooled over more seeds as phase 4's level gate
    /// is), every implement, 6 and 12 mph: never worse than tractor-only, and against phase 5 within T's allowance.</summary>
    [TestCase("first")]
    [TestCase("second")]
    [Category("MapPreview")]
    public void With_a_right_map_the_preview_is_never_worse_than_tractor_only(string world)
    {
        var w = WorldNamed(world);
        var cases = Compare(GateCourses.Append(() => Courses.IowaTerracesCoves()),
                [6, 12], "logged", w, HardeningGateTests.Seeds)
            .Concat(Compare(LevelCourses, [6, 12], "logged", w, LevelSeeds)).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(WorseThanTractorOnly(cases), Is.Empty, "worse than tractor-only");
            Assert.That(PastTheAllowance(cases), Is.Empty, "worse than phase 5 past T's allowance");
        });
    }

    /// <summary>"No worse with a wrong map": the field's plane set up 15 m off, the map tilted 3° as a whole, another
    /// field's map, and a stretch regraded since the map was logged. Never worse than tractor-only; against phase 5 no
    /// worse on the whole, but the regraded stretch's p95 (a wrong stretch ahead is only found when the tractor gets
    /// there).</summary>
    [TestCase("shifted")]
    [TestCase("tilted")]
    [TestCase("mirrored")]
    [TestCase("regraded")]
    [Category("MapPreview")]
    public void With_a_wrong_map_the_preview_is_no_worse(string map)
    {
        var cases = Compare([() => Courses.SideHill(8), () => Courses.TerraceCurve(), () => Courses.SlopeChangesSides(),
            () => Courses.IowaTerraces(), () => Courses.IowaTerracesCoves()], [6, 12], map, WorldNamed("first"), HardeningGateTests.Seeds);
        double mean = GeoMean(cases.Select(c => c.MapMean / c.P5Mean)), p95 = GeoMean(cases.Select(c => c.MapP95 / c.P5P95));
        TestContext.Out.WriteLine($"map preview / phase 5: mean {mean:0.000} p95 {p95:0.000}");
        Assert.Multiple(() =>
        {
            Assert.That(WorseThanTractorOnly(cases), Is.Empty, "worse than tractor-only");
            Assert.That(mean, Is.LessThanOrEqualTo(map == "regraded" ? 1.03 : 1.02), "mean, on the whole");
            // a stretch regraded since the map was logged is only found when the tractor gets there: coming to it the
            // plan is made for the ground the map promises (8 Dec 2026: 1.065, the side hill's 3-point at 12 mph 3.9 cm
            // at its p95 with phase 5, 6.5 with the map, 13.7 with tractor-only; 9 Dec, with phase 5b's slope smoothing,
            // 1.025 on its mean and 1.096 at its p95: T accepted both)
            Assert.That(p95, Is.LessThanOrEqualTo(map == "regraded" ? 1.11 : 1.02), "p95, on the whole");
        });
    }
}
