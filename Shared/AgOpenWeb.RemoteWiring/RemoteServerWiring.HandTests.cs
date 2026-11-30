// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Globalization;
using AgOpenWeb.Services.HandTests;

namespace AgOpenWeb.RemoteWiring;

// Fork only: the guided hand tests' web commands (Docs/HAND_TESTS.md). Each goes to HandTestService; the view
// model is not involved. They need control like every command (an observer sees the test and changes nothing).
public static partial class RemoteServerWiring
{
    /// <summary>The hand test service's state for the page (its snapshot, made on the host loop).</summary>
    internal static void WireHandTests(AgOpenWeb.RemoteServer.RemoteServerHost server, HandTestService? tests)
    {
        if (tests is null) return;
        server.HandTestsProvider = () => { var s = tests.Snapshot; return (s.Version, s.Json); };
    }

    /// <summary>
    /// A <c>handtest.*</c> command, on the host loop:
    /// <c>handtest.load|json</c> (a pack file picked on the page), <c>handtest.start|id</c>, <c>handtest.step|n</c>
    /// (show step n, from 0), <c>handtest.mark|n|ok|not|none</c>, <c>handtest.note|text</c>,
    /// <c>handtest.finish|passed|failed</c> and <c>handtest.stop</c>. A refusal is a toast.
    /// </summary>
    internal static void HandTestCommand(HandTestService tests, AgOpenWeb.RemoteServer.RemoteServerHost server, string cmd, string arg)
    {
        var inv = CultureInfo.InvariantCulture;
        switch (cmd)
        {
            case "handtest.load":
            {
                var refusal = tests.Load(arg);
                server.ShowToast(refusal is null
                    ? string.Create(inv, $"Hand tests loaded: {tests.Pack!.Tests.Count} tests")
                    : "Hand tests not loaded: " + refusal);
                return;
            }
            case "handtest.start":
                if (!int.TryParse(arg, NumberStyles.Integer, inv, out var id)) return;
                if (tests.Begin(id) is { } notStarted) server.ShowToast(notStarted);
                return;
            case "handtest.step":
                if (int.TryParse(arg, NumberStyles.Integer, inv, out var step)) tests.GoTo(step);
                return;
            case "handtest.mark":
            {
                var p = arg.Split('|');
                if (p.Length != 2 || !int.TryParse(p[0], NumberStyles.Integer, inv, out var n)) return;
                var mark = p[1] switch { "ok" => HandTestMark.AsExpected, "not" => HandTestMark.NotAsExpected, _ => HandTestMark.None };
                tests.Mark(n, mark);
                return;
            }
            case "handtest.note":
                tests.SetNote(arg);
                return;
            case "handtest.finish":
                if (arg is "passed" or "failed") tests.Finish(arg == "passed");
                return;
            case "handtest.stop":
                tests.Stop();
                return;
        }
    }
}
