// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Runtime.InteropServices;

namespace AgOpenWeb.FieldJobScenarios.Tests;

/// <summary>
/// Fork only. The job harness waits <see cref="JobRun.PaceMs"/> after every fix (official #975: one at a time, as a
/// receiver sends them). On Windows a wait is rounded up to the system timer's tick, 15.6 ms unless a process asks
/// for less, so <c>Task.Delay(1)</c> took about 16 ms: at pace 1 every job ran ten times slower than on Linux, and
/// the mini PC's night no longer fitted (2026-11-28: farm 159.5 min, was about 20; the extras ran out of time). Asking
/// Windows for a 1 ms timer (<c>timeBeginPeriod</c>, for this process only since Windows 10 2004) gives the
/// harness the pace it asks for. Elsewhere it does nothing.
/// </summary>
internal static class WindowsTimer
{
    private static int _asked;

    [DllImport("winmm.dll")]
    private static extern uint timeBeginPeriod(uint uPeriod);

    /// <summary>Asks once for a 1 ms timer on Windows; true when Windows granted it (0 = TIMERR_NOERROR).</summary>
    public static bool OneMillisecond()
    {
        if (!OperatingSystem.IsWindows()) return false;
        if (Interlocked.Exchange(ref _asked, 1) == 1) return true;
        try { return timeBeginPeriod(1) == 0; }
        catch (Exception e) when (e is DllNotFoundException or EntryPointNotFoundException) { return false; }
    }
}
