// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Runtime.InteropServices;

namespace AgOpenWeb.FieldJobScenarios.Tests;

/// <summary>
/// Fork only. The job harness waits <see cref="JobRun.PaceMs"/> after every fix (official #975: one at a time, as a
/// receiver sends them). On Windows a wait is rounded up to the system timer's tick, 15.6 ms unless a process asks
/// for less, so <c>Task.Delay(1)</c> took about 16 ms: at pace 1 every job ran ten times slower than on Linux, and
/// the mini PC's night no longer fitted (2026-11-28: farm 159.5 min, was about 20; the extras ran out of time). Asking
/// Windows for a 1 ms timer (<c>timeBeginPeriod</c>) gives the harness the pace it asks for. It is asked only on
/// Windows 10 2004 and later, where it holds for this process alone (before, it changed the timer of every program
/// on the PC), and given back when the process ends. Elsewhere it does nothing. A refusal is said in each job's
/// steps (<see cref="Refused"/>), so a slow run says why.
/// </summary>
internal static class WindowsTimer
{
    private static readonly object Gate = new();
    private static bool _asked;
    private static string? _refused;

    [DllImport("winmm.dll")]
    private static extern uint timeBeginPeriod(uint uPeriod);

    [DllImport("winmm.dll")]
    private static extern uint timeEndPeriod(uint uPeriod);

    /// <summary>Why Windows did not give the 1 ms timer; null when it did, or not on Windows.</summary>
    public static string? Refused { get { OneMillisecond(); return _refused; } }

    /// <summary>Asks once for a 1 ms timer on Windows; true when Windows granted it (0 = TIMERR_NOERROR).</summary>
    public static bool OneMillisecond()
    {
        if (!OperatingSystem.IsWindows()) return false;
        lock (Gate)
        {
            if (_asked) return _refused == null;
            _asked = true;
            if (!OperatingSystem.IsWindowsVersionAtLeast(10, 0, 19041))
            {
                _refused = "Windows before 10 2004, where the 1 ms timer would be every program's: not asked";
                return false;
            }
            try
            {
                uint r = timeBeginPeriod(1);
                if (r != 0) { _refused = $"timeBeginPeriod(1) answered {r}"; return false; }
            }
            catch (Exception e) when (e is DllNotFoundException or EntryPointNotFoundException)
            {
                _refused = "winmm.dll has no timeBeginPeriod: " + e.GetType().Name;
                return false;
            }
            AppDomain.CurrentDomain.ProcessExit += (_, _) => timeEndPeriod(1);
            return true;
        }
    }
}
