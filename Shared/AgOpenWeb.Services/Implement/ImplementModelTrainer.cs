// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Threading;
using AgOpenWeb.Models.ImplementSteer;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.Implement;

/// <summary>
/// Trains the stronger learning's model (phase 11 of the passive implement steering plan, <see cref="LearnedSlip"/>)
/// away from the GPS cycle: "retrained every few minutes in the background while working". A training is a few hundred
/// milliseconds to a few seconds of arithmetic on the last half hour of replays; in the GPS cycle it would hold the
/// steering up.
///
/// <para><b>Thread.</b> Its own thread, below normal priority, started by <see cref="Start"/> and ended by
/// <see cref="Stop"/> (both from the backend's start and stop, <c>WebBackend</c>). <see cref="Train"/> is called by the
/// GPS cycle's worker: it puts the job in a slot of one (a newer job takes the place of one not yet started, which is
/// answered with no model) and returns. The trainer's thread takes the job, trains, and calls the job's answer on its own
/// thread; <see cref="LearnedSlip"/> takes the model across with one interlocked write and the cycle picks it up at its
/// next replay. A job left when the trainer stops is answered with no model, so the learning never waits for an answer
/// that will not come.</para>
/// </summary>
public sealed class ImplementModelTrainer : ISlipModelTrainer, IDisposable
{
    private sealed record Job(double[] Miss, double[] Sens, double[] X, int N, Action<SparseGp?> Done);

    private readonly ILogger? _log;
    private readonly object _gate = new();
    private Job? _job;
    private Thread? _thread;
    private bool _stopping;

    public ImplementModelTrainer(ILoggerFactory? logs = null) => _log = logs?.CreateLogger("ImplementSteer");

    /// <summary>Trainings finished, and how long the last one took (milliseconds): for the log and the tests.</summary>
    public int Finished { get; private set; }
    public double LastMs { get; private set; }

    public void Start()
    {
        lock (_gate)
        {
            if (_thread is not null) return;
            _stopping = false;
            _thread = new Thread(Run) { IsBackground = true, Priority = ThreadPriority.BelowNormal, Name = "Implement model trainer" };
            _thread.Start();
        }
    }

    public void Stop()
    {
        Thread? t;
        Job? left;
        lock (_gate)
        {
            _stopping = true;
            left = _job; _job = null;
            t = _thread; _thread = null;
            Monitor.PulseAll(_gate);
        }
        left?.Done(null);
        t?.Join(TimeSpan.FromSeconds(5));
    }

    public void Dispose() => Stop();

    public void Train(double[] miss, double[] sens, double[] x, int n, Action<SparseGp?> done)
    {
        Job? replaced;
        lock (_gate)
        {
            if (_thread is null || _stopping) { replaced = null; done(null); return; }
            replaced = _job;
            _job = new Job(miss, sens, x, n, done);
            Monitor.PulseAll(_gate);
        }
        replaced?.Done(null);
    }

    private void Run()
    {
        while (true)
        {
            Job job;
            lock (_gate)
            {
                while (_job is null && !_stopping) Monitor.Wait(_gate);
                if (_stopping) return;
                job = _job!;
                _job = null;
            }
            SparseGp? model = null;
            long t0 = Environment.TickCount64;
            try { model = SparseGp.Train(job.Miss, job.Sens, job.X, job.N, LearnedSlip.Blocks); }
            catch (Exception ex) { _log?.LogWarning(ex, "[Implement steer] The stronger learning's training failed"); }
            LastMs = Environment.TickCount64 - t0;
            Finished++;
            _log?.LogDebug("[Implement steer] Stronger learning trained on {N} replays in {Ms} ms: {Model}", job.N, LastMs,
                model is null ? "no pattern beyond the linear model" : $"{model.M} points, explains {model.Explained:P0}");
            try { job.Done(model); }
            catch (Exception ex) { _log?.LogWarning(ex, "[Implement steer] The stronger learning's model could not be handed over"); }
        }
    }
}
