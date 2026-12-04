// AgOpenWeb
// Copyright (C) 2024-2025 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.GPS;

namespace AgOpenWeb.Services
{
    /// <summary>
    /// Core GPS simulation service.
    /// Simulates GPS position updates based on steering input and vehicle movement.
    /// <para>Its wheels stop at the tractor's lock (Vehicle &gt; Max Steer Angle, <see cref="LimitSteerAngle"/>;
    /// fork only): the sim bar let them go to 40 degrees, and the L / R keys further, whatever the tractor's
    /// own lock, so the simulated tractor turned tighter than the real one can, and a trailed implement folded
    /// against it. Given no configuration (a test's own simulator) nothing is limited, as before.</para>
    /// </summary>
    public class GpsSimulationService : IGpsSimulationService
    {
        /// <summary>The furthest the simulated wheels turn whatever the profile says (degrees): the turn goes
        /// with the angle's tangent, which has no end at 90 (the setting's slider goes that far).</summary>
        public const double SteerLimitMaxDegrees = 80.0;

        /// <summary>The limit with no usable Max Steer Angle (degrees): the sim bar's range before.</summary>
        public const double SteerLimitDefaultDegrees = 40.0;

        /// <summary>How far the simulated wheels turn either way for a tractor with this Max Steer Angle.</summary>
        public static double SteerLimit(double maxSteerAngle) =>
            double.IsFinite(maxSteerAngle) && maxSteerAngle >= 1.0
                ? Math.Min(maxSteerAngle, SteerLimitMaxDegrees)
                : SteerLimitDefaultDegrees;

        /// <summary>A steer angle asked of the simulator, held to the tractor's lock; one that is no number
        /// is straight ahead.</summary>
        public static double LimitSteerAngle(double degrees, double maxSteerAngle)
        {
            if (!double.IsFinite(degrees)) return 0;
            double limit = SteerLimit(maxSteerAngle);
            return Math.Clamp(degrees, -limit, limit);
        }

        private readonly ConfigurationStore? _config; // null: a simulator of its own, nothing limited

        public GpsSimulationService(ConfigurationStore? config = null) => _config = config;

        private Wgs84 _currentPosition;
        private double _headingRadians;
        private double _steerAngle;
        private double _steerAngleAverage;
        private double _stepDistance;
        // Monotonic timestamp of the previous Tick (0 = none yet). Used to scale the
        // per-tick advance by REAL elapsed time so motion is independent of tick
        // cadence — see the dt-scaling note in Tick.
        private long _lastTickTimestamp;
        private bool _isAcceleratingForward;
        private bool _isAcceleratingBackward;
        private Wgs84 _initialPosition;

        // Constants from original code
        private const double DegreesToRadians = 0.0165329252; // π/180
        private const double TwoPI = Math.PI * 2.0;
        private const double SimulatedHdop = 0.7;
        private const int SimulatedSatellites = 12;

        public event EventHandler<GpsSimulationEventArgs>? GpsDataUpdated;

        public Wgs84 CurrentPosition => _currentPosition;
        public double HeadingRadians => _headingRadians;

        public double StepDistance
        {
            get => _stepDistance;
            set => _stepDistance = value;
        }

        public double SteerAngle
        {
            get => _steerAngle;
            set => _steerAngle = value;
        }

        public double SteerAngleAverage => _steerAngleAverage;

        public bool IsAcceleratingForward
        {
            get => _isAcceleratingForward;
            set => _isAcceleratingForward = value;
        }

        public bool IsAcceleratingBackward
        {
            get => _isAcceleratingBackward;
            set => _isAcceleratingBackward = value;
        }

        public GpsSimulationService()
        {
            _currentPosition = new Wgs84();
            _initialPosition = new Wgs84();
            _headingRadians = 0;
            _steerAngle = 0;
            _steerAngleAverage = 0;
            _stepDistance = 0;
            _lastTickTimestamp = 0;
            _isAcceleratingForward = false;
            _isAcceleratingBackward = false;
        }

        public void Initialize(Wgs84 startPosition)
        {
            _currentPosition = startPosition;
            _initialPosition = startPosition;
            _headingRadians = 0;
            _steerAngle = 0;
            _steerAngleAverage = 0;
            _stepDistance = 0;
            _lastTickTimestamp = 0;
            _isAcceleratingForward = false;
            _isAcceleratingBackward = false;
        }

        /// <summary>
        /// Seconds of travel in one <see cref="StepDistance"/>: AgOpenGPS's CSim moves a step
        /// per tick of its 93 ms simulator timer and reports 4 * stepDistance * 10 km/h, which
        /// is one step every 0.09 s.
        /// </summary>
        public const double StepSeconds = 3.6 / 40.0;

        private const double TimerSeconds = 1.0 / 30.0; // _simulatorTimer interval (33 ms)

        public void Tick(double steerAngleDegrees)
        {
            // Advance by wall-clock time, not by tick count. The timer ticks every 33 ms (and
            // unevenly under the headless host's threading timer), so a step per tick, or a
            // step per 33 ms, covers ground 2.7 times faster than the reported speed (#328).
            // The interval is clamped to absorb the first tick after start and any long pause
            // without a position jump.
            double dtSeconds = TimerSeconds;
            long nowTs = System.Diagnostics.Stopwatch.GetTimestamp();
            if (_lastTickTimestamp != 0)
            {
                dtSeconds = (nowTs - _lastTickTimestamp) / (double)System.Diagnostics.Stopwatch.Frequency;
                dtSeconds = Math.Clamp(dtSeconds, TimerSeconds * 0.25, TimerSeconds * 4.0);
            }
            _lastTickTimestamp = nowTs;
            Tick(steerAngleDegrees, dtSeconds);
        }

        /// <summary>Advance the simulation by <paramref name="dtSeconds"/> at the reported speed.</summary>
        public void Tick(double steerAngleDegrees, double dtSeconds)
        {
            // The wheels stop at the tractor's lock, whoever asks (the sim bar, a key, guidance, a harness).
            _steerAngle = _config == null
                ? steerAngleDegrees
                : LimitSteerAngle(steerAngleDegrees, _config.Vehicle.MaxSteerAngle);

            // Smooth the steer angle (original algorithm from CSim.DoSimTick)
            SmoothSteerAngle();
            // The smoothed angle too: with the lock set lower under a turn it came down 6 degrees a step, and the
            // simulator turned past the new lock for those steps (Sourcery on fork #434).
            if (_config != null) _steerAngleAverage = LimitSteerAngle(_steerAngleAverage, _config.Vehicle.MaxSteerAngle);

            double scale = dtSeconds / StepSeconds;
            double effectiveStep = _stepDistance * scale;

            // Calculate heading change based on steering angle
            // Using simplified bicycle model: heading_change = step_distance * tan(steer_angle) / 2
            double headingChange = effectiveStep * Math.Tan(_steerAngleAverage * DegreesToRadians) / 2.0;
            _headingRadians += headingChange;

            // Normalize heading to [0, 2π)
            while (_headingRadians >= TwoPI)
                _headingRadians -= TwoPI;
            while (_headingRadians < 0)
                _headingRadians += TwoPI;

            // Calculate speed (km/h) from step distance (the speed SETTING, not the
            // time-scaled step — reported speed stays steady for the dead-reckoner).
            // Original: Math.Abs(Math.Round(4 * stepDistance * 10, 2))
            double speedKmh = Math.Round(4.0 * _stepDistance * 10.0, 2);

            // Calculate next position using WGS84 bearing/distance
            _currentPosition = _currentPosition.CalculateNewPostionFromBearingDistance(_headingRadians, effectiveStep);

            // Simulate altitude
            double altitude = SimulateAltitude(_currentPosition);

            // Handle acceleration
            UpdateAcceleration();

            // Build simulated GPS data package
            // NOTE: LocalPosition conversion is NOT done here - WinForms wrapper handles it
            // because LocalPlane initialization is a UI concern
            var data = new SimulatedGpsData
            {
                Position = _currentPosition,
                LocalPosition = new GeoCoord(),  // Will be filled by WinForms wrapper
                HeadingRadians = _headingRadians,
                HeadingDegrees = ToDegrees(_headingRadians),
                SpeedKmh = speedKmh,
                SteerAngleDegrees = _steerAngleAverage,
                Hdop = SimulatedHdop,
                Altitude = altitude,
                SatellitesTracked = SimulatedSatellites,
                StepDistance = _stepDistance
            };

            // Raise event
            GpsDataUpdated?.Invoke(this, new GpsSimulationEventArgs(data));
        }

        public void Reset()
        {
            _currentPosition = _initialPosition;
            _headingRadians = 0;
            _steerAngle = 0;
            _steerAngleAverage = 0;
            _stepDistance = 0;
            _lastTickTimestamp = 0;
            _isAcceleratingForward = false;
            _isAcceleratingBackward = false;
        }

        public void SetHeading(double headingRadians)
        {
            _headingRadians = headingRadians;

            // Normalize heading to [0, 2π)
            while (_headingRadians >= TwoPI)
                _headingRadians -= TwoPI;
            while (_headingRadians < 0)
                _headingRadians += TwoPI;
        }

        /// <summary>
        /// Smooth steer angle using original CSim algorithm
        /// </summary>
        private void SmoothSteerAngle()
        {
            double diff = Math.Abs(_steerAngle - _steerAngleAverage);

            if (diff > 11)
            {
                if (_steerAngleAverage >= _steerAngle)
                {
                    _steerAngleAverage -= 6.0;
                }
                else
                {
                    _steerAngleAverage += 6.0;
                }
            }
            else if (diff > 5)
            {
                if (_steerAngleAverage >= _steerAngle)
                {
                    _steerAngleAverage -= 2.0;
                }
                else
                {
                    _steerAngleAverage += 2.0;
                }
            }
            else if (diff > 1)
            {
                if (_steerAngleAverage >= _steerAngle)
                {
                    _steerAngleAverage -= 0.5;
                }
                else
                {
                    _steerAngleAverage += 0.5;
                }
            }
            else
            {
                _steerAngleAverage = _steerAngle;
            }
        }

        /// <summary>
        /// Update step distance based on acceleration state
        /// Speed range: -10 to +25 kph
        /// stepDistance = speedKph / 40, so:
        ///   +25 kph = 0.625 stepDistance
        ///   -10 kph = -0.25 stepDistance
        /// </summary>
        private void UpdateAcceleration()
        {
            const double MaxForwardStep = 0.625;   // 25 kph
            const double MaxReverseStep = -0.25;   // -10 kph
            const double AccelStep = 0.03;         // Faster acceleration
            const double DecelStep = 0.02;         // Slightly slower deceleration

            if (_isAcceleratingForward)
            {
                _isAcceleratingBackward = false;
                _stepDistance += AccelStep;
                if (_stepDistance > MaxForwardStep)
                {
                    _stepDistance = MaxForwardStep;
                    _isAcceleratingForward = false;
                }
            }

            if (_isAcceleratingBackward)
            {
                _isAcceleratingForward = false;
                _stepDistance -= DecelStep;
                if (_stepDistance < MaxReverseStep)
                {
                    _stepDistance = MaxReverseStep;
                    _isAcceleratingBackward = false;
                }
            }
        }

        /// <summary>
        /// Simulate altitude based on latitude/longitude.
        /// Original algorithm from CSim.SimulateAltitude.
        /// </summary>
        private double SimulateAltitude(Wgs84 position)
        {
            double temp = Math.Abs(position.Latitude * 100);
            temp -= (int)temp;
            temp *= 100;
            double altitude = temp + 200;

            temp = Math.Abs(position.Longitude * 100);
            temp -= (int)temp;
            temp *= 100;
            altitude += temp;

            return altitude;
        }

        /// <summary>
        /// Convert radians to degrees
        /// </summary>
        private double ToDegrees(double radians)
        {
            return radians * (180.0 / Math.PI);
        }
    }
}
