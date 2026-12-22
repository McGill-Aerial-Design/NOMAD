// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Windows.Forms;
using MissionPlanner;
using JoystickBase = MissionPlanner.Joystick.JoystickBase;
using IMyJoystickState = MissionPlanner.Joystick.IMyJoystickState;
namespace NOMAD.MissionPlanner
{
    // Poll the acquired wrapper only. start() would start MP's flight RC override loop.
    public sealed partial class NomadJoystickService : IDisposable
    {
        private NOMADConfig _config;
        private Timer _timer;
        private readonly Dictionary<string, JoystickBase> _devices = new Dictionary<string, JoystickBase>(StringComparer.OrdinalIgnoreCase);
        private static readonly Dictionary<string, PropertyInfo> AxisProps = BuildAxisMap();
        private long _lastAcquire = -1, _lastTick;
        // While a preflight test runs, the controls only show on screen and their actions do not run.
        internal static GroundInputTest Test { get; set; }
        private bool _testing;
        // A test can use a longer time to check the order on a slow PC.
        internal static int ExitWaitMs = 500;
        // The exit can run while the timer still ticks. From then on, no control moves a payload.
        private volatile bool _exiting;
        public NomadJoystickService(NOMADConfig config) { _config = config ?? throw new ArgumentNullException(nameof(config)); }
        public static IReadOnlyList<string> AxisNames => InputBinding.Axes;
        public bool NeedsToRun() => InputBinding.Parse(_config.Inputs).Any(binding => binding.Enabled);
        public void Start()
        {
            Stop(); _lastTick = Stopwatch.GetTimestamp(); _lastAcquire = -1;
            _timer = new Timer { Interval = 50 }; _timer.Tick += OnTick; _timer.Start();
        }
        public void Stop() => Stop(true);
        private void Stop(bool safe)
        {
            ResetInputs(safe);
            _timer?.Stop(); _timer?.Dispose(); _timer = null;
            foreach (var handle in _devices.Values) { var device = handle; ReleaseJoy(ref device); }
            _devices.Clear();
        }
        public void RestartWithConfig() { Stop(); if (NeedsToRun()) { Start(); } }
        public void UpdateConfig(NOMADConfig config)
        { Stop(); _config = config ?? throw new ArgumentNullException(nameof(config)); if (NeedsToRun()) { Start(); } }
        // The plugin exit, which can run on Mission Planner's plugin thread. A payload that a control holds right now goes to
        // Safe before the output retires. A latched payload stays: a program that closes must not move it. The wait has a limit,
        // because a stalled link must not stop Mission Planner from closing. Mission Planner closes the link after this, and a
        // written frame can still be lost then. A Safe without its own ACK does not end, so the wait uses its full time and
        // keeps the link open after the write.
        public void Dispose()
        {
            _exiting = true;
            _ = SendPayloadEvents(_held.Select(held => (held.Id, "safe", held.Input)).ToList(), _inputRevision);
            PayloadController.Current?.WaitForPendingAsync(ExitWaitMs).Wait();
            Stop(false);
        }
        public static IList<string> EnumerateDevices()
        {
            try { return JoystickBase.getDevices(); }
            catch (Exception error) { Log.Debug("HID enumeration failed: " + error.Message); return new List<string>(); }
        }
        internal static string ResolveDeviceName(string configured, IList<string> available)
        {
            if (string.IsNullOrWhiteSpace(configured) || available == null) { return null; }
            var matches = available.Where(name => string.Equals(name, configured, StringComparison.OrdinalIgnoreCase)).ToArray();
            return matches.Length == 1 ? matches[0] : null;
        }
        internal static JoystickBase CreateAndAcquire(string name)
        {
            var device = JoystickBase.Create(() => MainV2.comPort);
            try { if (device.AcquireJoystick(name)) { return device; } }
            catch (Exception error) { Log.Debug("HID acquire failed: " + error.Message); }
            ReleaseJoy(ref device); return null;
        }
        internal static void ReleaseJoy(ref JoystickBase device)
        {
            if (device == null) { return; }
            try { device.UnAcquireJoyStick(); } catch { }
            try { device.Dispose(); } catch { }
            device = null;
        }
        internal bool ObserveTest(IDictionary<string, IMyJoystickState> samples)
        {
            bool testing = Test?.Suppresses(_config) == true;
            if (testing != _testing)
            {
                // At the start, a payload that a control holds right now goes to Safe. The others keep their state, and they
                // still go to Safe when their device is lost.
                var kept = _touched.Where(touched => !testing || !_states.TryGetValue(touched.Input, out var state) || state.Direction == 0).ToList();
                _touched.ExceptWith(kept);
                // Each control must return to neutral before it acts again, on both sides of a test.
                ResetInputs(testing); _touched.UnionWith(kept); _testing = testing;
                // A centered axis keeps its payload where it is until the operator moves the axis.
                if (!testing)
                {
                    foreach (var binding in InputBinding.Parse(_config.Inputs).Where(binding => binding.Enabled && binding.Continuous))
                    { _positions[binding.Id] = 0.5; }
                }
            }
            // The page also shows the controls while the aircraft is armed.
            Test?.Observe(samples);
            if (!testing) { return false; }
            var lost = _touched.Where(touched => Test.Lost(touched.Input)).ToList();
            if (lost.Count > 0)
            {
                _touched.ExceptWith(lost);
                _ = SendPayloadEvents(lost.Select(touched => (touched.Id, "safe", touched.Input)).ToList(), System.Threading.Interlocked.Read(ref _inputRevision));
            }
            return true;
        }
        internal static IMyJoystickState SafeGetState(JoystickBase device)
        { try { return device?.GetCurrentState(); } catch { return null; } }
        private void OnTick(object sender, EventArgs args)
        {
            if (_exiting) { return; }
            try
            {
                long now = Stopwatch.GetTimestamp();
                if (_lastAcquire < 0 || (now - _lastAcquire) / (double)Stopwatch.Frequency > 3)
                {
                    _lastAcquire = now;
                    var available = EnumerateDevices();
                    foreach (string name in _devices.Keys.ToArray())
                    {
                        if (ResolveDeviceName(name, available) != null) { continue; }
                        var retired = _devices[name]; _devices.Remove(name); ReleaseJoy(ref retired);
                    }
                    foreach (string name in InputBinding.Parse(_config.Inputs).Where(binding => binding.Enabled)
                        .Select(binding => binding.Device).Distinct(StringComparer.OrdinalIgnoreCase))
                    {
                        if (_devices.ContainsKey(name) || ResolveDeviceName(name, available) == null) { continue; }
                        var device = CreateAndAcquire(name);
                        if (device != null) { _devices.Add(name, device); }
                    }
                }
                var samples = new Dictionary<string, IMyJoystickState>(StringComparer.OrdinalIgnoreCase);
                foreach (var item in _devices.ToArray())
                {
                    var sample = SafeGetState(item.Value); samples[item.Key] = sample;
                    if (sample == null) { var device = item.Value; _devices.Remove(item.Key); ReleaseJoy(ref device); }
                }
                float dt = (float)((now - _lastTick) / (double)Stopwatch.Frequency); _lastTick = now;
                if (ObserveTest(samples)) { return; }
                TranslateInputs(samples, dt > 0 && dt <= 0.5f ? dt : 0.05f);
            }
            catch (Exception error) { ResetInputs(!_exiting); Log.Error("HID input failed: " + error.Message); }
        }
    }
}
