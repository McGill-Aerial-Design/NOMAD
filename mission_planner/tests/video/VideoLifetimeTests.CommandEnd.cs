// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Runtime.Remoting.Messaging;
using System.Runtime.Remoting.Proxies;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using MissionPlanner.Comms;
using NOMAD.MissionPlanner;
using Setpoint = MAVLink.mavlink_set_position_target_local_ned_t;

// The end of a NOMAD flight command, observed as MAVLink packets that a loopback aircraft received.
internal static partial class VideoLifetimeTests
{
    // The link of the peer: a write can wait (a stalled TCP link) or fail (a serial write timeout).
    private sealed class FaultLink : RealProxy
    {
        private readonly ICommsSerial _link;
        internal readonly ManualResetEventSlim Entered = new ManualResetEventSlim(), Release = new ManualResetEventSlim();
        // CloseInWrite: the link closes and the write says nothing, as Mission Planner's TCP link does.
        internal volatile bool Stall, CloseInWrite;
        internal volatile Exception Fault;
        private long _writtenTicks;
        // Stopwatch time after the last write returned.
        internal long WrittenTicks => Interlocked.Read(ref _writtenTicks);
        // IsOpen throws on this thread only: the peer reads the same link on its own thread.
        internal volatile Thread StateFault;

        internal FaultLink(ICommsSerial link) : base(typeof(ICommsSerial)) { _link = link; }

        public override IMessage Invoke(IMessage message)
        {
            var call = (IMethodCallMessage)message;
            try
            {
                if (call.MethodName == "Write")
                {
                    if (Stall) { Entered.Set(); Release.Wait(); }  // Dispose of the flight releases it.
                    if (Fault != null) { throw Fault; }
                    if (CloseInWrite)
                    {
                        _link.Close();
                        return new ReturnMessage(null, null, 0, call.LogicalCallContext, call);
                    }
                }
                if (call.MethodName == "get_IsOpen" && StateFault == Thread.CurrentThread)
                { throw new ObjectDisposedException("Injected link state fault"); }
                var args = call.Args;
                object result = call.MethodBase.Invoke(_link, args);
                if (call.MethodName == "Write") { Interlocked.Exchange(ref _writtenTicks, Stopwatch.GetTimestamp()); }
                return new ReturnMessage(result, args, args.Length, call.LogicalCallContext, call);
            }
            catch (System.Reflection.TargetInvocationException error) { return new ReturnMessage(error.InnerException, call); }
            catch (Exception error) { return new ReturnMessage(error, call); }
        }
    }

    // Fly follow or fly to here of a real player and plugin object, on a loopback aircraft (system 201, component 42).
    private sealed class FlyingCommand : IDisposable
    {
        internal readonly TrackingPeer Peer = new TrackingPeer();
        internal readonly FaultLink Link;
        internal readonly ConcurrentQueue<Setpoint> Wire = new ConcurrentQueue<Setpoint>();
        internal readonly EmbeddedVideoPlayer Player;
        internal readonly NOMADPlugin Plugin = new NOMADPlugin();
        internal readonly TargetFollowController Follow;
        internal readonly string Name;
        private readonly PlannedGoToController _goTo;
        private readonly bool _follows;
        private readonly object _epoch = new object();
        private int _markers;
        private long _holdTicks, _firstTicks;
        // Stopwatch times when the aircraft read each obstacle message.
        internal readonly ConcurrentQueue<long> Points = new ConcurrentQueue<long>();

        // Stopwatch time when the aircraft read the first zero-velocity setpoint; 0 before that.
        internal long HoldTicks => Interlocked.Read(ref _holdTicks);
        // The same for the first setpoint of any kind.
        internal long FirstTicks => Interlocked.Read(ref _firstTicks);
        internal string Status => _follows ? Follow.Status : _goTo.Status;
        internal bool Active => _follows ? Follow.Active : _goTo.Active;
        internal string Sent => string.Join("; ", Wire.Select(value => value.vx.ToString("0.0") + " N to " +
            value.target_system)) + " (" + Status + ")";

        internal FlyingCommand(bool follow)
        {
            _follows = follow; Name = follow ? "fly follow" : "fly to here";
            Link = new FaultLink(Peer.Connection.BaseStream);
            // The property closes the stream that it replaces.
            SetField(Peer.Connection, "_baseStream", Link.GetTransparentProxy());
            foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .5) })
            {
                Peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value,
                    MAVLink.MAV_PARAM_TYPE.REAL32, null);
            }
            Peer.Observer = (packet, ticks) =>
            {
                if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_LOCAL_NED)
                {
                    var setpoint = packet.ToStructure<Setpoint>();
                    Interlocked.CompareExchange(ref _firstTicks, ticks, 0);
                    Wire.Enqueue(setpoint);
                    if (setpoint.vx == 0 && setpoint.vy == 0) { Interlocked.CompareExchange(ref _holdTicks, ticks, 0); }
                }
                else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.OBSTACLE_DISTANCE_3D) { Points.Enqueue(ticks); }
                else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT) { Interlocked.Increment(ref _markers); }
            };
            NOMADPlugin.WatchConnection();  // As NOMADPlugin.Init, before the player.
            var shutdown = new CancellationTokenSource();
            // Not started: no frame timer runs, so each update is one that the test asks for.
            Player = new EmbeddedVideoPlayer(FollowLens, true, shutdown.Token, () => new FakeVideoPipeline(), Peer.Config,
                createTracker: (token, mode) => new FakeVisualTracker());
            SetField(Plugin, "_videoShutdown", shutdown);
            SetField(Plugin, "_config", Peer.Config);
            var profiles = new NOMADProfiles(Peer.Config);
            // Each flight is a different first start, so it has its own file.
            SetField(profiles, "_path", System.IO.Path.Combine(_videoUserData, Guid.NewGuid().ToString("N") + ".json"));
            SetField(Plugin, "_profiles", profiles);
            Follow = GetField<TargetFollowController>(Player, "_flightFollow");
            _goTo = GetField<PlannedGoToController>(Player, "_goTo");
            Check(Follow.Map.Integrate(FollowCamera(_epoch, Stopwatch.GetTimestamp()), PointScan(new List<double[]>()), 1),
                "The map did not take its first scan");
            SetField(Player, "_goToLast", !follow);  // As StartGoTo and StartFlyFollow: whose status shows.
        }

        internal void Start()
        {
            Position();
            Follow.ObstacleTicks = Stopwatch.GetTimestamp();
            string refusal = Begin();
            Check(refusal == null, Name + " did not start: " + refusal);
        }

        internal void Refused(string expected)
        {
            Position();
            Follow.ObstacleTicks = Stopwatch.GetTimestamp();
            string refusal = Begin();
            Check(refusal == expected && !Active && FlightCommand.ActiveName == null, Name + " must not start: " + refusal);
        }

        internal string Begin()
        {
            if (_follows) { return Follow.Start(); }
            var goal = GoToGoal(60, 0);
            return _goTo.Start(goal.Latitude, goal.Longitude, FollowCamera(_epoch, Stopwatch.GetTimestamp()), false, true, .1);
        }

        // A new position, and at least one send period (0.1 s) since the last update. The peer sees only the selected
        // aircraft: after another selection, the update ends the command and needs no position.
        private void Position()
        {
            Peer.Pump(100);
            if (Peer.Connection.sysidcurrent == 201) { Peer.Position(45, 0, 150, 100); }
        }

        // One update: it commands a velocity north. It does not wait for the link.
        internal void Update()
        {
            if (!_follows) { GoToStep(Peer, _goTo, Follow, _epoch); return; }
            Position();
            var camera = FollowCamera(_epoch, Stopwatch.GetTimestamp());
            Follow.ObstacleTicks = Stopwatch.GetTimestamp();
            Follow.Update(true, 0, FollowLens, new Size(640, 480), ContactNorth(camera, 60), camera);
        }

        // Flies until one velocity is on the link. queued: a second one is in a stalled write and a third one waits.
        internal void Fly(bool queued)
        {
            Start(); Update();
            Peer.Until(() => Wire.Count == 1, "the first velocity of " + Name + ": " + Status);
            Check(Wire.Last().vx > .5, Name + " does not fly north: " + Sent);
            if (!queued) { return; }
            Link.Stall = true; Update();
            Check(Link.Entered.Wait(5000), "The second velocity did not reach the link: " + Status);
            Update();
            Check(Active && Follow.PendingSends == 2, "No velocity waits behind the stalled one: " + Follow.PendingSends +
                "; " + Sent);
        }

        internal void Stop() =>
            typeof(EmbeddedVideoPlayer).GetMethod("StopFollowing", Private).Invoke(Player, null);

        internal void EndStall() { Link.Stall = false; Link.Release.Set(); }

        // Every setpoint posted until now was written or dropped, and the aircraft read all that was written.
        internal void ReadAll()
        {
            Peer.Until(() => Follow.PendingSends == 0, "the end of the queued sends: " + Status);
            int seen = Volatile.Read(ref _markers);
            Peer.Connection.sendPacket(new MAVLink.mavlink_heartbeat_t(), 201, 42);
            Peer.Until(() => Volatile.Read(ref _markers) > seen, "the marker after the setpoints");
        }

        // Mission Planner runs Exit on its plugin thread while the UI thread pumps messages; then it closes the link.
        internal void ExitPlugin()
        {
            WaitUi(Task.Factory.StartNew(() => Plugin.Exit(), TaskCreationOptions.LongRunning), "plugin exit");
        }

        internal void CloseLinkAndReadAll()
        {
            Peer.Connection.Close();
            WaitUi(() => GetField<string>(Peer, "_workerState") == "closed by Mission Planner", "the aircraft to read the link");
        }

        // velocities moving setpoints and then exactly one hold, all for the aircraft that NOMAD commanded.
        internal void CheckHold(int velocities, string end)
        {
            var sent = Wire.ToArray();
            Check(sent.Length == velocities + 1 && sent.Take(velocities).All(value => value.vx > .5) &&
                sent.Last().vx == 0 && sent.Last().vy == 0 && sent.Last().vz == 0 && (sent.Last().type_mask & 1024) != 0 &&
                sent.All(value => value.target_system == 201 && value.target_component == 42),
                end + " during " + Name + " must put " + velocities + " velocities and one hold on the link, not: " + Sent);
            Check(!Active && Status.EndsWith("; zero-velocity setpoint written to the link.", StringComparison.Ordinal),
                end + " during " + Name + " wrote the hold, but the status is: " + Status);
        }

        public void Dispose()
        {
            EndStall();
            Plugin.Exit(); Player.Dispose(); Peer.Dispose();
            MediaWorkerHost.RequestStart();
        }
    }

    private static void ForBoth(Action<FlyingCommand> test)
    { foreach (bool follow in new[] { true, false }) { using (var flight = new FlyingCommand(follow)) { test(flight); } } }

    private static void CommandEndsAtExit(bool queued) => ForBoth(flight =>
    {
        flight.Fly(queued);
        if (queued)
        {
            // The velocity in the stalled write goes out; the one that waits must not.
            var exit = Task.Factory.StartNew(() => flight.Plugin.Exit(), TaskCreationOptions.LongRunning);
            WaitUi(() => !flight.Active, "the exit to end the command");
            string refusal = flight.Begin();
            Check(refusal != null, flight.Name + " started during the plugin exit");
            flight.Update();
            flight.EndStall();
            WaitUi(exit, "plugin exit");
            // On a slow computer the 500 ms can end before this test releases the link.
            WaitUi(() => flight.Follow.PendingSends == 0, "the end of the queued sends");
        }
        else
        {
            flight.ExitPlugin();
            Check(!flight.Status.EndsWith("; sending a zero-velocity setpoint.", StringComparison.Ordinal),
                "The 500 ms limit of Exit ended before the write (a slow computer?): " + flight.Status);
            // Mission Planner closes the link when Exit returns, so the write must be complete then.
            Check(flight.Status.EndsWith(" stopped: NOMAD closed; zero-velocity setpoint written to the link.",
                StringComparison.Ordinal), "Exit returned before the hold: " + flight.Status);
        }
        flight.Update();
        flight.CloseLinkAndReadAll();
        flight.CheckHold(queued ? 2 : 1, "Exit");
    });

    // Mission Planner closes the link after the exit, and a link that closes at once can lose the hold.
    // stopped: the operator stopped the command just before the exit, so its hold is already written.
    private static void CommandEndKeepsTheLinkOpen(bool stopped) => ForBoth(flight =>
    {
        flight.Fly(false);
        long closed = 0, written = 0;
        if (stopped)
        {
            flight.Stop();
            Check(SpinWait.SpinUntil(() => !FlightCommand.Commanding, 5000), "The hold was not written: " + flight.Status);
        }
        WaitUi(Task.Factory.StartNew(() =>
        {
            // Not the 500 ms of the exit: a late write on a slow computer would leave less than 100 ms of it.
            // CommandEndOnBlockedLink tests that limit.
            FlightCommand.Close(flight.Peer.Config, 5000);
            Interlocked.Exchange(ref closed, Stopwatch.GetTimestamp());
            Interlocked.Exchange(ref written, flight.Link.WrittenTicks);
        }, TaskCreationOptions.LongRunning), "the end of " + flight.Name);
        flight.ReadAll();
        flight.CheckHold(1, "Close");
        double open = (closed - written) * 1000.0 / Stopwatch.Frequency;
        Check(open >= 90, "The link could close " + open.ToString("0") + " ms after the hold of " + flight.Name);
    });

    // A TCP write has no timeout: the close goes on, and the status claims nothing until the write returned.
    private static void CommandEndOnBlockedLink() => ForBoth(flight =>
    {
        flight.Fly(true);
        var clock = Stopwatch.StartNew();
        flight.ExitPlugin();
        Check(clock.ElapsedMilliseconds >= 450 && clock.ElapsedMilliseconds < 5000,
            "Exit must wait 500 ms for a blocked link, and it took " + clock.ElapsedMilliseconds + " ms");
        Check(!flight.Active && flight.Status.EndsWith("; sending a zero-velocity setpoint.", StringComparison.Ordinal),
            "The hold waits in a blocked link, but the status is: " + flight.Status);
        // A slow exit must not make the last heartbeat too old for the hold.
        flight.Peer.Refresh();
        flight.EndStall();
        flight.ReadAll();
        flight.CheckHold(2, "Exit on a blocked link");
    });

    // One command runs at a time. A restart while the hold waits puts its velocities behind the hold, not in its place.
    private static void CommandRestartKeepsTheHold() => ForBoth(flight =>
    {
        flight.Fly(true);
        string refusal = new TargetFollowController(flight.Peer.Config).Start();
        Check(refusal == "Stop " + flight.Name + " first: one NOMAD flight command runs at a time.",
            "A second command started during " + flight.Name + ": " + refusal);
        flight.Stop();
        flight.Start(); flight.Update();
        flight.EndStall();
        flight.ReadAll();
        // The end of the first command must not free the obstacle points: the second one flies.
        Check(flight.Active && FlightCommand.Commanding, "The first hold released the points during a new " + flight.Name);
        var sent = flight.Wire.ToArray();
        Check(sent.Length == 4 && sent[2].vx == 0 && sent[3].vx > .5, "A restart of " + flight.Name +
            " must put the hold before the new velocity: " + flight.Sent);
    });

    // No thread starts: the command does not start, nothing stays queued, and the next try works. The end of a command
    // starts no thread. A fault in the end reaches neither the caller nor the exit.
    private static void CommandWithoutThreadStart() => ForBoth(flight =>
    {
        object sender = GetField<object>(flight.Follow, "_output");
        var start = GetField<Action<Thread>>(sender, "_start");
        Action<Thread> fail = thread => throw new OutOfMemoryException("Injected thread start failure");
        SetField(sender, "_start", fail);
        bool thrown = false;
        try
        {
            flight.Follow.SendObstacles(OutputController.CaptureTarget(flight.Peer.Config), new List<float[]>(), null);
        }
        catch (OutOfMemoryException) { thrown = true; }
        Check(thrown && flight.Follow.PendingSends == 0, "A failed start left " + flight.Follow.PendingSends + " posts");
        flight.Refused("NOMAD could not start its setpoint sender (OutOfMemoryException). Try again.");
        SetField(sender, "_start", start);
        flight.Fly(false);
        SetField(sender, "_start", fail);
        flight.Stop();
        flight.ReadAll();
        flight.CheckHold(1, "A stop when no thread can start");
        SetField(sender, "_start", start);
        flight.Start();
        flight.Link.StateFault = Thread.CurrentThread;
        FlightCommand.Close(flight.Peer.Config, 500);
        flight.Link.StateFault = null;
        Check(!flight.Active && flight.Status.EndsWith(" stopped: NOMAD closed; no hold sent: a fault before the write " +
            "(ObjectDisposedException). The aircraft stops after GUID_TIMEOUT (0.5 s).", StringComparison.Ordinal),
            "A fault in the end: " + flight.Status);
        Check(!FlightCommand.Commanding, "Obstacle points stay withheld after a fault");
    });

    // Each thread of the pool is busy until Release.
    private sealed class FullThreadPool
    {
        private readonly ManualResetEventSlim _release = new ManualResetEventSlim();
        private readonly int _minimum, _minimumIo, _maximum, _maximumIo;
        private readonly Task _probe;

        // True while the pool did not run a task that was queued after it became full.
        internal bool Full => !_probe.IsCompleted;

        internal FullThreadPool()
        {
            ThreadPool.GetMinThreads(out _minimum, out _minimumIo); ThreadPool.GetMaxThreads(out _maximum, out _maximumIo);
            if (!ThreadPool.SetMinThreads(2, _minimumIo) || !ThreadPool.SetMaxThreads(2, _maximumIo))
            { Release(); Check(false, "Could not limit the thread pool to 2 threads"); }
            var occupied = new CountdownEvent(2);
            for (int i = 0; i < 2; i++) { Task.Run(() => { occupied.Signal(); _release.Wait(); }); }
            // The two tasks run after the work that the pool already has. In the Settings window that work reads the
            // disk: it took more than 5 s on a slow computer. The limit only ends a test that hangs.
            if (!occupied.Wait(60000))
            { Release(); Check(false, "Other work kept the thread pool for 60 s; tasks waiting: " + occupied.CurrentCount); }
            _probe = Task.Run(() => { });
        }

        internal void Release()
        {
            _release.Set();
            ThreadPool.SetMaxThreads(_maximum, _maximumIo); ThreadPool.SetMinThreads(_minimum, _minimumIo);
        }
    }

    // .NET adds a thread to a full pool only about every 0.5 s, so no way to the hold may need the pool.
    private static void CommandEndWithFullThreadPool()
    {
        var results = new List<string>();
        bool late = false;
        foreach (string way in new[] { "operator stop", "Settings Save", "exit", "aircraft change" })
        {
            ForBoth(flight =>
            {
                long stopped = 0;
                Task<bool> watch = null;
                // Flies with an idle sender, then fills the pool. watch: the hold arrived while the pool was full.
                void Fill()
                {
                    flight.Fly(false); flight.ReadAll();
                    var pool = new FullThreadPool();
                    watch = Task.Factory.StartNew(() =>
                    {
                        bool arrived = SpinWait.SpinUntil(() => flight.HoldTicks != 0, 2000) && pool.Full;
                        pool.Release();
                        return arrived;
                    }, TaskCreationOptions.LongRunning);
                    stopped = Stopwatch.GetTimestamp();
                }
                if (way == "Settings Save")
                { OpenSettings(flight, form => { Fill(); form.DialogResult = DialogResult.OK; }); }
                else
                {
                    Fill();
                    if (way == "exit") { flight.ExitPlugin(); }
                    else if (way == "aircraft change")
                    { flight.Peer.Connection.sysidcurrent = 202; OutputController.RefreshConnection(); }
                    else { flight.Stop(); }
                }
                bool inTime = WaitUi(watch, "the hold or its time limit");
                late |= !inTime;
                results.Add(way + " of " + flight.Name + ": " + (inTime ? ((flight.HoldTicks - stopped) * 1000.0 /
                    Stopwatch.Frequency).ToString("0.0") + " ms" : "no hold while the pool was full"));
            });
        }
        string all = string.Join("; ", results);
        Console.WriteLine("  stop to hold with a full thread pool: " + all);
        Check(!late, "A full thread pool delayed the hold: " + all);
    }

    private delegate bool WindowAction(IntPtr window, IntPtr value);
    [System.Runtime.InteropServices.DllImport("user32.dll")]
    private static extern bool EnumThreadWindows(uint thread, WindowAction action, IntPtr value);
    [System.Runtime.InteropServices.DllImport("kernel32.dll")] private static extern uint GetCurrentThreadId();
    [System.Runtime.InteropServices.DllImport("user32.dll", CharSet = System.Runtime.InteropServices.CharSet.Unicode)]
    private static extern int GetClassName(IntPtr window, System.Text.StringBuilder text, int length);
    [System.Runtime.InteropServices.DllImport("user32.dll", CharSet = System.Runtime.InteropServices.CharSet.Unicode)]
    private static extern int GetDlgItemText(IntPtr box, int item, System.Text.StringBuilder text, int length);
    [System.Runtime.InteropServices.DllImport("user32.dll")]
    private static extern bool PostMessage(IntPtr window, int message, IntPtr first, IntPtr second);

    // Closes a message box of this thread and returns its text; null without a box. Nobody else closes it in a test.
    private static string CloseMessageBox()
    {
        string found = null;
        EnumThreadWindows(GetCurrentThreadId(), (window, value) =>
        {
            var text = new System.Text.StringBuilder(2000);
            GetClassName(window, text, text.Capacity);
            if (text.ToString() != "#32770") { return true; }
            GetDlgItemText(window, 0xFFFF, text, text.Capacity);
            found = text.ToString();
            PostMessage(window, 0x0010, IntPtr.Zero, IntPtr.Zero);  // WM_CLOSE
            return false;
        }, IntPtr.Zero);
        return found;
    }

    // Runs action in each open Settings window. Returns how many opened.
    private static int OpenSettings(FlyingCommand flight, Action<Form> action)
    {
        int opened = 0;
        Exception failure = null;
        Form last = null;
        using (var timer = new System.Windows.Forms.Timer { Interval = 10 })
        {
            timer.Tick += (sender, args) =>
            {
                var form = Application.OpenForms.OfType<NOMADSettingsForm>().FirstOrDefault();
                string box = CloseMessageBox();
                if (box != null) { failure = new InvalidOperationException("A message box: " + box); }
                // The box is closed, so the window can close too.
                else if (failure != null && form != null) { form.DialogResult = DialogResult.Cancel; }
                if (form == null || form == last) { return; }
                last = form; opened++;
                try { action(form); }
                catch (Exception error) { failure = error; form.DialogResult = DialogResult.Cancel; }
            };
            timer.Start();
            typeof(NOMADPlugin).GetMethod("ShowSettings", Private).Invoke(flight.Plugin, null);
            WaitUi(() => !GetField<bool>(flight.Plugin, "_savingSettings"), "Settings to close");
        }
        if (failure != null) { throw new InvalidOperationException("In Settings: " + failure.Message, failure); }
        return opened;
    }

    // The command starts while Settings is open: NOMAD does not allow that, and Save must end it all the same.
    private static void CommandEndsAtSettingsSave() => ForBoth(flight =>
    {
        long before = OutputController.Generation;
        int opened = OpenSettings(flight, form => { flight.Fly(true); form.DialogResult = DialogResult.OK; });
        Check(opened == 1, "Settings opened " + opened + " times");
        Check(!flight.Active && flight.Status.Contains(" stopped: Settings saved;"), "Save did not end " + flight.Name +
            ": " + flight.Status);
        Check(OutputController.Generation > before && !ReferenceEquals(GetField<NOMADConfig>(flight.Plugin, "_config"),
            flight.Peer.Config), "Settings Save did not apply the profile");
        flight.Update();
        flight.EndStall();
        flight.ReadAll();
        flight.CheckHold(2, "Settings Save");
    });

    // A different window changes the profile file while this window is open, through Loop, Settings and a camera change.
    private static void SettingsUseThePresentFile()
    {
        var previous = NotificationService.Shared;
        using (var service = new NotificationService())
        using (var flight = new FlyingCommand(true))
        {
            var start = GetField<NOMADProfiles>(flight.Plugin, "_profiles");
            string path = GetField<string>(start, "_path"), one = start.SelectedId;
            Newtonsoft.Json.Linq.JArray Limit(int pwm) => Newtonsoft.Json.Linq.JArray.Parse(
                "[{\"id\":\"drop\",\"name\":\"Drop\",\"behavior\":\"ServoToggle\",\"channel\":9,\"pwm_min\":1100," +
                "\"pwm_max\":" + pwm + ",\"safe_pwm\":1100}]");
            var before = start.Selected.Config;
            before.ActuatorDefinitions = Limit(1900);
            before.VideoInputs = TwoInputs().VideoInputs; before.SelectedVideoInputName = "Synthetic";
            string two = start.Add(new NOMADConfig { AircraftName = "Two", ActuatorDefinitions = Limit(1600) }).Id;
            start.SelectedId = one;
            start.Save();
            SetField(flight.Plugin, "_config", before);
            OutputController.Initialize(before); PayloadController.ApplyProfile(before);
            void OtherWindow(Action<NOMADProfiles> change)
            {
                var other = NOMADProfiles.LoadFromPaths(path, path + ".bak");
                other.SelectedId = one; change(other); other.Save();
            }
            NOMADConfig Config() => GetField<NOMADConfig>(flight.Plugin, "_config");
            int Used() => (int)GetField<NOMADConfig>(PayloadController.Current, "_config").ActuatorDefinitions[0]["pwm_max"];
            string Told() => service.Notifications.FirstOrDefault(item => item.FailedWork == "Aircraft profiles")?.Message ?? "";
            System.Windows.DependencyObject Page(Form form) =>
                ((System.Windows.Forms.Integration.ElementHost)form.Controls[0]).Child;
            string Warning(Form form) => LogicalTree(Page(form)).OfType<System.Windows.Controls.TextBlock>()
                .Select(block => block.Text).FirstOrDefault(text => text.StartsWith("WARNING: ") && text.Length > 9) ?? "no warning";
            void ClickSave(Form form) => LogicalTree(Page(form)).OfType<System.Windows.Controls.Button>()
                .Single(button => button.Content as string == "Save")
                .RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
            // All values of the aircraft, without the camera and the arrow keys, which belong to the window.
            string Values(NOMADConfig config)
            {
                var values = Newtonsoft.Json.Linq.JObject.FromObject(config);
                values.Remove("SelectedVideoInputName"); values.Remove("GimbalArrowKeysEnabled");
                return values.ToString();
            }
            string InFile() => Values(NOMADProfiles.LoadFromPaths(path, path + ".bak").Aircraft.Single(item => item.Id == one).Config);
            // Clicks the real menu item and reads the file. OpenSettings closes the message box and gives its text.
            void ExportInUse(string state)
            {
                string export = path + ".export.json", box = "no message box";
                System.IO.File.Delete(export);
                try
                {
                    OpenSettings(flight, form =>
                    {
                        SetField(form, "_askExportPath", (Func<string>)(() => export));
                        GetField<System.Windows.Controls.MenuItem>(form, "_exportInUse").RaiseEvent(
                            new System.Windows.RoutedEventArgs(System.Windows.Controls.MenuItem.ClickEvent));
                    });
                }
                catch (InvalidOperationException error) { box = error.Message; }
                Check(box.Contains("Configuration exported to") && System.IO.File.Exists(export) &&
                    Values(NOMADConfig.Deserialize(System.IO.File.ReadAllText(export))) == Values(Config()) && Used() == 1900,
                    "The values in use are not in the export, " + state + ": " + box);
            }
            int added = 0;
            service.NotificationAdded += (sender, args) => added++;
            // Loop and Settings read the connection of Mission Planner; the fixture gives its link to the outputs only.
            var port = MissionPlanner.MainV2.comPort;  // It is closed.
            void Use(MissionPlanner.MAVLinkInterface connection) { MissionPlanner.MainV2.comPort = connection; flight.Plugin.Loop(); }
            try
            {
                MissionPlanner.MainV2.comPort = flight.Peer.Connection;
                NotificationService.Shared = service;
                OtherWindow(other =>
                {
                    other.Selected.Config.SelectedVideoInputName = "Alternate"; other.Selected.Config.GimbalArrowKeysEnabled = true;
                });
                service.RemoveFailure("Aircraft profiles");
                flight.Plugin.Loop();
                Check(Told() == "", "The camera of the other window gave a notice: " + Told());

                OtherWindow(other =>
                {
                    var config = other.Selected.Config;
                    config.ActuatorDefinitions = Limit(1500); config.JoystickGimbalMaxRateDegSec = 33.3f; config.Airframe = "Hexa";
                    config.VideoInputs[0].LatencyMs = 215; config.VideoInputs[0].CameraDelayEstimateMs = 85;
                    config.VideoInputs[0].YawMinDeg = -45; config.VideoInputs[0].TrackingMode = "Area";
                });
                string good = System.IO.File.ReadAllText(path), expected = InFile();
                service.RemoveFailure("Aircraft profiles");
                flight.Plugin.Loop();
                Check(Told() == "", "NOMAD tells it without a new connect: " + Told());
                // The check of a connect waits until the file can be read. This window saved nothing until now.
                System.IO.File.WriteAllText(path, "{");
                added = 0;
                Use(port); Use(flight.Peer.Connection); flight.Plugin.Loop();
                Check(added == 1 && service.Notifications.Count == 1 &&
                    service.Notifications[0].Title == "Aircraft settings not checked",
                    "A failed check at the connect must give one notice, but gave " + added);
                ExportInUse("with a file that NOMAD cannot read");
                System.IO.File.WriteAllText(path, good);
                flight.Plugin.Loop();
                Check(Told().StartsWith("\"" + before.AircraftName + "\": The profile file has other values: payloads,") &&
                    Told().EndsWith("On the ground, open Settings and click Save."), "The connect does not tell a corrected limit: " + Told());
                service.RemoveFailure("Aircraft profiles");
                flight.Plugin.Loop();
                Check(Told() == "", "NOMAD tells it again without a new connect: " + Told());
                var second = new MissionPlanner.MAVLinkInterface();
                SetField(second, "_baseStream", new FaultLink(flight.Peer.Connection.BaseStream).GetTransparentProxy());
                Use(second);
                Check(Told() != "", "A change to a different open link gives no check");
                MissionPlanner.MainV2.comPort = flight.Peer.Connection;

                ExportInUse("with other values in the file");
                service.RemoveFailure("Aircraft profiles");  // Only Cancel can give the next notice.
                string shown = "";
                Check(OpenSettings(flight, form =>
                {
                    shown = Warning(form);
                    Check(ReferenceEquals(GetField<NOMADConfig>(form, "_inUse"), Config()), "Settings does not export the values in use");
                    form.DialogResult = DialogResult.Cancel;
                }) == 1, "Settings did not open");
                Check(shown.Contains("Save changes the outputs of the connected aircraft \"" + before.AircraftName + "\" at once.") &&
                    shown.Contains("payloads") && shown.Contains("Save takes the values of the file"),
                    "Settings does not say what Save does: " + shown);
                Check(Used() == 1900 && ReferenceEquals(Config(), before), "Cancel changed the aircraft: " + Used());
                Check(Told().Contains("payloads"), "Cancel does not tell that this window has old values: " + Told());

                OpenSettings(flight, ClickSave);
                Check(Used() == 1500, "Save did not use the new limit of the connected aircraft: " + Used());
                Check(Values(Config()) == expected && InFile() == expected,
                    "Save without an entry changed a value of the file: " + Values(Config()) + " / " + InFile() + " / " + expected);
                Check(Config().SelectedVideoInputName == "Synthetic" && !Config().GimbalArrowKeysEnabled,
                    "Save took the camera or the arrow keys of the other window: " + Config().SelectedVideoInputName);
                Check(Told() == "", "The notice stayed after Save: " + Told());

                // The file goes away while Settings is open.
                string backup = System.IO.File.ReadAllText(path + ".bak"), refused = "no message box";
                try { OpenSettings(flight, form => { System.IO.File.Delete(path); ClickSave(form); }); }
                catch (InvalidOperationException error) { refused = error.Message; }
                Check(refused.Contains("The profile file is missing") && refused.Contains("open it again") && !System.IO.File.Exists(path),
                    "Save made a file that Settings did not announce: " + refused);
                foreach (string camera in new[] { "Alternate", "Synthetic", "Alternate" })
                {
                    typeof(NOMADPlugin).GetMethod("SelectActiveVideoInput", Private).Invoke(flight.Plugin,
                        new object[] { Config(), camera });
                    Check(Config().SelectedVideoInputName == camera, "The camera did not change without the file: " + camera);
                }
                Check(!System.IO.File.Exists(path) && System.IO.File.ReadAllText(path + ".bak") == backup,
                    "A camera change made a new file, or destroyed the last good backup");
                Check(service.Notifications.Any(item => item.Title == "Camera changed. Not saved" &&
                    item.Message.Contains("The profile file is missing")), "The operator does not know that the file is missing");
                OpenSettings(flight, form => { shown = Warning(form); ClickSave(form); });
                Check(shown.Contains("The profile file is missing") && System.IO.File.Exists(path) &&
                    service.Notifications.Count == 0, "Settings does not say that the file is missing, or did not make it: " + shown);

                OtherWindow(other => other.RemoveSelected());
                flight.Peer.Connection.Close();  // NOMAD changes the aircraft only without a connection.
                OpenSettings(flight, form =>
                {
                    var list = GetField<System.Windows.Controls.ComboBox>(form, "_cmbAircraft");
                    var menu = GetField<System.Windows.Controls.Button>(form, "_actions").ContextMenu.Items;
                    // A button on a tab that was never open does not know that its tab is disabled.
                    bool Usable(System.Windows.DependencyObject item) => item == null ||
                        (item as System.Windows.UIElement)?.IsEnabled != false &&
                        Usable(System.Windows.LogicalTreeHelper.GetParent(item));
                    string Enabled() => string.Join(", ", LogicalTree(Page(form)).OfType<System.Windows.Controls.Button>()
                        .Where(Usable).Select(button => button.Content as string)
                        .Concat(menu.OfType<System.Windows.Controls.MenuItem>().Where(item => item.IsEnabled)
                            .Select(item => item.Header as string)).OrderBy(name => name, StringComparer.Ordinal));
                    Check(list.SelectedItem == null && list.IsEnabled &&
                        Enabled() == "Cancel, Export the values in use…, Profile actions ▾",
                        "Without an aircraft, Settings allows: " + Enabled());
                    list.SelectedItem = list.Items.Cast<AircraftProfile>().Single(aircraft => aircraft.Id == two);
                    Check(new[] { "New", "Copy", "Load configuration", "Team aircraft", "Save" }.All(name => Enabled().Contains(name)),
                        "After the selection, Settings allows only: " + Enabled());
                    ClickSave(form);
                });
                Check(GetField<NOMADProfiles>(flight.Plugin, "_profiles").SelectedId == two && Used() == 1600,
                    "The selected aircraft does not have its limit: " + Used());
            }
            finally { NotificationService.Shared = previous; MissionPlanner.MainV2.comPort = port; }
        }
    }

    private static void CommandEndsAtAircraftChange() => ForBoth(flight =>
    {
        flight.Fly(true);
        flight.Peer.Connection.sysidcurrent = 202;
        OutputController.RefreshConnection();  // As each reader of the selection does, for example the gimbal.
        Check(!flight.Active, "Another aircraft was selected, and NOMAD did not end " + flight.Name);
        flight.Update();
        flight.EndStall();
        flight.ReadAll();
        flight.CheckHold(2, "Another aircraft on the same link");
    });

    private static void CommandEndsAtLinkChange()
    {
        // The other link is the first one, so that the flying one is disposed first.
        foreach (bool follow in new[] { true, false })
        {
            using (var other = new TrackingPeer())
            using (var flight = new FlyingCommand(follow))
            {
                int others = 0, markers = 0;
                other.Observer = (packet, ticks) =>
                {
                    if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_LOCAL_NED)
                    { Interlocked.Increment(ref others); }
                    else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT) { Interlocked.Increment(ref markers); }
                };
                flight.Fly(true);
                OutputController.CurrentConnection = () => other.Connection;
                OutputController.RefreshConnection();
                Check(!flight.Active, "Another link was selected, and NOMAD did not end " + flight.Name);
                flight.Update();
                flight.EndStall();
                flight.ReadAll();
                flight.CheckHold(2, "Another link");
                other.Connection.sendPacket(new MAVLink.mavlink_heartbeat_t(), 201, 42);
                other.Until(() => Volatile.Read(ref markers) == 1, "the marker on the other link");
                Check(Volatile.Read(ref others) == 0, "The hold went to the newly selected aircraft");
            }
        }
    }

    // The pilot has the aircraft: nothing after the last velocity, also when another aircraft is selected.
    private static void CommandEndLeavesThePilotAlone()
    {
        foreach (var (mode, armed) in new[] { (5u, true), (4u, false) })
        {
            foreach (string end in new[] { "exit", "aircraft change", "update" })
            {
                ForBoth(flight =>
                {
                    flight.Fly(false);
                    flight.Peer.Heartbeat(mode, armed); flight.Peer.Refresh();
                    if (end == "exit") { flight.ExitPlugin(); }
                    else
                    {
                        if (end == "aircraft change") { flight.Peer.Connection.sysidcurrent = 202; }
                        flight.Update();
                    }
                    flight.ReadAll();
                    string state = end + " with mode " + mode + ", armed " + armed + " during " + flight.Name + ": ";
                    Check(flight.Wire.Count == 1, state + "NOMAD sent a setpoint: " + flight.Sent);
                    Check(!flight.Active && flight.Status.EndsWith(" no command sent.", StringComparison.OrdinalIgnoreCase),
                        state + flight.Status);
                });
            }
        }
    }

    private static void CommandEndWithoutHold()
    {
        ForBoth(flight =>
        {
            flight.Fly(false);
            flight.CloseLinkAndReadAll();
            Check(flight.Wire.Count == 1 && !flight.Active && flight.Status.EndsWith("; no hold sent: the link is closed " +
                "or read-only. The aircraft stops after GUID_TIMEOUT (0.5 s).", StringComparison.Ordinal),
                "Disconnect during " + flight.Name + ": " + flight.Sent);
        });
        ForBoth(flight =>
        {
            flight.Fly(true);
            flight.Link.Fault = new TimeoutException("Injected write timeout");
            flight.Stop();
            Check(!flight.Active && flight.Status.EndsWith("; sending a zero-velocity setpoint.", StringComparison.Ordinal),
                "Before the write, the status is: " + flight.Status);
            Check(FlightCommand.Commanding, "Obstacle points can go out before the hold");
            flight.EndStall();
            flight.Peer.Until(() => flight.Follow.PendingSends == 0, "the failed hold");
            Check(flight.Wire.Count == 1 && flight.Status.EndsWith("; no hold sent: the write failed (TimeoutException). " +
                "The aircraft stops after GUID_TIMEOUT (0.5 s).", StringComparison.Ordinal), "A failed hold: " + flight.Sent);
            Check(!FlightCommand.Commanding, "Obstacle points stay withheld after the end");
            // No frame timer runs here: the status bar must get the result from the write.
            var bar = GetField<System.Windows.Controls.TextBlock>(flight.Player, "_lblVisionStatus");
            WaitUi(() => bar.Text.Contains("the write failed"), "the status bar to show the failed hold");
        });
    }

    // The hold waits, and NOMAD checks again at the moment of the write: the pilot can take the aircraft meanwhile, and
    // the link can close during the write.
    private static void CommandEndChecksAtTheWrite()
    {
        ForBoth(flight =>
        {
            flight.Fly(true); flight.Stop();
            flight.Peer.Heartbeat(5); flight.Peer.Refresh();
            flight.EndStall(); flight.ReadAll();
            Check(flight.Wire.Count == 2 && flight.Wire.All(value => value.vx > .5) &&
                flight.Status.EndsWith("; no command sent.", StringComparison.Ordinal),
                "The pilot selected LOITER while the hold waited: " + flight.Sent);
        });
        ForBoth(flight =>
        {
            flight.Fly(false); flight.ReadAll();
            flight.Link.CloseInWrite = true; flight.Stop();
            WaitUi(() => flight.Follow.PendingSends == 0, "the end of the hold write");
            Check(flight.Status.EndsWith("; no hold sent: the link closed during the write. The aircraft stops after " +
                "GUID_TIMEOUT (0.5 s).", StringComparison.Ordinal), "The link closed during the hold write: " + flight.Status);
        });
    }

    // A second video window on the same aircraft, for example a closed pop-out, keeps Depth on. Its obstacle points are
    // withheld as those of the commanding window, and the quiet start counts them.
    private static void CommandWithholdsPointsOfAnotherPlayer(bool fliesFollow)
    {
        using (var flight = new FlyingCommand(fliesFollow))
        using (var other = new EmbeddedVideoPlayer(FollowLens, true, CancellationToken.None, () => new FakeVideoPipeline(),
            flight.Peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
        {
            var faults = new List<string>();
            var session = GetField<VideoSession>(other, "_session");
            var follow = GetField<TargetFollowController>(other, "_flightFollow");
            var send = typeof(EmbeddedVideoPlayer).GetMethod("SendObstaclesWhenDue", Private);
            SetField(session, "_depthEnabled", true);
            // One video frame of the other window: its depth is alive, and it sends when a batch is due.
            void Frame()
            {
                SetField(other, "_lastDepth", new VideoDepthSample(new float[1], null, new Size(64, 48), session.Generation,
                    Stopwatch.GetTimestamp(), null));
                send.Invoke(other, new object[] { null, false });
            }
            Frame();
            flight.Peer.Until(() => flight.Points.Count == 1, "the points of the other window before the command");
            // The command starts while the first message of three is in a stalled write.
            flight.Link.Stall = true;
            follow.SendObstacles(OutputController.CaptureTarget(flight.Peer.Config), new List<float[]> { new[] { 9f, 0f },
                new[] { 9f, 1f }, new[] { 9f, 2f } }, new BodyAttitude(0, 0, 0));
            Check(flight.Link.Entered.Wait(5000), "The batch did not reach the link");
            flight.Start(); flight.EndStall();
            flight.Peer.Until(() => follow.PendingSends == 0, "the end of the batch");
            flight.ReadAll();
            int started = flight.Points.Count;
            if (started != 2) { faults.Add(started - 2 + " messages of a batch in progress went out after the start"); }
            flight.Peer.Until(() => { Frame(); flight.Update(); return flight.Wire.Count > 0; }, "the first velocity");
            double quiet = (flight.FirstTicks - flight.Points.Where(ticks => ticks < flight.FirstTicks).Max()) /
                (double)Stopwatch.Frequency;
            if (quiet < TargetFollowController.QuietStartSeconds - .05)
            { faults.Add("the first velocity came " + quiet.ToString("0.00") + " s after the last obstacle point"); }
            for (int update = 0; update < 5; update++) { Frame(); flight.Update(); }
            flight.ReadAll();
            if (flight.Points.Count != started)
            { faults.Add(flight.Points.Count - started + " obstacle messages went out during the command"); }
            Check(faults.Count == 0, "Another window during " + flight.Name + ": " + string.Join("; ", faults));
            flight.Stop();
            flight.Peer.Until(() => { Frame(); return flight.Points.Count > started; }, "the points after the hold");
            Check(flight.HoldTicks != 0 && flight.Points.ToArray()[started] > flight.HoldTicks,
                "The other window sent a point before the hold");
        }
    }

    private static void ExitWithoutCommandSendsNothing() => ForBoth(flight =>
    {
        flight.ExitPlugin();
        flight.CloseLinkAndReadAll();
        Check(flight.Wire.Count == 0, "Exit with no command sent a setpoint: " + flight.Sent);
    });

    private static void SettingsWaitForTheCommandEnd()
    {
        using (var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000) })
        using (var service = new NotificationService())
        {
            owner.Show();
            NotificationToast.Attach(service, owner);
            ForBoth(flight =>
            {
                NotificationToast.Attach(service, owner);
                flight.Fly(false);
                int opened = OpenSettings(flight, form => form.DialogResult = DialogResult.Cancel);
                var toasts = Application.OpenForms.Cast<Form>().Where(form => form.GetType().Name == "ToastForm").ToList();
                Check(opened == 0 && flight.Active, "Settings opened during " + flight.Name + ": " + flight.Status);
                Check(toasts.Count == 1, "The operator got " + toasts.Count + " messages");
                var host = (System.Windows.Forms.Integration.ElementHost)toasts[0].Controls[0];
                var texts = LogicalTree(host.Child).OfType<System.Windows.Controls.TextBlock>().Select(block => block.Text).ToList();
                Check(texts.Count(text => text == "Stop " + flight.Name + " first. Then open Settings.") == 1,
                    "The message does not say what to stop: " + string.Join(" | ", texts));
                flight.Stop();
                flight.ReadAll();
                flight.CheckHold(1, "Operator stop");
                Check(OpenSettings(flight, form => form.DialogResult = DialogResult.Cancel) == 1,
                    "Settings did not open after the stop");
            });
        }
    }
}
