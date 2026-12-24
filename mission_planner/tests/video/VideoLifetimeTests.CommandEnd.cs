// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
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
        internal readonly ManualResetEventSlim Entered = new ManualResetEventSlim();
        internal volatile ManualResetEventSlim Release = new ManualResetEventSlim();
        // CloseInWrite: the link closes and the write says nothing, as Mission Planner's TCP link does.
        internal volatile bool Stall, CloseInWrite;
        internal volatile Exception Fault;
        private long _writtenTicks;
        // Stopwatch time after the last write returned.
        internal long WrittenTicks => Interlocked.Read(ref _writtenTicks);
        // IsOpen throws on this thread only: the peer reads the same link on its own thread.
        internal volatile Thread StateFault;

        internal FaultLink(ICommsSerial link) : base(typeof(ICommsSerial)) { _link = link; }

        // The write that waits goes on, and the next one will wait.
        internal void ReleaseOne()
        {
            var waiting = Release;
            Entered.Reset(); Release = new ManualResetEventSlim(); waiting.Set();
        }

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
        private volatile Thread _sender;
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

        internal FlyingCommand(bool follow, Func<IVideoPipeline> camera = null)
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
            var lens = FollowLens.Copy(); lens.Name = "Flight"; lens.Url = "udp://@:5604";
            Player = new EmbeddedVideoPlayer(lens, true, shutdown.Token, camera ?? (() => new FakeVideoPipeline()),
                Peer.Config, createTracker: (token, mode) => new FakeVisualTracker());
            SetField(Plugin, "_videoShutdown", shutdown);
            SetField(Plugin, "_config", Peer.Config);
            var profiles = new NOMADProfiles(Peer.Config);
            // Each flight is a different first start, so it has its own file.
            SetField(profiles, "_path", System.IO.Path.Combine(_videoUserData, Guid.NewGuid().ToString("N") + ".json"));
            SetField(Plugin, "_profiles", profiles);
            Follow = GetField<TargetFollowController>(Player, "_flightFollow");
            _goTo = GetField<PlannedGoToController>(Player, "_goTo");
            SetField(GetField<LatestSender>(Follow, "_output"), "_start",
                (Action<Thread>)(thread => { _sender = thread; thread.Start(); }));
            Check(Follow.Map.Integrate(FollowCamera(_epoch, Stopwatch.GetTimestamp()), PointScan(new List<double[]>()), 1),
                "The map did not take its first scan");
            SetField(Player, "_goToLast", !follow);  // As StartGoTo and StartFlyFollow: whose status shows.
        }

        internal void Start()
        {
            Ready();
            Follow.ObstacleTicks = Stopwatch.GetTimestamp();
            string refusal = Begin();
            Check(refusal == null, Name + " did not start: " + refusal);
        }

        internal void Refused(string expected)
        {
            Ready();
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

        // As Position, before a start: it also needs the clock of the aircraft.
        private void Ready()
        {
            if (Peer.Connection.sysidcurrent == 201) { Peer.ReadyToFly(); }
            Position();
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

        // One update without a depth scan, a target or a pose: NOMAD holds, and ends the command after 3 s of that.
        internal void UpdateWithoutVideo()
        {
            Follow.ObstacleTicks = 0;
            if (_follows) { Follow.Update(true, 0, FollowLens, new Size(640, 480), null, null); }
            else { _goTo.Update(null, 0, null, FollowLens); }
        }

        // The operator clicks Fly To Here in Mission Planner, on a thread of its own because the write can wait.
        internal Task FlyToHere(double latitude = 45.001) => Task.Factory.StartNew(() => Peer.Connection
            .setPositionTargetGlobalInt(201, 42, true, false, false, false, MAVLink.MAV_FRAME.GLOBAL_RELATIVE_ALT_INT,
                latitude, .001, 50, 0, 0, 0, 0, 0), TaskCreationOptions.LongRunning);

        internal FlightCommand Command => GetField<FlightCommand>(_follows ? (object)Follow : _goTo, "_command");

        // The sender thread took the hold (or a velocity), and it waits for the link that somebody holds.
        internal bool HoldWaitsForLink => GetField<bool>(GetField<LatestSender>(Follow, "_output"), "_writing") &&
            (_sender.ThreadState & System.Threading.ThreadState.WaitSleepJoin) != 0;

        // The link was free, and the hold waits for the report of a target.
        internal bool HoldWaitsForReport
        {
            get
            {
                var taken = GetField<ManualResetEventSlim>(Command, "_taken");
                return (int)typeof(ManualResetEventSlim).GetProperty("Waiters", System.Reflection.BindingFlags.Instance |
                    System.Reflection.BindingFlags.NonPublic).GetValue(taken) > 0;
            }
        }

        // A different part of Mission Planner stays in its write until EndStall.
        internal Task StallOtherWrite()
        {
            Peer.NoClockRequest(); Link.Entered.Reset(); Link.Stall = true;
            var write = Task.Factory.StartNew(() => Peer.Connection.sendPacket(new MAVLink.mavlink_heartbeat_t(), 201, 42),
                TaskCreationOptions.LongRunning);
            Check(Link.Entered.Wait(5000), "The other write did not reach the link");
            return write;
        }

        // The target of Fly To Here stays in its write until EndStall.
        internal Task StallFlyToHere()
        {
            Peer.NoClockRequest(); Link.Entered.Reset(); Link.Stall = true;
            var target = FlyToHere();
            Check(Link.Entered.Wait(5000), "The target did not reach the link");
            return target;
        }

        // Flies until one velocity is on the link. queued: a second one is in a stalled write and a third one waits.
        internal void Fly(bool queued)
        {
            Start(); Update();
            Peer.Until(() => Wire.Count == 1, "the first velocity of " + Name + ": " + Status);
            Check(Wire.Last().vx > .5, Name + " does not fly north: " + Sent);
            if (!queued) { return; }
            Peer.NoClockRequest(); Link.Stall = true; Update();
            Check(Link.Entered.Wait(5000), "The second velocity did not reach the link: " + Status);
            Update();
            Check(Active && Follow.PendingSends == 2, "No velocity waits behind the stalled one: " + Follow.PendingSends +
                "; " + Sent);
        }

        // One velocity waits for the link, also when an update would end the command.
        internal void QueueVelocity() => Follow.Send(Command, 5, 0, null);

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
        internal void CheckHold(int velocities, string end, bool oldHeartbeat = false)
        {
            var sent = Wire.ToArray();
            Check(sent.Length == velocities + 1 && sent.Take(velocities).All(value => value.vx > .5) &&
                sent.Last().vx == 0 && sent.Last().vy == 0 && sent.Last().vz == 0 && (sent.Last().type_mask & 1024) != 0 &&
                sent.All(value => value.target_system == 201 && value.target_component == 42),
                end + " during " + Name + " must put " + velocities + " velocities and one hold on the link, not: " + Sent);
            Check(!Active && (oldHeartbeat ? Status.Contains("; zero-velocity setpoint written to the link; the last " +
                "heartbeat is ") && Status.EndsWith(OldHeartbeat, StringComparison.Ordinal) :
                Status.EndsWith("; zero-velocity setpoint written to the link.", StringComparison.Ordinal)),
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

    // A confirmed termination waits for the link: a batch stops, and the points come again after the first frame.
    private static void PointsGiveWayToTermination()
    {
        using (var flight = new FlyingCommand(true))
        {
            var first = typeof(TerminationController).GetField("_firstFrame", System.Reflection.BindingFlags.Static |
                System.Reflection.BindingFlags.NonPublic);
            void Send()
            {
                flight.Follow.SendObstacles(OutputController.CaptureTarget(flight.Peer.Config), new List<float[]> { new[] { 9f, 0f },
                    new[] { 9f, 1f }, new[] { 9f, 2f } }, new BodyAttitude(0, 0, 0));
            }
            try
            {
                flight.Link.Stall = true;
                Send();
                Check(flight.Link.Entered.Wait(5000), "The batch did not reach the link");
                first.SetValue(null, Stopwatch.StartNew());
                flight.EndStall();
                flight.Peer.Until(() => flight.Follow.PendingSends == 0, "the end of the batch");
                flight.ReadAll();
                Check(flight.Points.Count == 1, flight.Points.Count - 1 + " messages of a batch went out before the termination");
                Send();
                flight.Peer.Until(() => flight.Follow.PendingSends == 0, "the end of the second batch");
                flight.ReadAll();
                Check(flight.Points.Count == 1, "A new batch went out before the termination");
            }
            finally { first.SetValue(null, null); }
            Send();
            flight.Peer.Until(() => flight.Points.Count == 4, "the points after the termination");
        }
    }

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
        // Save asks the aircraft for its version. That request waits in the stalled write and stops Mission Planner's
        // reader, so the link must be free before the next update, which waits for a position.
        flight.EndStall();
        flight.ReadAll();
        flight.Update();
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
            string Warning(Form form) => LogicalTree(Page(form)).OfType<System.Windows.Controls.TextBlock>()
                .Select(block => block.Text).FirstOrDefault(text => text.StartsWith("WARNING: ") && text.Length > 9) ?? "no warning";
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
            void Loop() { flight.Plugin.Loop(); WaitForSaves(flight); }
            void Use(MissionPlanner.MAVLinkInterface connection) { MissionPlanner.MainV2.comPort = connection; Loop(); }
            try
            {
                MissionPlanner.MainV2.comPort = flight.Peer.Connection;
                NotificationService.Shared = service;
                OtherWindow(other =>
                {
                    other.Selected.Config.SelectedVideoInputName = "Alternate"; other.Selected.Config.GimbalArrowKeysEnabled = true;
                });
                service.RemoveFailure("Aircraft profiles");
                Loop();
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
                Loop();
                Check(Told() == "", "NOMAD tells it without a new connect: " + Told());
                // The check of a connect waits until the file can be read. This window saved nothing until now.
                System.IO.File.WriteAllText(path, "{");
                added = 0;
                Use(port); Use(flight.Peer.Connection); Loop();
                Check(added == 1 && service.Notifications.Count == 1 &&
                    service.Notifications[0].Title == "Aircraft settings not checked",
                    "A failed check at the connect must give one notice, but gave " + added);
                ExportInUse("with a file that NOMAD cannot read");
                System.IO.File.WriteAllText(path, good);
                Loop();
                Check(Told().StartsWith("\"" + before.AircraftName + "\": The profile file has other values: payloads,") &&
                    Told().EndsWith("On the ground, open Settings and click Save."), "The connect does not tell a corrected limit: " + Told());
                service.RemoveFailure("Aircraft profiles");
                Loop();
                Check(Told() == "", "NOMAD tells it again without a new connect: " + Told());
                var second = new MissionPlanner.MAVLinkInterface();
                SetField(second, "_baseStream", new FaultLink(flight.Peer.Connection.BaseStream).GetTransparentProxy());
                Use(second);
                Check(Told() != "", "A change to a different open link gives no check");
                MissionPlanner.MainV2.comPort = flight.Peer.Connection;

                ExportInUse("with other values in the file");
                service.RemoveFailure("Aircraft profiles");  // Only Cancel can give the next notice.
                string shown = "";
                // The aircraft connects after the click, while Settings waits for the file.
                MissionPlanner.MainV2.comPort = port;
                _ = start.Files.Run(() =>
                {
                    SpinWait.SpinUntil(() => GetField<bool>(flight.Plugin, "_savingSettings"), 10000);
                    Thread.Sleep(200);
                    MissionPlanner.MainV2.comPort = flight.Peer.Connection;
                });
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
                WaitForSaves(flight);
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
                    SelectCamera(flight, camera);
                    WaitForSaves(flight);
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

    private static void WaitForSaves(FlyingCommand flight) =>
        Check(GetField<NOMADProfiles>(flight.Plugin, "_profiles").Files.Wait(10000), "The profile file still waits");

    private static bool SelectCamera(FlyingCommand flight, string camera) => (bool)typeof(NOMADPlugin)
        .GetMethod("SelectActiveVideoInput", Private).Invoke(flight.Plugin, new object[] { GetField<NOMADConfig>(flight.Plugin, "_config"), camera });

    // The disk does not answer. Each click works at once, and the file gets the last choice later.
    private static void ProfileSavesOnSlowDisk()
    {
        var previous = NotificationService.Shared;
        using (var service = new NotificationService())
        using (var next = new NotificationService())
        using (var disk = new ManualResetEventSlim())
        using (var flight = new FlyingCommand(true))
        {
            var profiles = GetField<NOMADProfiles>(flight.Plugin, "_profiles");
            string path = GetField<string>(profiles, "_path");
            var port = MissionPlanner.MainV2.comPort;
            var config = profiles.Selected.Config;
            config.VideoInputs = TwoInputs().VideoInputs; config.SelectedVideoInputName = "Synthetic";
            profiles.Save();
            SetField(flight.Plugin, "_config", config);
            string InFile() => NOMADProfiles.LoadFromPaths(path, path + ".bak").Selected.Config.SelectedVideoInputName;
            int Told(string title) => service.Notifications.Count(item => item.Title == title);
            int Slow() => service.Notifications.Count(item => item.FailedWork == "Slow aircraft profile change");
            try
            {
                NotificationService.Shared = service;
                _ = profiles.Files.Run(disk.Wait);
                var choice = Stopwatch.StartNew();
                Check(SelectCamera(flight, "Alternate") && SelectCamera(flight, "Synthetic") && SelectCamera(flight, "Alternate") &&
                    choice.ElapsedMilliseconds < 5000 && config.SelectedVideoInputName == "Alternate" && InFile() == "Synthetic", "A camera change waited for the disk: " + choice.ElapsedMilliseconds + " ms");
                using (new GimbalArrowKeyFilter(profiles))
                {
                    GimbalArrowKeyFilter.SetEnabled(true);
                    Check(GimbalArrowKeyFilter.Enabled && config.GimbalArrowKeysEnabled, "The arrow keys wait for the disk");
                }
                var painted = new AirframeMask(); painted.Paint(0, 0, true, 0);
                string mask = painted.Encode(), model = path + ".model.json";
                foreach (var change in new Action<VideoInputProfile>[] { input => input.DetectorModelProfilePath = model,
                    input => input.CameraDelayEstimateMs = 95, input => input.AirframeMask = mask })
                {
                    var used = (Task<bool>)typeof(NOMADPlugin).GetMethod("UpdateActiveVideoInput", Private).Invoke(flight.Plugin,
                        new object[] { config, "Alternate", change });
                    Check(used.IsCompleted && used.Result, "The model, the delay or the mask waits for the disk");
                }
                Check(config.SelectedVideoInput.CameraDelayEstimateMs == 95 && config.SelectedVideoInput.AirframeMask == mask &&
                    config.SelectedVideoInput.DetectorModelProfilePath == model, "The camera does not use its new model, delay and mask");
                // A connect checks the file, and Loop also records the flight.
                MissionPlanner.MainV2.comPort = flight.Peer.Connection;
                var loop = Stopwatch.StartNew();
                flight.Plugin.Loop(); flight.Plugin.Loop();
                Check(loop.ElapsedMilliseconds < 2000 && !GetField<Task<bool>>(flight.Plugin, "_fileCheck").IsCompleted,
                    "Loop waited for the disk: " + loop.ElapsedMilliseconds + " ms");
                config.SelectedVideoInput.LatencyMs = 150; // Only the memory has it: no save has this value.
                using var keys = new GimbalArrowKeyFilter(profiles);
                SetField(flight.Plugin, "_gimbalArrowKeyFilter", keys);
                void InputsWork(string when) => Check(ReferenceEquals(GetField<GimbalArrowKeyFilter>(flight.Plugin,
                    "_gimbalArrowKeyFilter"), keys) && !GetField<bool>(keys, "_disposed"), "NOMAD paused the inputs " + when);

                // The view says why it refuses a camera while Settings waits.
                using (var view = new VideoInputPlayer(config, true, CancellationToken.None, () => new FakeVideoPipeline(),
                    (owner, name) => SelectCamera(flight, name)))
                using (var click = new System.Windows.Forms.Timer { Interval = 200 })
                {
                    string refused = null;
                    click.Tick += (sender, args) =>
                    {
                        click.Stop();
                        GetField<System.Windows.Controls.ComboBox>(view, "_selector").SelectedItem = "Synthetic";
                        refused = GetField<System.Windows.Controls.TextBlock>(view, "_selectionError").Text;
                        typeof(NOMADPlugin).GetMethod("ShowSettings", Private).Invoke(flight.Plugin, null);
                    };
                    click.Start();
                    var opening = Stopwatch.StartNew();
                    Check(OpenSettings(flight, form => form.DialogResult = DialogResult.Cancel) == 0, "Settings opened without its file");
                    Check(opening.ElapsedMilliseconds < 7000, "Settings gave its notice only after " + opening.ElapsedMilliseconds + " ms");
                    Check(refused?.Contains("wait for the save to end") == true && config.SelectedVideoInputName == "Alternate",
                        "The view does not say why the camera did not change: " + refused);
                }
                InputsWork("for a Settings that did not open");
                Check(Told("Settings did not open") == 1 && service.Notifications.Count - Slow() == 1,
                    "Settings gave " + Told("Settings did not open") + " notices for a disk that does not answer");
                WaitUi(() => Slow() == 1, "the notice of a choice that is not saved after 5 s");
                // A flight command starts while Settings waits for its file.
                using (var begin = new System.Windows.Forms.Timer { Interval = 200 })
                {
                    begin.Tick += (sender, args) => { begin.Stop(); flight.Fly(false); disk.Set(); };
                    begin.Start();
                    Check(OpenSettings(flight, form => form.DialogResult = DialogResult.Cancel) == 0 && flight.Active,
                        "Settings opened during " + flight.Name + ": " + flight.Status);
                    InputsWork("during " + flight.Name);
                }
                flight.Stop(); flight.ReadAll();
                WaitForSaves(flight);
                WaitUi(() => Slow() == 0, "the end of the notice after the save");
                Check(Told("Check the aircraft settings") == 0, "The connect tells a change that waited for its save");
                var file = NOMADProfiles.LoadFromPaths(path, path + ".bak").Selected.Config;
                Check(file.SelectedVideoInputName == "Alternate" && file.GimbalArrowKeysEnabled && file.SelectedVideoInput.LatencyMs != 150 &&
                    file.SelectedVideoInput.CameraDelayEstimateMs == 95 && file.SelectedVideoInput.AirframeMask == mask &&
                    file.SelectedVideoInput.DetectorModelProfilePath == model,
                    "The file does not have the last choices: " + file.SelectedVideoInputName + ", " + file.GimbalArrowKeysEnabled);
                Check(OpenSettings(flight, form => form.DialogResult = DialogResult.Cancel) == 1, "Settings does not open after the save");
                Check(Told("Settings did not open") == 0, "The notice stays after Settings opened");
                WaitForSaves(flight);

                // A different window has the lock of the file.
                string name = (string)typeof(NOMADProfiles).GetMethod("LockName", System.Reflection.BindingFlags.Static |
                    System.Reflection.BindingFlags.NonPublic).Invoke(null, new object[] { path });
                using (var taken = new ManualResetEventSlim())
                using (var release = new ManualResetEventSlim())
                {
                    var window = Task.Factory.StartNew(() =>
                    {
                        using (var file2 = new Mutex(false, name)) { file2.WaitOne(); taken.Set(); release.Wait(); file2.ReleaseMutex(); }
                    }, TaskCreationOptions.LongRunning);
                    try
                    {
                        Wait(taken, "the lock of the other window");
                        Check(SelectCamera(flight, "Synthetic"), "The lock refused a camera");
                        WaitForSaves(flight);
                        Check(service.Notifications.Any(item => item.Title == "Camera changed. Not saved" &&
                            item.Message.Contains("saves the aircraft profiles now")) && config.SelectedVideoInputName == "Synthetic",
                            "A refused save gave no cause, or changed the camera back");
                    }
                    finally { release.Set(); Wait(window, "the other window"); }
                }

                SaveDuringANotice(profiles, path);

                // NOMAD stops with a save that waits, and starts again. The next start read the file already.
                Check(SelectCamera(flight, "Synthetic"), "The camera did not change");
                WaitForSaves(flight); Check(InFile() == "Synthetic", "The file does not have the last camera");
                disk.Reset(); _ = profiles.Files.Run(disk.Wait);
                Check(SelectCamera(flight, "Alternate"), "The camera did not change before the stop");
                var clock = Stopwatch.StartNew();
                flight.ExitPlugin();
                Check(clock.ElapsedMilliseconds >= 2900, "The stop waited only " + clock.ElapsedMilliseconds + " ms for the file");
                NotificationService.Shared = next;
                disk.Set(); WaitForSaves(flight);
                Check(InFile() == "Synthetic" && next.Notifications.Count == 0,
                    "A save of the stopped plugin changed the file, or gave a notification in the next start");
            }
            finally { disk.Set(); NotificationService.Shared = previous; MissionPlanner.MainV2.comPort = port; }
        }
    }

    private static void FlightCommandDuringPayloadWait()
    {
        using (var flight = new FlyingCommand(true))
        {
            PayloadController.ApplyProfile(flight.Peer.Config);
            var payload = PayloadController.Current;
            TaskCompletionSource<string> before = new TaskCompletionSource<string>(), safe = new TaskCompletionSource<string>();
            SetField(payload, "_pending", before.Task);
            using var keys = new GimbalArrowKeyFilter(GetField<NOMADProfiles>(flight.Plugin, "_profiles"));
            SetField(flight.Plugin, "_gimbalArrowKeyFilter", keys);
            GimbalArrowKeyFilter Keys() => GetField<GimbalArrowKeyFilter>(flight.Plugin, "_gimbalArrowKeyFilter");
            try
            {
                typeof(NOMADPlugin).GetMethod("ShowSettings", Private).Invoke(flight.Plugin, null);
                WaitForSaves(flight);
                var clock = Stopwatch.StartNew();
                WaitUi(() => clock.ElapsedMilliseconds > 500, "the payload wait");
                Check(ReferenceEquals(Keys(), keys) && GetField<bool>(flight.Plugin, "_savingSettings"),
                    "NOMAD paused the inputs before the payload command ended");
                // As the Safe that the pause sends.
                SetField(payload, "_pending", safe.Task); before.SetResult("");
                WaitUi(() => Keys() == null, "the pause of the inputs");
                flight.Fly(false);
                WaitUi(() => !GetField<bool>(flight.Plugin, "_savingSettings"), "the end of the wait for a Safe that does not answer");
                Check(flight.Active && Keys() != null && !GetField<bool>(Keys(), "_disposed") &&
                    !Application.OpenForms.OfType<NOMADSettingsForm>().Any(), "The inputs are not back for " + flight.Name + ": " + flight.Status);
            }
            finally { before.TrySetResult(""); safe.TrySetResult(""); }
        }
    }

    private static System.Windows.DependencyObject Page(Form form) =>
        ((System.Windows.Forms.Integration.ElementHost)form.Controls[0]).Child;

    private static void ClickSave(Form form) => LogicalTree(Page(form)).OfType<System.Windows.Controls.Button>()
        .Single(button => button.Content as string == "Save")
        .RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));

    private static void GimbalRateWhileSettingsOpens()
    {
        float previous = GimbalController.MaxRateDegSec;
        var pending = new TaskCompletionSource<string>();
        using (var flight = new FlyingCommand(true))
        {
            var profiles = GetField<NOMADProfiles>(flight.Plugin, "_profiles");
            string path = GetField<string>(profiles, "_path");
            var config = profiles.Selected.Config;
            config.JoystickGimbalMaxRateDegSec = 60;
            profiles.Save();
            SetField(flight.Plugin, "_config", config);
            PayloadController.ApplyProfile(config);
            SetField(PayloadController.Current, "_pending", pending.Task);
            GimbalController.MaxRateDegSec = 60;
            using var keys = new GimbalArrowKeyFilter(profiles)
                { CanSave = () => !GetField<bool>(flight.Plugin, "_savingSettings") };
            SetField(flight.Plugin, "_gimbalArrowKeyFilter", keys);
            using var window = (GimbalJoystickWindow)Activator.CreateInstance(typeof(GimbalJoystickWindow), Private, null,
                new object[] { config }, null);
            using var change = new System.Windows.Forms.Timer { Interval = 200 };
            bool waited = false;
            change.Tick += (sender, args) =>
            {
                change.Stop();
                // Settings has its values now, and waits for the payload command.
                waited = profiles.Files.Wait(10000) && GetField<bool>(flight.Plugin, "_savingSettings");
                GetField<System.Windows.Controls.Slider>(window, "_trkRate").Value = 42;
                pending.SetResult("");
            };
            try
            {
                change.Start();
                Check(OpenSettings(flight, ClickSave) == 1 && waited, "Settings did not wait for the payload command");
                WaitForSaves(flight);
                float saved = NOMADProfiles.LoadFromPaths(path, path + ".bak").Selected.Config.JoystickGimbalMaxRateDegSec;
                Check(GimbalController.MaxRateDegSec == 42 && saved == 42,
                    "Save put an old gimbal rate back: " + GimbalController.MaxRateDegSec + ", in the file " + saved);
            }
            finally
            {
                pending.TrySetResult("");
                GimbalJoystickWindow.SaveLastRate();
                GimbalController.MaxRateDegSec = previous;
            }
        }
    }

    // Save in Settings stops the UI thread until the saves before it end. One of them fails and shows a notification there.
    private static void SaveDuringANotice(NOMADProfiles profiles, string path)
    {
        string good = System.IO.File.ReadAllText(path), refused = null;
        int toasts = 0;
        var ui = new Thread(() =>
        {
            using (var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual, Location = new Point(-2000, -2000) })
            {
                owner.Show();
                NotificationToast.Attach(NotificationService.Shared, owner);
                _ = profiles.Files.Run(() => Thread.Sleep(500));
                profiles.SaveChoice("Test change.");
                try { profiles.Save(); }
                catch (System.IO.IOException error) { refused = error.Message; }
                Application.DoEvents();
                toasts = Application.OpenForms.Cast<Form>().Count(form => form.GetType().Name == "ToastForm");
                NotificationToast.Detach();
            }
        }) { IsBackground = true };
        ui.SetApartmentState(ApartmentState.STA);
        System.IO.File.WriteAllText(path, "{");
        ui.Start();
        Check(ui.Join(15000), "Save in Settings waits for a notification that waits for Save");
        System.IO.File.WriteAllText(path, good);
        NotificationService.Shared.ClearAll();
        Check(refused != null && toasts > 0, "The save gave no error, or no notification: " + refused + ", " + toasts);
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
                    string reason = armed ? "the mode is LOITER, not GUIDED" : "the aircraft is disarmed";
                    Check(!flight.Active && flight.Status.Contains(reason) &&
                        flight.Status.IndexOf("no command sent", StringComparison.OrdinalIgnoreCase) > 0,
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
                flight.Status.EndsWith("; no command sent: the mode is LOITER, not GUIDED.", StringComparison.Ordinal),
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

    private const string OldHeartbeat = " s old, so the aircraft may have a different mode or not get it. Take over by " +
        "radio if it does not stop.";

    // As when the heartbeats are lost, or when a stalled write stops Mission Planner's reader.
    private static void WaitForOldHeartbeat(FlyingCommand flight)
    {
        flight.Peer.StreamHeartbeat = false;
        flight.Peer.Until(() => (DateTime.UtcNow - flight.Peer.Latest(MAVLink.MAVLINK_MSG_ID.HEARTBEAT).rxtime)
            .TotalSeconds > 4, "an old heartbeat");
    }

    // What the operator sees of the end of a command.
    private sealed class Alerts
    {
        internal NotificationService Service;
        internal FlyingCommand Flight;
        private static int Toasts => Application.OpenForms.Cast<Form>().Count(form => form.GetType().Name == "ToastForm");
        private string Rows => string.Join("; ", Service.Notifications.Select(item => item.Severity + " " + item.Title + ": " +
            item.Message)) + "; toasts " + Toasts + "; status " + Flight.Status;

        private void Until(Func<bool> ready, string what)
        {
            for (var clock = Stopwatch.StartNew(); !ready() && clock.ElapsedMilliseconds < 10000; Thread.Sleep(5))
            { Application.DoEvents(); }
            Check(ready(), what + " of " + Flight.Name + " does not show; there is " + Rows);
        }

        // One red alert, in the list and as a toast, with the present status of the command.
        internal void Red() => Until(() => Service.Notifications.Count == 1 && Toasts == 1 &&
            Service.Notifications[0].Severity == NotificationSeverity.Critical &&
            Service.Notifications[0].Title == "Take over by radio if it flies on" &&
            Service.Notifications[0].Message == Flight.Status, "The alert");

        // The end of the command is known. Now its alert comes, as at the end of the time of the hold, or it never comes.
        private void ShowEnd()
        {
            Until(() => !FlightCommand.Commanding, "The end");
            typeof(FlightCommand).GetMethod("ShowEnd", System.Reflection.BindingFlags.Instance |
                System.Reflection.BindingFlags.NonPublic, null, Type.EmptyTypes, null).Invoke(Flight.Command, null);
            Application.DoEvents();
        }

        // Somebody has given a new target at the time of the hold: a warning, without "take over by radio".
        internal void CheckTarget() => Until(() => Service.Notifications.Count == 1 && Toasts == 1 &&
            Service.Notifications[0].Severity == NotificationSeverity.Warning &&
            Service.Notifications[0].Title == "Check the new target" &&
            Service.Notifications[0].Message == Flight.Status && !Flight.Status.Contains("radio"), "The warning");

        // The operator read the alert: the same one must not come again when the time of the hold is over.
        internal void NotAgain()
        {
            var row = Service.Notifications.Single();
            ShowEnd();
            Check(ReferenceEquals(Service.Notifications.Single(), row), "The same alert came again: " + Rows);
        }

        // The row has the final status and is not red; no toast.
        internal void Settled() => Until(() => Service.Notifications.Count == 1 && Toasts == 0 &&
            Service.Notifications[0].Severity == NotificationSeverity.Info &&
            Service.Notifications[0].Message == Flight.Status, "The end of the alert");

        internal void None(string end)
        {
            ShowEnd();
            Check(Service.Notifications.Count == 0 && Toasts == 0, end + " gave an alert: " + Rows);
        }
    }

    // Runs test with another value of a time of FlightCommand, so that the test does not depend on the speed of the computer.
    private static void WithTime(string field, object value, Action test)
    {
        var time = typeof(FlightCommand).GetField(field, System.Reflection.BindingFlags.Static |
            System.Reflection.BindingFlags.NonPublic);
        Check(time != null, "FlightCommand has no " + field);
        object before = time.GetValue(null);
        time.SetValue(null, value);
        try { test(); }
        finally { time.SetValue(null, before); }
    }

    // Runs test with an alert service and a main window, as in Mission Planner. The time of the hold is never over, so an
    // alert that comes has a different reason.
    private static void WithAlerts(Action<FlyingCommand, Alerts> test) => ForBoth(flight =>
        WithTime("_holdSeconds", 1000.0, () => WithService(service =>
            test(flight, new Alerts { Service = service, Flight = flight }))));

    private static void WithService(Action<NotificationService> test)
    {
        var shared = NotificationService.Shared;
        using (var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000) })
        using (var service = new NotificationService())
        {
            owner.Show();
            NotificationToast.Attach(service, owner);
            NotificationService.Shared = service;
            try { test(service); }
            finally { NotificationService.Shared = shared; NotificationToast.Detach(); }
        }
    }

    // The hold after a long stall: the newest heartbeat is old, but it says armed and GUIDED, so the hold goes out.
    private static void OldHeartbeatKeepsTheHold() => WithAlerts((flight, alerts) =>
    {
        OpenSettings(flight, form => { flight.Fly(true); form.DialogResult = DialogResult.OK; });
        Check(!flight.Active && flight.Status.EndsWith("; sending a zero-velocity setpoint.", StringComparison.Ordinal),
            "The hold waits in a stalled link, but the status is: " + flight.Status);
        WaitForOldHeartbeat(flight);
        flight.EndStall();
        flight.ReadAll();
        flight.CheckHold(2, "Settings Save on a link that stalled for 4 s", oldHeartbeat: true);
        alerts.Red();
    });

    // Only the heartbeats of the aircraft are lost, in flight: the command ends with a hold and an alert.
    private static void LostHeartbeatEndsWithAHold() => WithAlerts((flight, alerts) =>
    {
        flight.Fly(false);
        WaitForOldHeartbeat(flight);
        Check(flight.Active, "Nothing ended the command yet: " + flight.Status);
        flight.UpdateWithoutVideo();  // Not Update(): its new position comes with a new heartbeat.
        flight.ReadAll();
        flight.CheckHold(1, "A lost heartbeat", oldHeartbeat: true);
        Check(flight.Status.Contains(" stopped: heartbeat lost; "), "The reason: " + flight.Status);
        alerts.Red();
    });

    private const string MissionPlannerFlies = "no command sent: Mission Planner has the aircraft (its own guided target).";

    // The aircraft got one velocity, then the target of Mission Planner, and nothing of NOMAD after that.
    private static void CheckMissionPlannerFlies(FlyingCommand flight, string when)
    {
        flight.Peer.Until(() => !FlightCommand.Commanding, "the end of the command");
        flight.ReadAll();
        Check(!flight.Active && flight.Status.EndsWith("; " + MissionPlannerFlies, StringComparison.Ordinal) &&
            flight.Wire.Count == 1, "Fly To Here " + when + ": " + flight.Sent);
    }

    // Mission Planner sends its own guided target: NOMAD must not stop that flight, and no velocity of NOMAD may follow it.
    private static void MissionPlannerTargetGetsNoHold() => WithTime("_waitLimitMilliseconds", 5000, () =>
        WithTime("_targetWaitMilliseconds", 5000, () =>
    {
        // The target waits behind a stalled write. NOMAD ends before or after it, with or without a velocity that waits.
        foreach (string when in new[] { "after the stop", "after the stop, with a velocity that waits", "before the stop",
            "before the stop, with a velocity that waits", "before a velocity" })
        {
            WithAlerts((flight, alerts) =>
            {
                flight.Fly(false); flight.ReadAll();
                bool after = when.StartsWith("after", StringComparison.Ordinal);
                Task other = flight.StallOtherWrite(), target = after ? null : flight.FlyToHere();
                if (!after) { flight.Peer.Until(() => flight.Peer.Connection.MAV.GuidedMode.x != 0, "the target"); }
                // Not flight.Update() after the target: NOMAD ends the command there.
                if (when.EndsWith("waits", StringComparison.Ordinal)) { flight.QueueVelocity(); }
                if (after) { flight.Stop(); target = flight.FlyToHere(); }
                flight.Peer.Until(() => flight.Peer.Connection.MAV.GuidedMode.x != 0, "the target");
                if (when == "before a velocity") { flight.QueueVelocity(); }
                flight.EndStall();
                WaitUi(Task.WhenAll(other, target), "the writes of Mission Planner");
                if (when != "before a velocity") { flight.Stop(); }  // As the end after a gap of the UI thread.
                CheckMissionPlannerFlies(flight, when);
                alerts.None("Fly To Here " + when);
            });
        }
        // A link that works. NOMAD holds without a depth scan and is quiet; it ends 3 s later.
        WithAlerts((flight, alerts) =>
        {
            flight.Fly(false);
            flight.Peer.Until(() => { flight.UpdateWithoutVideo(); return flight.Wire.Count == 2; },
                "the hold without a depth scan");
            Check(flight.Active && flight.Wire.Last().vx == 0, "NOMAD does not hold: " + flight.Sent);
            WaitUi(flight.FlyToHere(), "the target");
            for (var clock = Stopwatch.StartNew(); clock.ElapsedMilliseconds < 3500;)
            { flight.UpdateWithoutVideo(); flight.Peer.Pump(30); }
            flight.ReadAll();
            Check(!flight.Active && flight.Wire.Count == 2 && flight.Status.EndsWith(" stopped: a new guided target; " +
                MissionPlannerFlies, StringComparison.Ordinal), "Fly To Here during a hold: " + flight.Sent);
            alerts.None("Fly To Here during a hold");
        });
        // The same point as before the command: Mission Planner's record of the target does not change.
        ForBoth(flight =>
        {
            WaitUi(flight.FlyToHere(), "the first target");
            flight.ReadAll();
            flight.Fly(false);
            Check(flight.Active, "The target before the start ended the command: " + flight.Status);
            WaitUi(flight.FlyToHere(), "the same target");
            flight.Stop();
            CheckMissionPlannerFlies(flight, "to the same point");
        });
    }));

    // The link stalls and NOMAD ends. The link frees, and NOMAD waits for a report. Then the operator clicks Fly To Here,
    // and the write of the target stalls for longer than that wait. The hold must not follow the target. samePoint:
    // Mission Planner's record does not change, so only the packet shows the target.
    private static void AStalledTargetGetsNoHold(bool samePoint) => WithTime("_waitLimitMilliseconds", 60000, () =>
        WithTime("_targetWaitMilliseconds", 2000, () => WithTime("_reportWaitMilliseconds", 2000, () => ForBoth(flight =>
    {
        if (samePoint) { WaitUi(flight.FlyToHere(), "the first target"); }
        flight.Fly(false); flight.ReadAll();
        var other = flight.StallOtherWrite();
        flight.Stop();
        WaitUi(() => flight.HoldWaitsForLink, "the hold at the link");
        flight.Link.ReleaseOne();
        WaitUi(() => flight.HoldWaitsForReport, "the short wait of the hold");
        var target = flight.FlyToHere();
        Check(flight.Link.Entered.Wait(1500) && flight.HoldWaitsForReport, "The target did not reach the link in that wait");
        WaitUi(() => !flight.HoldWaitsForReport && flight.HoldWaitsForLink, "the end of the short wait");
        flight.EndStall();
        WaitUi(Task.WhenAll(other, target), "the writes of Mission Planner");
        CheckMissionPlannerFlies(flight, "in a second stall");
    }))));

    // Somebody writes just before the hold, but Mission Planner has no new target: the long wait is not for this case.
    private static void ABusyLinkGivesNoLongWait() => WithTime("_waitLimitMilliseconds", 600000, () =>
        WithTime("_targetWaitMilliseconds", 600000, () => ForBoth(flight =>
    {
        flight.Fly(false); flight.ReadAll();
        var other = flight.StallOtherWrite();
        flight.Stop();
        WaitUi(() => flight.HoldWaitsForLink, "the hold at the link");
        flight.EndStall();
        WaitUi(other, "the write that stalled");
        flight.Peer.Until(() => flight.Wire.Count == 2, () => "the hold after one other write: " + flight.Sent);
        flight.ReadAll();
        flight.CheckHold(1, "A stop during one other write");
    })));

    // Many small writes: each time that NOMAD waits for a report, somebody takes the link, and NOMAD finds it held after
    // that wait. So only the limit can end the waits, and then the hold goes out. exit: Mission Planner closes, and the
    // time that the link is held counts too.
    private static void ManySmallWritesDelayTheHoldShortly(bool exit) => WithTime("_waitLimitMilliseconds", 1000, () =>
        WithTime("_reportWaitMilliseconds", 200, () => ForBoth(flight =>
    {
        flight.Fly(false); flight.ReadAll();
        var other = flight.StallOtherWrite();
        var written = typeof(FlightCommand).GetField("_holdTicks", System.Reflection.BindingFlags.Static |
            System.Reflection.BindingFlags.NonPublic);
        long before = (long)written.GetValue(null);
        int rounds = 0;
        bool done = false, alwaysHeld = true;
        var end = Task.CompletedTask;
        if (exit)
        {
            end = Task.Factory.StartNew(() => FlightCommand.Close(flight.Peer.Config, 60000), TaskCreationOptions.LongRunning);
        }
        else { flight.Stop(); }
        WaitUi(() => flight.HoldWaitsForLink, "the hold at the link");
        var writes = Task.Factory.StartNew(() =>
        {
            while (!Volatile.Read(ref done))
            {
                // After the hold, NOMAD waits one more time and does not look at the link.
                if (!flight.HoldWaitsForReport || (long)written.GetValue(null) != before) { Thread.Yield(); continue; }
                lock (flight.Peer.Connection.writelock)
                {
                    alwaysHeld &= flight.HoldWaitsForReport;
                    while (flight.HoldWaitsForReport && !Volatile.Read(ref done)) { Thread.Yield(); }
                    alwaysHeld &= SpinWait.SpinUntil(() => flight.HoldWaitsForLink, 5000);
                    rounds++;
                    Thread.Sleep(300);
                }
            }
        }, TaskCreationOptions.LongRunning);
        try
        {
            flight.EndStall();
            WaitUi(other, "the write that stalled");
            flight.Peer.Until(() => flight.Wire.Count == 2, () => "the hold on a busy link after " + rounds + " waits: " +
                flight.Sent);
            WaitUi(end, "the exit");
        }
        finally { Volatile.Write(ref done, true); WaitUi(writes, "the small writes"); }
        flight.ReadAll();
        flight.CheckHold(1, "An end on a busy link");
        // 200 ms for each wait, and one more after the limit. With 300 ms for each write, the exit has time for 2 or 3.
        Check(alwaysHeld && rounds > 1 && rounds <= (exit ? 4 : 7), "The hold waited " + rounds +
            " times; the link was held after each wait: " + alwaysHeld);
    })));

    // Mission Planner wrote its target, but its thread is slow: the report waits for the gate.
    private static void WithLateReport(Action<ManualResetEventSlim> test)
    {
        var gate = new ManualResetEventSlim();
        Action<global::MissionPlanner.MAVLinkInterface, MAVLink.MAVLinkMessage> wait = (link, packet) =>
        { if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_GLOBAL_INT) { gate.Wait(10000); } };
        LinkPackets.Sent += wait;  // Before the start of the command, so it runs before the reader of the command.
        try { test(gate); }
        finally { gate.Set(); LinkPackets.Sent -= wait; }
    }

    // A target to the same point as before goes out just before the hold, and its report comes after the hold. The hold
    // possibly stopped that flight, so the operator must know.
    private static void ALateReportAlerts() => WithTime("_lateReportMilliseconds", 10000, () =>
        WithAlerts((flight, alerts) =>
    {
        WaitUi(flight.FlyToHere(), "the first target");
        WithLateReport(gate =>
        {
            flight.Fly(false); flight.ReadAll();
            var target = flight.StallFlyToHere();
            flight.Stop();
            WaitUi(() => flight.HoldWaitsForLink, "the hold at the link");
            flight.EndStall();
            flight.Peer.Until(() => flight.Wire.Count == 2, () => "the hold before the report: " + flight.Sent);
            gate.Set();
            WaitUi(target, "the write of the target");
            flight.ReadAll();
            Check(flight.Wire.Count == 2 && flight.Status.EndsWith(TargetWithHold, StringComparison.Ordinal),
                "A report after the hold: " + flight.Sent);
            alerts.CheckTarget();
        });
    }));

    // The waits are at their limit, and the last look found the link held: the report of that write can still come.
    private static void TheLimitLeavesTimeForOneReport() => WithTime("_waitLimitMilliseconds", 0, () =>
        WithTime("_reportWaitMilliseconds", 5000, () => ForBoth(flight => WithLateReport(gate =>
    {
        flight.Fly(false); flight.ReadAll();
        var target = flight.StallFlyToHere();
        flight.Stop();
        WaitUi(() => flight.HoldWaitsForLink, "the hold at the link");
        flight.EndStall();
        WaitUi(() => flight.HoldWaitsForReport, "the wait for the report");
        gate.Set();
        WaitUi(target, "the write of the target");
        CheckMissionPlannerFlies(flight, "at the limit of the waits");
    }))));

    // The command ends while its first velocity waits for the link, and then the link closes. Nothing went out.
    private static void ARefusedVelocityGivesNoAlert() => WithAlerts((flight, alerts) =>
    {
        flight.Start();
        var other = flight.StallOtherWrite();
        flight.Update();
        WaitUi(() => flight.HoldWaitsForLink, "the first velocity at the link");
        flight.Stop();
        flight.Link.CloseInWrite = true;
        flight.EndStall();
        WaitUi(other, "the write that stalled");
        flight.Peer.Until(() => !FlightCommand.Commanding, "the end of the command");
        Check(flight.Wire.Count == 0 && flight.Status.Contains("; no hold sent: "), "A refused velocity: " + flight.Sent);
        alerts.None("A refused velocity");
    });

    private const string TargetWithHold = "; zero-velocity setpoint written to the link. A guided target came at about the " +
        "same time as this hold. Send it again if the aircraft does not fly to it.";

    // The link of the command hangs. The operator flies the aircraft on its second link: the hold must not stop that flight
    // when the first link frees. It can also be a different aircraft with the same number, so the alert stays red.
    private static void ATargetOnAnotherLinkCancelsTheHold()
    {
        using (var other = new TrackingPeer())
        {
            global::MissionPlanner.MainV2.Comports.Add(other.Connection);
            try
            {
                WithAlerts((flight, alerts) =>
                {
                    flight.Fly(false); flight.ReadAll();
                    var write = flight.StallOtherWrite();
                    flight.Stop();
                    other.Connection.setPositionTargetGlobalInt(201, 42, true, false, false, false,
                        MAVLink.MAV_FRAME.GLOBAL_RELATIVE_ALT_INT, 45.001, .001, 50, 0, 0, 0, 0, 0);
                    flight.EndStall();
                    WaitUi(write, "the write that stalled");
                    flight.Peer.Until(() => !FlightCommand.Commanding, "the end of the command");
                    flight.ReadAll();
                    Check(flight.Wire.Count == 1 && flight.Status.EndsWith("; no hold sent: Mission Planner sent a guided " +
                        "target to the same system number on another link. Take over by radio if the aircraft flies on.",
                        StringComparison.Ordinal), "Fly To Here on the second link: " + flight.Sent);
                    alerts.Red();
                });
            }
            finally { global::MissionPlanner.MainV2.Comports.Remove(other.Connection); }
        }
    }

    // The write of the hold stalls. Before it goes out, the operator uses the second link of the aircraft, or another
    // station commands the aircraft. The hold stops that flight, so the operator must know that.
    private static void ATargetDuringTheWriteOfTheHoldAlerts()
    {
        foreach (bool secondLink in new[] { true, false })
        {
            using (var other = new TrackingPeer())
            {
                global::MissionPlanner.MainV2.Comports.Add(other.Connection);
                try
                {
                    WithAlerts((flight, alerts) =>
                    {
                        flight.Fly(false); flight.ReadAll();
                        flight.Link.Entered.Reset(); flight.Link.Stall = true;
                        flight.Stop();
                        Check(flight.Link.Entered.Wait(5000), "The hold did not reach the link");
                        if (secondLink)
                        {
                            other.Connection.setPositionTargetGlobalInt(201, 42, true, false, false, false,
                                MAVLink.MAV_FRAME.GLOBAL_RELATIVE_ALT_INT, 45.001, .001, 50, 0, 0, 0, 0, 0);
                        }
                        else
                        {
                            flight.Peer.Send(MAVLink.MAVLINK_MSG_ID.COMMAND_INT, new MAVLink.mavlink_command_int_t
                            { target_system = 201, command = (ushort)MAVLink.MAV_CMD.DO_REPOSITION, x = 450010000, y = 10000 }, 199);
                            flight.Peer.Receive();
                        }
                        flight.EndStall();
                        flight.Peer.Until(() => !FlightCommand.Commanding, "the end of the command");
                        flight.ReadAll();
                        Check(flight.Wire.Count == 2 && flight.Status.EndsWith(TargetWithHold, StringComparison.Ordinal),
                            "A target during the write of the hold: " + flight.Sent);
                        alerts.CheckTarget();
                    });
                }
                finally { global::MissionPlanner.MainV2.Comports.Remove(other.Connection); }
            }
        }
    }

    // Mission Planner also reports a packet as sent when the link closed before the write. That target went nowhere.
    private static void ATargetOnAClosedLinkCancelsNothing()
    {
        using (var other = new TrackingPeer())
        {
            LinkPackets.Watch(other.Connection);
            ForBoth(flight =>
            {
                flight.Fly(false); flight.ReadAll();
                var write = flight.StallOtherWrite();
                flight.Stop();
                if (other.Connection.BaseStream.IsOpen) { other.Connection.Close(); }
                other.Connection.DoOnPacketSent(PositionTarget());
                flight.EndStall();
                WaitUi(write, "the write that stalled");
                flight.ReadAll();
                flight.CheckHold(1, "A stop after a target on a closed link");
            });
        }
    }

    private static MAVLink.MAVLinkMessage PositionTarget() => new MAVLink.MAVLinkMessage(new MAVLink.MavlinkParse()
        .GenerateMAVLinkPacket20(MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_GLOBAL_INT,
            new MAVLink.mavlink_set_position_target_global_int_t { target_system = 201, target_component = 42,
                lat_int = 450010000, lon_int = 10000, alt = 50, type_mask = 3576 }));

    // The exit waits for the hold with a limit. It must include all waits for a target and the time after the hold.
    private static void TheExitHasTimeForTheHold()
    {
        const System.Reflection.BindingFlags fields = System.Reflection.BindingFlags.Static |
            System.Reflection.BindingFlags.NonPublic;
        int Time(Type type, string name) => Convert.ToInt32(type.GetField(name, fields)?.GetValue(null) ?? 1000000);
        int waits = Time(typeof(FlightCommand), "_waitLimitMilliseconds") +
            Time(typeof(FlightCommand), "_reportWaitMilliseconds");
        // The time of the link after the hold runs at the same time as the wait for a late report.
        int after = Math.Max(Time(typeof(FlightCommand), "_lateReportMilliseconds"),
            Time(typeof(FlightCommand), "SettleMilliseconds"));
        int exit = Time(typeof(NOMADPlugin), "FlightHoldMilliseconds");
        Check(waits + after < exit, "The exit has " + exit + " ms, and the hold needs " + (waits + after) + " ms");
    }

    // A command that ends on one aircraft must not replace the red row of another aircraft.
    private static void EachAircraftHasItsOwnAlert() => WithService(service => WithTime("_holdSeconds", .1, () =>
    {
        using (var first = new FlyingCommand(true))
        {
            first.Fly(false);
            first.CloseLinkAndReadAll();
            WaitUi(() => service.Notifications.Count == 1, "the alert of the first aircraft");
            string lost = first.Status;
            using (var second = new FlyingCommand(true))
            {
                second.Fly(false); second.ReadAll();
                var write = second.StallOtherWrite();
                second.Stop();
                WaitUi(() => service.Notifications.Any(row => row.Message == second.Status), "the alert of the second aircraft");
                second.EndStall();
                WaitUi(write, "the write that stalled");
                second.ReadAll();
                WaitUi(() => service.Notifications.Any(row => row.Severity == NotificationSeverity.Info &&
                    row.Message == second.Status), "the end of the second alert");
                Check(service.Notifications.Count == 2 && service.Notifications.Any(row => row.Message == lost &&
                    row.Severity == NotificationSeverity.Critical), "The alert of the first aircraft is gone: " +
                    string.Join("; ", service.Notifications.Select(row => row.Severity + " " + row.Message)));
            }
        }
    }));

    // Mission Planner disconnects before NOMAD sent a velocity: the aircraft does not fly for NOMAD.
    private static void NoAlertBeforeTheFirstVelocity() => WithAlerts((flight, alerts) =>
    {
        flight.Start();
        flight.CloseLinkAndReadAll();
        Check(!flight.Active && flight.Wire.Count == 0, "A disconnect before the first velocity: " + flight.Sent);
        alerts.None("A disconnect before the first velocity");
    });

    // Another station, for example a companion computer, commands the aircraft, and Mission Planner hears that on the
    // link. A command to another aircraft and a normal mission item end nothing.
    private static void AnotherStationGetsTheAircraft()
    {
        MAVLink.mavlink_set_position_target_global_int_t Target(byte system) =>
            new MAVLink.mavlink_set_position_target_global_int_t
            { target_system = system, target_component = 1, lat_int = 450010000, lon_int = 10000, alt = 50, type_mask = 3576 };
        MAVLink.mavlink_mission_item_int_t Item(byte current) => new MAVLink.mavlink_mission_item_int_t
        { target_system = 201, target_component = 42, x = 450010000, y = 10000, z = 50, command = 16, current = current };
        var old = new MAVLink.mavlink_mission_item_t
        { target_system = 201, target_component = 42, x = 45.001f, y = .001f, z = 50, command = 16, current = 2 };
        // As "Go to location" of QGroundControl.
        MAVLink.mavlink_command_int_t Command(byte system, MAVLink.MAV_CMD command) => new MAVLink.mavlink_command_int_t
        { target_system = system, target_component = 1, command = (ushort)command, param1 = -1, param2 = 1,
            x = 450010000, y = 10000, z = 50 };
        var longCommand = new MAVLink.mavlink_command_long_t { target_system = 201, target_component = 1,
            command = (ushort)MAVLink.MAV_CMD.DO_REPOSITION, param1 = -1, param5 = 45.001f, param6 = .001f, param7 = 50 };
        // ArduPilot obeys a message to system 0 too.
        foreach (var (id, command) in new[] { (MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_GLOBAL_INT, (object)Target(201)),
            (MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_GLOBAL_INT, Target(0)),
            (MAVLink.MAVLINK_MSG_ID.COMMAND_INT, Command(201, MAVLink.MAV_CMD.DO_REPOSITION)),
            (MAVLink.MAVLINK_MSG_ID.COMMAND_INT, Command(0, MAVLink.MAV_CMD.DO_REPOSITION)),
            (MAVLink.MAVLINK_MSG_ID.COMMAND_LONG, longCommand),
            (MAVLink.MAVLINK_MSG_ID.MISSION_ITEM_INT, Item(2)), (MAVLink.MAVLINK_MSG_ID.MISSION_ITEM, old) })
        {
            WithAlerts((flight, alerts) =>
            {
                flight.Fly(false);
                flight.Peer.Send(MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_GLOBAL_INT, Target(202), 199);
                flight.Peer.Send(MAVLink.MAVLINK_MSG_ID.MISSION_ITEM_INT, Item(1), 199);
                flight.Peer.Send(MAVLink.MAVLINK_MSG_ID.COMMAND_INT, Command(202, MAVLink.MAV_CMD.DO_REPOSITION), 199);
                flight.Peer.Send(MAVLink.MAVLINK_MSG_ID.COMMAND_INT, Command(201, MAVLink.MAV_CMD.DO_CHANGE_SPEED), 199);
                flight.Peer.Receive();
                flight.Update();
                flight.Peer.Until(() => flight.Wire.Count == 2, () => "a velocity after other commands: " + flight.Sent);
                flight.Peer.Send(id, command, 199);
                flight.Peer.Receive();
                flight.Update();
                flight.ReadAll();
                Check(!flight.Active && flight.Wire.Count == 2 && flight.Status.EndsWith(" stopped: a new guided target; no " +
                    "command sent: another station has the aircraft (its guided target).", StringComparison.Ordinal),
                    id + " of another station: " + flight.Sent);
                alerts.None(id + " of another station");
            });
        }
    }

    // The same system number on a different link is a different aircraft, for example a simulation.
    private static void ACommandOnAnotherLinkEndsNothing()
    {
        foreach (bool follow in new[] { true, false })
        {
            using (var other = new TrackingPeer())
            using (var flight = new FlyingCommand(follow))  // The newest peer is the selected one.
            {
                LinkPackets.Watch(other.Connection);
                flight.Fly(false);
                other.Send(MAVLink.MAVLINK_MSG_ID.COMMAND_INT, new MAVLink.mavlink_command_int_t
                { target_system = 201, command = (ushort)MAVLink.MAV_CMD.DO_REPOSITION, x = 450010000, y = 10000 }, 199);
                other.Receive();
                other.Connection.setPositionTargetGlobalInt(201, 42, true, false, false, false,
                    MAVLink.MAV_FRAME.GLOBAL_RELATIVE_ALT_INT, 45.001, .001, 50, 0, 0, 0, 0, 0);
                flight.Update();
                flight.Peer.Until(() => flight.Wire.Count == 2, () => "a velocity after commands on another link: " +
                    flight.Sent);
            }
        }
    }

    // Mission Planner 1.3.83 sends no DO_REPOSITION, but a script or another plugin can send it on its link.
    private static void MissionPlannerRepositionGetsNoHold() => WithAlerts((flight, alerts) =>
    {
        flight.Fly(false);
        flight.Peer.Connection.sendPacket(new MAVLink.mavlink_command_int_t { target_system = 201, target_component = 1,
            command = (ushort)MAVLink.MAV_CMD.DO_REPOSITION, param2 = 1, x = 450010000, y = 10000, z = 50 }, 201, 42);
        flight.Update();
        CheckMissionPlannerFlies(flight, "as a reposition command");
        alerts.None("A reposition command");
    });

    // Mission Planner subscribes to its packet events without a lock, so it can lose the handler of NOMAD. NOMAD must then
    // read the link again, one time for each packet, and must never lose the handler of Mission Planner.
    private static void LostPacketHandlerComesBack()
    {
        using (var peer = new TrackingPeer())
        {
            var hidden = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic;
            System.Reflection.FieldInfo Field(string name) => typeof(global::MissionPlanner.MAVLinkInterface).GetField(name, hidden);
            int Own(global::MissionPlanner.MAVLinkInterface link, string name) => ((Delegate)Field(name).GetValue(link))?.GetInvocationList()
                .Count(handler => handler.Method.DeclaringType.Assembly == typeof(LinkPackets).Assembly) ?? 0;
            int read = 0;
            Action<global::MissionPlanner.MAVLinkInterface, MAVLink.MAVLinkMessage> reader = (link, message) =>
            { if (link == peer.Connection && message.msgid == (uint)MAVLink.MAVLINK_MSG_ID.DEBUG) { read++; } };
            LinkPackets.Received += reader;
            try
            {
                foreach (string name in new[] { "_OnPacketReceived", "_OnPacketSent" }) { Field(name).SetValue(peer.Connection, null); }
                peer.Receive(); Check(read == 0, "The fixture did not remove the handler");
                peer.ReadClock();
                peer.Receive(); Check(read == 1, "NOMAD got one packet " + read + " times after its handler was lost");
                LinkPackets.Watch(peer.Connection);
                Check(Own(peer.Connection, "_OnPacketReceived") == 1 && Own(peer.Connection, "_OnPacketSent") == 1,
                    "NOMAD does not have one handler for each event");
            }
            finally { LinkPackets.Received -= reader; }

            // Mission Planner subscribes while NOMAD adds its handler again and again. NOMAD removes its own handler with the
            // atomic step too, so only Mission Planner can lose one, and never its own. A new link keeps the lists short.
            const int Links = 150, Each = 40;
            int refused = 0, again = 0;
            foreach (string name in new[] { "_OnPacketReceived", "_OnPacketSent" })
            {
                bool receives = name == "_OnPacketReceived";
                var fields = System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic;
                var exchange = (Delegate)typeof(LinkPackets).GetField(receives ? "_received" : "_sent", fields).GetValue(null);
                var own = (Delegate)typeof(LinkPackets).GetField(receives ? "_raiseReceived" : "_raiseSent", fields).GetValue(null);
                for (int i = 0; i < Links; i++)
                {
                    var shared = new global::MissionPlanner.MAVLinkInterface();
                    var planner = Enumerable.Range(0, Each).Select(number =>
                        new EventHandler<MAVLink.MAVLinkMessage>((sender, message) => { GC.KeepAlive(number); })).ToArray();
                    var other = Task.Factory.StartNew(() =>
                    {
                        foreach (var handler in planner)
                        { if (receives) { shared.OnPacketReceived += handler; } else { shared.OnPacketSent += handler; } }
                    }, TaskCreationOptions.LongRunning);
                    do
                    {
                        LinkPackets.Watch(shared);
                        object present = exchange.DynamicInvoke(shared, null, null);
                        exchange.DynamicInvoke(shared, Delegate.Remove((Delegate)present, own), present);
                        again++;
                    }
                    while (!other.IsCompleted);
                    other.GetAwaiter().GetResult();
                    LinkPackets.Watch(shared);
                    var handlers = ((Delegate)Field(name).GetValue(shared)).GetInvocationList();
                    refused += planner.Count(handler => !handlers.Contains(handler));
                    Check(Own(shared, name) == 1, "NOMAD has " + Own(shared, name) + " handlers for " + name);
                }
            }
            Check(refused == 0, refused + " handlers of Mission Planner were lost in " + again + " subscriptions of NOMAD");
        }
    }

    // Mission Planner uses its packet events too, so a command must change nothing there. And no command stays in a
    // list after its end, also when the end comes during the start.
    private static void CommandsLeaveThePacketEventsAlone()
    {
        using (var flight = new FlyingCommand(true))
        {
            LinkPackets.Watch(flight.Peer.Connection);
            object Event(string name) => flight.Peer.Connection.GetType().GetField(name, System.Reflection.BindingFlags
                .Instance | System.Reflection.BindingFlags.NonPublic).GetValue(flight.Peer.Connection);
            Delegate Own(string name) => (Delegate)typeof(LinkPackets).GetField(name, System.Reflection.BindingFlags.Static |
                System.Reflection.BindingFlags.NonPublic)?.GetValue(null);
            object received = Event("_OnPacketReceived"), sent = Event("_OnPacketSent");
            Check(received != null && sent != null, "NOMAD does not watch the packets of the link");
            void Unchanged(string when) => Check(ReferenceEquals(received, Event("_OnPacketReceived")) &&
                ReferenceEquals(sent, Event("_OnPacketSent")), "NOMAD changed an event of Mission Planner " + when);
            flight.Fly(false); Unchanged("at the start of a command");
            flight.Stop(); flight.ReadAll(); Unchanged("at the end of a command");
            // LOITER: the end sends nothing, so that each command is short.
            flight.Peer.Heartbeat(5); flight.Peer.Refresh();
            var target = OutputController.CaptureTarget(flight.Peer.Config);
            var sender = GetField<LatestSender>(flight.Follow, "_output");
            bool done = false;
            var end = Task.Factory.StartNew(() => { while (!Volatile.Read(ref done)) { FlightCommand.EndCurrent("test"); } },
                TaskCreationOptions.LongRunning);
            for (int i = 0; i < 2000; i++)
            {
                var command = new FlightCommand(target, "fly follow", "Follow stopped: ", .5, sender, null, null);
                Check(command.Start() == null, "The command did not start");
                command.End("Follow stopped: test");
            }
            Volatile.Write(ref done, true);
            WaitUi(end, "the other thread");
            Unchanged("in 2000 commands");
            foreach (string name in new[] { "Received", "Sent" })
            {
                Check(Own(name)?.GetInvocationList().Any(reader => reader.Target is FlightCommand) != true,
                    "A command that ended still reads packets: " + name);
            }
        }
    }

    // "Fly To Here Alt" changes only the altitude for the next target. It sends nothing, so NOMAD flies on.
    private static void MissionPlannerAltitudeEndsNothing() => ForBoth(flight =>
    {
        flight.Fly(false);
        flight.Peer.Connection.MAV.GuidedMode.z = 30; flight.Peer.Connection.MAV.GuidedMode.frame = 3;
        flight.Update();
        flight.Peer.Until(() => flight.Wire.Count == 2, () => "a velocity after the altitude: " + flight.Sent);
        flight.Stop(); flight.ReadAll();
        flight.CheckHold(2, "A stop after the altitude");
        // The operator used Fly To Here before, and now gives the altitude 0: Mission Planner sends nothing.
        WaitUi(flight.FlyToHere(), "a target before the start");
        flight.Start();
        flight.Peer.Connection.MAV.GuidedMode.z = 0;
        flight.Update();
        flight.Peer.Until(() => flight.Wire.Count == 4, () => "a velocity after the altitude 0: " + flight.Sent);
        Check(flight.Active && flight.Wire.Last().vx > .5, "The altitude 0 ended the command: " + flight.Sent);
    });

    private const string NotSeen = "; zero-velocity setpoint written to the link. NOMAD did not see the new target of " +
        "Mission Planner go out. Send it again if the aircraft does not fly to it.";

    // The write of the target failed, and Mission Planner only logged that. The aircraft stops, and the operator knows why.
    private static void FailedMissionPlannerTargetAlerts() => WithAlerts((flight, alerts) =>
    {
        flight.Fly(false); flight.ReadAll();
        flight.Link.Fault = new TimeoutException("Injected write timeout");
        var target = flight.FlyToHere();
        WaitUi(() => target.IsCompleted, "the failed target");
        Check(target.IsFaulted && target.Exception != null, "The target did not fail");
        flight.Link.Fault = null;
        flight.Stop();
        flight.Peer.Until(() => !FlightCommand.Commanding, "the end of the command");
        flight.ReadAll();
        Check(flight.Wire.Count == 2 && flight.Wire.Last().vx == 0 && flight.Status.EndsWith(NotSeen,
            StringComparison.Ordinal), "A target that Mission Planner could not send: " + flight.Sent);
        alerts.Red();
        alerts.NotAgain();
    });

    // Mission Planner has set its target, but its thread writes it only after the hold. The aircraft obeys the last message,
    // so it flies to the target. NOMAD sends nothing after it.
    private static void ALateMissionPlannerTargetComesLast() => WithAlerts((flight, alerts) =>
    {
        var order = new ConcurrentQueue<string>();
        var observer = flight.Peer.Observer;
        flight.Peer.Observer = (packet, ticks) =>
        {
            if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_LOCAL_NED)
            { order.Enqueue(packet.ToStructure<Setpoint>().vx == 0 ? "hold" : "velocity"); }
            if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_GLOBAL_INT) { order.Enqueue("target"); }
            observer(packet, ticks);
        };
        flight.Fly(false);
        var record = flight.Peer.Connection.MAV.GuidedMode;
        record.x = 450010000; record.y = 10000; record.z = 50;
        flight.Peer.Connection.MAV.GuidedMode = record;
        flight.Update();
        flight.Peer.Until(() => !FlightCommand.Commanding, "the end of the command");
        WaitUi(flight.FlyToHere(), "the late target");
        flight.ReadAll();
        Check(string.Join(" ", order) == "velocity hold target" && flight.Status.EndsWith(NotSeen, StringComparison.Ordinal),
            "The aircraft got: " + string.Join(" ", order) + " (" + flight.Status + ")");
        alerts.Red();
    });

    // The link stalls at the stop, and the heartbeat is still new: the operator must know after 1 s that the hold waits.
    // The alert ends when the hold is on the link, or when the pilot has the aircraft.
    private static void AWaitingHoldAlerts()
    {
        foreach (string end in new[] { "hold", "pilot", "Mission Planner", "exit" })
        {
            WithAlerts((flight, alerts) => WithTime("_holdSeconds", end == "exit" ? 1000.0 : 1.0, () =>
            {
                flight.Fly(false); flight.ReadAll();
                var other = flight.StallOtherWrite();
                if (end == "exit")
                {
                    // Without the notifications of the plugin, which end first at a real exit.
                    FlightCommand.Close(flight.Peer.Config, 100);
                    alerts.Red();
                    flight.EndStall();
                    return;
                }
                var clock = Stopwatch.StartNew();
                flight.Stop();
                alerts.Red();
                Check(clock.ElapsedMilliseconds > 900, "The alert came after " + clock.ElapsedMilliseconds + " ms");
                Check(flight.Status.EndsWith("; sending a zero-velocity setpoint.", StringComparison.Ordinal), flight.Status);
                if (end == "pilot") { flight.Peer.Heartbeat(5); flight.Peer.Refresh(); }
                var target = end == "Mission Planner" ? flight.FlyToHere() : Task.CompletedTask;
                if (end == "Mission Planner")
                { flight.Peer.Until(() => flight.Peer.Connection.MAV.GuidedMode.x != 0, "the target"); }
                flight.EndStall();
                WaitUi(Task.WhenAll(other, target), "the writes of Mission Planner");
                flight.ReadAll();
                alerts.Settled();
                if (end == "hold") { flight.CheckHold(1, "A stop on a stalled link"); }
                else { Check(flight.Wire.Count == 1, "The " + end + " has the aircraft, and NOMAD sent: " + flight.Sent); }
            }));
        }
    }

    // The normal ends give no alert, and an alert speaks once.
    private static void AlertsOnlyWhenTheAircraftCanFlyOn()
    {
        WithAlerts((flight, alerts) =>
        {
            flight.Fly(false); flight.Stop(); flight.ReadAll();
            alerts.None("An operator stop");
            flight.Start();
            flight.Peer.Heartbeat(5); flight.Peer.Refresh();
            flight.Update();
            Check(!flight.Active, "LOITER did not end the command");
            alerts.None("LOITER");
        });
        var spoken = (Dictionary<string, long>)AudioField("_lastSpoken").GetValue(null);
        try
        {
            WithAlerts((flight, alerts) =>
            {
                var sound = SetSilentVoice();
                AudioAlerts.ApplyConfig(new NOMADConfig { AudioAlerts = true, AltitudeCallouts = false });
                string phrase = "NOMAD stopped " + flight.Name + ". Take over by radio if the aircraft flies on.";
                flight.Fly(false);
                flight.CloseLinkAndReadAll();
                WaitUi(() => { lock (spoken) { return spoken.ContainsKey(phrase); } }, "the spoken alert");
                WaitUi(() => sound.Length > 1000, "the sound of the silent voice for " + flight.Name);
            });
        }
        finally { AudioAlerts.Shutdown(); WaitForVoiceEnd(); }
    }

    private static System.Reflection.FieldInfo AudioField(string name) => typeof(AudioAlerts).GetField(name,
        System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);

    // The voice writes its sound into the memory, because a GitHub runner has no audio device. A new TrackingPeer turns the
    // voice off, and its worker then disposes this synthesizer. So each flight sets a new one after the old worker ended.
    private static MemoryStream SetSilentVoice()
    {
        WaitForVoiceEnd();
        var voice = AudioField("_tts");
        var sound = new MemoryStream();
        object silent = Activator.CreateInstance(voice.FieldType);
        voice.FieldType.GetMethod("SetOutputToWaveStream").Invoke(silent, new object[] { sound });
        voice.SetValue(null, silent);
        return sound;
    }

    // Until then, a phrase can fail and show a notification in the next case.
    private static void WaitForVoiceEnd() =>
        WaitUi(() => AudioField("_speechWorker").GetValue(null) == null, "the end of the voice worker");

    // The pilot had the aircraft before the link closed: that is the reason, and there is no alert.
    private static void ThePilotComesBeforeAClosedLink() => WithAlerts((flight, alerts) =>
    {
        flight.Fly(false);
        flight.Peer.Heartbeat(5); flight.Peer.Refresh();
        flight.CloseLinkAndReadAll();
        Check(!flight.Active && flight.Status.EndsWith("; no command sent: the mode is LOITER, not GUIDED.",
            StringComparison.Ordinal), "A closed link after LOITER: " + flight.Status);
        alerts.None("A closed link after LOITER");
    });

    // A second video window on the same aircraft, for example the pop-out, has Depth on. Its obstacle points are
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
            // The command starts while the first message of three is in a stalled write. A stalled link has no answer of
            // the clock, so NOMAD gets it before.
            flight.Peer.ReadyToFly();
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
