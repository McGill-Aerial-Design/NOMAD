// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Collections;
using Stopwatch = System.Diagnostics.Stopwatch;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Threading;
using NOMAD.MissionPlanner;

// Compile-time device doubles keep this production-source test silent and deterministic.
namespace System.Media
{
    public sealed class SoundPlayer : IDisposable
    {
        public static readonly ConcurrentQueue<SoundPlayer> Players = new ConcurrentQueue<SoundPlayer>();
        public Stream Stream { get; }
        // Windows plays one of these sounds for each process: a new one ends the one before.
        public static volatile SoundPlayer Looping;
        public static volatile int LoopThread;
        public bool Stopped, Disposed;
        public SoundPlayer(Stream stream) { Stream = stream; Players.Enqueue(this); }
        public void PlayLooping() { LoopThread = Thread.CurrentThread.ManagedThreadId; Looping = this; }
        public void PlaySync() { Looping = null; }
        public void Stop() { Stopped = true; Looping = null; }
        public void Dispose() { Disposed = true; }
    }
}
namespace System.Speech.Synthesis
{
    public sealed class SpeechSynthesizer : IDisposable
    {
        public static readonly ConcurrentQueue<string> Spoken = new ConcurrentQueue<string>();
        public static readonly ManualResetEventSlim Preparing = new ManualResetEventSlim();
        public static readonly ManualResetEventSlim ReleasePreparation = new ManualResetEventSlim(true);
        public static readonly ManualResetEventSlim Speaking = new ManualResetEventSlim();
        public static readonly ManualResetEventSlim ReleaseSpeech = new ManualResetEventSlim(true);
        public static int Disposals;
        public static bool FailPreparation, FailSpeech;
        public static int FailuresLeft;
        public int Rate { get; set; }
        public int Volume { get; set; }
        public void SetOutputToDefaultAudioDevice()
        {
            Preparing.Set();
            if (!ReleasePreparation.Wait(3000)) { throw new Exception("Speech preparation was not released"); }
            if (FailPreparation) { throw new InvalidOperationException("Injected missing audio device"); }
        }
        public void Speak(string text)
        {
            if (FailSpeech || Interlocked.Decrement(ref FailuresLeft) >= 0)
            { throw new InvalidOperationException("Injected lost audio device"); }
            Spoken.Enqueue(text); Speaking.Set();
            if (!ReleaseSpeech.Wait(3000)) { throw new Exception("Speech was not released"); }
        }
        public void Dispose() { Interlocked.Increment(ref Disposals); }
    }
}
namespace NOMAD.MissionPlanner
{
    public sealed class NOMADConfig { public bool AudioAlerts = true, AltitudeCallouts = true; }
    public static class Log
    {
        public static readonly ConcurrentQueue<string> Errors = new ConcurrentQueue<string>();
        public static void Error(string message, Exception error) { Errors.Enqueue(message + ": " + error.Message); }
    }
    public sealed class NotificationService
    {
        public static NotificationService Shared = new NotificationService();
        public static readonly ConcurrentQueue<string> Failures = new ConcurrentQueue<string>();
        public void AddFailure(string work, Exception error, int repeatSeconds) { Failures.Enqueue(work + ": " + error.Message); }
    }
}
internal static class AudioAlertsTests
{
    private static void Require(bool condition, string diagnostic)
    { if (!condition) { throw new Exception(diagnostic); } }
    private static void Wait(Func<bool> condition, string diagnostic) =>
        Require(SpinWait.SpinUntil(condition, 2000), diagnostic);
    private static void Stop()
    {
        AudioAlerts.Shutdown();
        var worker = typeof(AudioAlerts).GetField("_speechWorker", BindingFlags.Static | BindingFlags.NonPublic);
        Wait(() => worker.GetValue(null) == null, "Muted speech worker did not retire");
    }
    private static void CooldownClocks()
    {
        var flags = BindingFlags.Static | BindingFlags.NonPublic;
        var played = (IDictionary)typeof(AudioAlerts).GetField("_lastPlayed", flags).GetValue(null);
        var spoken = (IDictionary)typeof(AudioAlerts).GetField("_lastSpoken", flags).GetValue(null);
        Require(played.GetType().GenericTypeArguments[1] == typeof(long) &&
            spoken.GetType().GenericTypeArguments[1] == typeof(long),
            "Audio cooldowns still use wall-clock timestamps and can stall after a backward clock correction");
        AudioAlerts.ApplyConfig(new NOMADConfig());
        var queueLock = typeof(AudioAlerts).GetField("_queueLock", flags).GetValue(null);
        lock (queueLock)
        {
            long recent = Stopwatch.GetTimestamp() - 9 * Stopwatch.Frequency;
            played[AlertKind.BatteryCritical] = recent;
            AudioAlerts.Play(AlertKind.BatteryCritical);
            Require((long)played[AlertKind.BatteryCritical] == recent, "Critical beep repeated before ten seconds");
            long elapsed = Stopwatch.GetTimestamp() - 11 * Stopwatch.Frequency;
            played[AlertKind.BatteryCritical] = elapsed;
            AudioAlerts.Play(AlertKind.BatteryCritical);
            Require((long)played[AlertKind.BatteryCritical] > elapsed, "Critical beep remained suppressed after ten seconds");
            AudioAlerts.Shutdown(); // Retire queued beep work before the compile-time fixture can reach Console.Beep.
        }
        AudioAlerts.ApplyConfig(new NOMADConfig());
        const string phrase = "elapsed cooldown";
        spoken[phrase] = Stopwatch.GetTimestamp() - 9 * Stopwatch.Frequency;
        AudioAlerts.Speak(phrase);
        AudioAlerts.Speak(phrase);
        Wait(() => System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains(phrase), "Elapsed speech cooldown stayed muted");
        Stop();
        Require(System.Speech.Synthesis.SpeechSynthesizer.Spoken.Count(text => text == phrase) == 1,
            "Identical speech repeated before its cooldown elapsed");
    }
    // The operator must know that a warning has no voice.
    private static void LostVoice()
    {
        AudioAlerts.ApplyConfig(new NOMADConfig());
        AudioAlerts.Speak("before the loss", ignoreRateLimit: true);
        Wait(() => System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("before the loss"), "The voice did not start");
        int disposals = System.Speech.Synthesis.SpeechSynthesizer.Disposals;
        System.Speech.Synthesis.SpeechSynthesizer.FailSpeech = true;
        AudioAlerts.Speak("during the loss", ignoreRateLimit: true);
        Wait(() => NotificationService.Failures.Contains("Voice alerts: Injected lost audio device"),
            "A lost voice gave no notification");
        Wait(() => System.Speech.Synthesis.SpeechSynthesizer.Disposals == disposals + 2,
            "A failed phrase did not get one more try, or the failed synthesizer stayed in use");
        System.Speech.Synthesis.SpeechSynthesizer.FailSpeech = false;
        AudioAlerts.Speak("after the loss", ignoreRateLimit: true);
        Wait(() => System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("after the loss"), "The voice did not come back");
        Require(!System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("during the loss"), "A phrase got more than two tries");
        System.Speech.Synthesis.SpeechSynthesizer.FailuresLeft = 1;
        AudioAlerts.Speak("one failure", ignoreRateLimit: true);
        Wait(() => System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("one failure"), "A phrase that failed one time was lost");
        Stop();
    }
    // The first phrase plays while the others wait.
    private static void CriticalFirst()
    {
        AudioAlerts.ApplyConfig(new NOMADConfig());
        System.Speech.Synthesis.SpeechSynthesizer.Speaking.Reset();
        System.Speech.Synthesis.SpeechSynthesizer.ReleaseSpeech.Reset();
        AudioAlerts.Speak("order playing", ignoreRateLimit: true);
        Require(System.Speech.Synthesis.SpeechSynthesizer.Speaking.Wait(2000), "The first phrase did not start");
        AudioAlerts.Speak("order normal 1", ignoreRateLimit: true);
        AudioAlerts.Speak("order critical 1", ignoreRateLimit: true, critical: true);
        AudioAlerts.Speak("order normal 2", ignoreRateLimit: true);
        AudioAlerts.Speak("order critical 2", ignoreRateLimit: true, critical: true);
        System.Speech.Synthesis.SpeechSynthesizer.ReleaseSpeech.Set();
        string[] Order() => System.Speech.Synthesis.SpeechSynthesizer.Spoken.Where(text => text.StartsWith("order ")).ToArray();
        Wait(() => Order().Length == 5, "A phrase was lost");
        Require(string.Join(", ", Order()) == "order playing, order critical 1, order critical 2, order normal 1, order normal 2",
            "The voice order is wrong: " + string.Join(", ", Order()));
        Stop();
    }
    // The loop starts on a different thread, because Settings applies the preferences on the UI thread.
    private static void StartWithLoop()
    {
        AudioAlerts.ApplyConfig(new NOMADConfig());
        Wait(() => System.Media.SoundPlayer.Looping != null, "The silent loop did not start");
    }
    // The silent loop keeps the audio device awake for the next voice alert. The unknown kind has no audible beep.
    private static void LoopAfterBeep()
    {
        const BindingFlags flags = BindingFlags.Static | BindingFlags.NonPublic;
        void Pattern() => typeof(AudioAlerts).GetMethod("PlayPattern", flags).Invoke(null, new object[]
            { (AlertKind)99, typeof(AudioAlerts).GetField("_speechRevision", flags).GetValue(null) });
        StartWithLoop();
        var loop = System.Media.SoundPlayer.Looping;
        Require(System.Media.SoundPlayer.LoopThread != Thread.CurrentThread.ManagedThreadId, "The loop starts on the thread of the caller");
        Pattern();
        Require(System.Media.SoundPlayer.Looping == loop, "An alert sound ended the silent loop");
        new System.Media.SoundPlayer(Stream.Null).PlaySync();
        Pattern();
        Require(System.Media.SoundPlayer.Looping == loop, "The silent loop did not start again after another sound");
        Stop();
        Require(System.Media.SoundPlayer.Looping == null, "Mute did not end the silent loop");
    }
    // An audio device that does not answer keeps the lock of the loop. Settings and Shutdown must not wait for it on the UI
    // thread.
    private static void SlowDevice()
    {
        StartWithLoop();
        var device = typeof(AudioAlerts).GetField("_keepWarmLock", BindingFlags.Static | BindingFlags.NonPublic).GetValue(null);
        using (var held = new ManualResetEventSlim())
        using (var release = new ManualResetEventSlim())
        {
            var slow = new Thread(() => { lock (device) { held.Set(); release.Wait(20000); } }) { IsBackground = true };
            slow.Start();
            Require(held.Wait(5000), "The slow device did not start");
            var ui = new Thread(() =>
            {
                AudioAlerts.ApplyConfig(new NOMADConfig { AudioAlerts = false });
                AudioAlerts.ApplyConfig(new NOMADConfig());
                AudioAlerts.Shutdown();
            }) { IsBackground = true };
            ui.Start();
            bool ended = ui.Join(10000);
            release.Set();
            Require(ended, "Settings or Shutdown waited for a slow audio device");
        }
        Wait(() => System.Media.SoundPlayer.Looping == null, "The loop did not end after the slow device came back");
        Require(Log.Errors.Any(line => line.StartsWith("Audio keep-warm stop failed")), "The log does not have the slow device");
        Stop();
    }
    private static int Main()
    {
        StartWithLoop();
        System.Speech.Synthesis.SpeechSynthesizer.ReleaseSpeech.Reset();
        AudioAlerts.Speak("already dispatched", ignoreRateLimit: true);
        Require(System.Speech.Synthesis.SpeechSynthesizer.Speaking.Wait(2000), "First speech did not start");
        AudioAlerts.Speak("queued before mute", ignoreRateLimit: true);
        AudioAlerts.ApplyConfig(new NOMADConfig { AudioAlerts = false });
        Wait(() => System.Media.SoundPlayer.Players.All(player => player.Stopped && player.Disposed && !player.Stream.CanRead),
            "Mute retained the keep-warm player or owned WAV stream");
        System.Speech.Synthesis.SpeechSynthesizer.ReleaseSpeech.Set();
        Stop();
        Require(System.Speech.Synthesis.SpeechSynthesizer.Spoken.SequenceEqual(new[] { "already dispatched" }) &&
            System.Speech.Synthesis.SpeechSynthesizer.Disposals == 1,
            "Mute dispatched queued speech or retained its synthesizer");

        System.Speech.Synthesis.SpeechSynthesizer.Preparing.Reset();
        System.Speech.Synthesis.SpeechSynthesizer.ReleasePreparation.Reset();
        AudioAlerts.ApplyConfig(new NOMADConfig());
        AudioAlerts.Speak("stale during initialization", ignoreRateLimit: true);
        Require(System.Speech.Synthesis.SpeechSynthesizer.Preparing.Wait(2000), "Speech preparation did not start");
        AudioAlerts.Shutdown();
        AudioAlerts.ApplyConfig(new NOMADConfig());
        AudioAlerts.Speak("fresh after reenable", ignoreRateLimit: true);
        System.Speech.Synthesis.SpeechSynthesizer.ReleasePreparation.Set();
        Wait(() => System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("fresh after reenable"),
            "Rapid reenable stranded fresh speech");
        Stop();
        Require(!System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("stale during initialization"),
            "An old speech generation survived mute and reenable");

        AudioAlerts.ApplyConfig(new NOMADConfig());
        System.Speech.Synthesis.SpeechSynthesizer.Speaking.Reset();
        System.Speech.Synthesis.SpeechSynthesizer.ReleaseSpeech.Reset();
        AudioAlerts.Speak("held while changing altitude preference", ignoreRateLimit: true);
        Require(System.Speech.Synthesis.SpeechSynthesizer.Speaking.Wait(2000), "Held preference speech did not start");
        AudioAlerts.Speak("pending altitude", component: "altitude", ignoreRateLimit: true);
        AudioAlerts.Speak("pending battery", component: "battery.1", ignoreRateLimit: true);
        AudioAlerts.ApplyConfig(new NOMADConfig { AltitudeCallouts = false });
        AudioAlerts.Speak("disabled altitude", component: "altitude", ignoreRateLimit: true);
        System.Speech.Synthesis.SpeechSynthesizer.ReleaseSpeech.Set();
        Wait(() => System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("pending battery"),
            "Disabling altitude callouts discarded an already queued battery warning");
        Stop(); Stop();
        Require(!System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("disabled altitude") &&
            !System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("pending altitude") &&
            !AudioAlerts.Enabled && !AudioAlerts.SpeechEnabled && !AudioAlerts.AltitudeCalloutsEnabled,
            "Disabled altitude or shutdown preferences admitted speech");

        AudioAlerts.ApplyConfig(new NOMADConfig());
        var rateLock = typeof(AudioAlerts).GetField("_lock", BindingFlags.Static | BindingFlags.NonPublic).GetValue(null);
        var delayed = new Thread(() => AudioAlerts.Speak("stale before admission", ignoreRateLimit: true))
            { IsBackground = true };
        lock (rateLock)
        {
            delayed.Start();
            Wait(() => (delayed.ThreadState & ThreadState.WaitSleepJoin) != 0, "Speech did not wait for admission");
            AudioAlerts.Shutdown(); AudioAlerts.ApplyConfig(new NOMADConfig());
        }
        Require(delayed.Join(2000), "Retired speech caller did not return");
        AudioAlerts.Speak("new admission", ignoreRateLimit: true);
        Wait(() => System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("new admission"), "Fresh speech was lost");
        Stop();
        Require(!System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("stale before admission"),
            "A rate-limit waiter survived mute and reenable");

        int disposals = System.Speech.Synthesis.SpeechSynthesizer.Disposals;
        System.Speech.Synthesis.SpeechSynthesizer.FailPreparation = true;
        AudioAlerts.ApplyConfig(new NOMADConfig());
        AudioAlerts.Speak("missing device", ignoreRateLimit: true);
        Wait(() => System.Speech.Synthesis.SpeechSynthesizer.Disposals == disposals + 2,
            "Failed speech initialization leaked its synthesizer");
        System.Speech.Synthesis.SpeechSynthesizer.FailPreparation = false;
        AudioAlerts.Speak("device recovered", ignoreRateLimit: true);
        Wait(() => System.Speech.Synthesis.SpeechSynthesizer.Spoken.Contains("device recovered"),
            "Speech did not recover after failed initialization");
        Require(NotificationService.Failures.Contains("Voice alerts: Injected missing audio device"),
            "A voice that cannot start gave no notification");
        Stop();
        Require(Log.Errors.Count == 1 && Log.Errors.Single().Contains("Injected missing audio device"),
            "Audio lifecycle reported unexpected errors");

        long retired = (long)typeof(AudioAlerts).GetField("_speechRevision", BindingFlags.Static | BindingFlags.NonPublic)
            .GetValue(null);
        AudioAlerts.Shutdown(); StartWithLoop();
        int players = System.Media.SoundPlayer.Players.Count;
        typeof(AudioAlerts).GetMethod("PlayPattern", BindingFlags.Static | BindingFlags.NonPublic)
            .Invoke(null, new object[] { AlertKind.BatteryWarning, retired });
        Require(System.Media.SoundPlayer.Players.Count == players, "A retired beep pattern opened an audio device");
        Stop();
        LostVoice();
        CriticalFirst();
        CooldownClocks();
        LoopAfterBeep();
        SlowDevice();
        Console.WriteLine("PASS audio mute, stale initialization, reenable, altitude, resource retirement, lost voice, voice order and silent loop");
        return 0;
    }
}
