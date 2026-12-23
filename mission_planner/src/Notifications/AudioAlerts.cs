// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Audio Alerts
// ============================================================
// Distinct, recognizable beep patterns for in-flight warnings.
// Uses Console.Beep on a background thread so the UI never blocks.
// All alerts respect a global Enabled flag and de-duplicate so the
// same alert won't retrigger faster than its minimum interval.
// ============================================================

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Media;
using System.Speech.Synthesis;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    public enum AlertKind
    {
        BatteryWarning,
        BatteryCritical,
    }

    public static class AudioAlerts
    {
        public static bool Enabled { get; set; } = true;

        // Minimum interval (seconds) before the same alert can re-play.
        private static readonly Dictionary<AlertKind, TimeSpan> MinInterval = new Dictionary<AlertKind, TimeSpan>
        {
            { AlertKind.BatteryWarning,  TimeSpan.FromSeconds(30) },
            { AlertKind.BatteryCritical, TimeSpan.FromSeconds(10) },
        };

        private static readonly Dictionary<AlertKind, long> _lastPlayed = new Dictionary<AlertKind, long>();
        private static readonly Dictionary<string, long> _lastSpoken = new Dictionary<string, long>();
        private static readonly object _lock = new object();
        private static SpeechSynthesizer _tts;
        private static readonly object _ttsLock = new object();

        // ---- Speech queue ----------------------------------------------------
        // Single worker plays one phrase at a time so callers from different
        // components never speak over each other. When a new phrase arrives
        // with the same Component as a still-queued phrase, the queued one is
        // replaced — so a component never speaks outdated info while a fresher
        // update is waiting behind it. The currently-playing phrase is never
        // interrupted (cutting off mid-sentence sounds worse than a small delay).
        private sealed class SpeechItem
        {
            public string Text;
            public string Component; // null => no dedup
            public long Revision;
            public bool Critical; // Goes before the phrases that are not critical.
            public bool Failed;
        }
        private static readonly LinkedList<SpeechItem> _speechQueue = new LinkedList<SpeechItem>();
        private static readonly object _queueLock = new object();
        private static readonly AutoResetEvent _queueSignal = new AutoResetEvent(false);
        private static Thread _speechWorker;
        private static long _speechRevision;

        /// <summary>Enable spoken (text-to-speech) descriptions of alerts.</summary>
        public static bool SpeechEnabled { get; set; } = true;

        /// <summary>Minimum seconds between identical spoken phrases.</summary>
        public static int SpeechMinIntervalSec { get; set; } = 8;

        /// <summary>Enable Airbus-style spoken altitude callouts (see AltitudeCallout).</summary>
        public static bool AltitudeCalloutsEnabled { get; set; } = true;

        /// <summary>
        /// Apply the user's saved audio preferences to the engine. Called at plugin
        /// startup and whenever settings are saved so the toggles take effect live.
        /// The master "audio alerts" switch gates beeps, speech, and altitude callouts;
        /// altitude callouts additionally have their own opt-out.
        /// </summary>
        public static void ApplyConfig(NOMADConfig cfg)
        {
            if (cfg == null) return;
            ApplyPreferences(cfg.AudioAlerts, cfg.AltitudeCallouts);
        }

        public static void Shutdown()
        {
            if (!ApplyPreferences(false, false).Wait(1000))
            { Log.Error("Audio keep-warm stop failed", new TimeoutException("The audio device did not answer in 1 s.")); }
        }

        // Settings and Shutdown run on the UI thread, and a sleeping audio device can need seconds. So the loop starts and stops
        // on another thread.
        private static Task ApplyPreferences(bool enabled, bool altitudeCallouts)
        {
            lock (_queueLock)
            {
                Enabled = SpeechEnabled = enabled;
                AltitudeCalloutsEnabled = enabled && altitudeCallouts;
                if (!enabled)
                {
                    _speechRevision++;
                    _speechQueue.Clear();
                }
                else if (!altitudeCallouts)
                {
                    var node = _speechQueue.First;
                    while (node != null)
                    {
                        var next = node.Next;
                        if (node.Value.Component == "altitude") { _speechQueue.Remove(node); }
                        node = next;
                    }
                }
            }
            _queueSignal.Set();
            // An older call can come last, so the work reads the newest preference.
            return Task.Run(() => { if (Enabled) { StartKeepWarm(); } else { StopKeepWarm(); } });
        }

        /// <summary>
        /// Play an alert if enabled and not rate-limited. Non-blocking.
        /// </summary>
        public static void Play(AlertKind kind, bool ignoreRateLimit = false)
        {
            long revision;
            lock (_queueLock)
            {
                if (!Enabled) { return; }
                revision = _speechRevision;
            }

            lock (_lock)
            {
                long now = Stopwatch.GetTimestamp();
                if (!ignoreRateLimit
                    && _lastPlayed.TryGetValue(kind, out var last)
                    && (now - last) / (double)Stopwatch.Frequency < MinInterval[kind].TotalSeconds)
                {
                    return;
                }
                _lastPlayed[kind] = now;
            }

            // Windows gives no error for a missing audio device here, so a silent beep gives no notification.
            Task.Run(() => Guard.Try("Alert sound", () => PlayPattern(kind, revision), Guard.Notify));
        }

        /// <summary>
        /// Human-readable description of what the pattern sounds like.
        /// </summary>
        public static string DescribePattern(AlertKind kind)
        {
            switch (kind)
            {
                case AlertKind.BatteryWarning:  return "Two descending tones (900Hz → 600Hz) — low battery";
                case AlertKind.BatteryCritical: return "Five rapid alarm beeps (1800Hz) — critical battery";
                default: return "Unknown alert";
            }
        }

        private static bool AudioCurrent(long revision)
        {
            lock (_queueLock) { return Enabled && revision == _speechRevision; }
        }

        private static void PlayPattern(AlertKind kind, long revision)
        {
            if (!AudioCurrent(revision)) { return; }
            // Windows plays one WAV for each process, so another sound can have stopped the silent loop. Start it again, and give
            // the device time to wake up. Without this time, the start of the beeps can be cut. A beep does not stop the loop.
            StartKeepWarm();
            Thread.Sleep(300);

            switch (kind)
            {
                case AlertKind.BatteryWarning:
                    Beep(900, 220, revision); Thread.Sleep(80); Beep(600, 300, revision);
                    break;
                case AlertKind.BatteryCritical:
                    for (int i = 0; i < 5; i++) { Beep(1800, 130, revision); Thread.Sleep(70); }
                    break;
            }
        }

        private static void Beep(int hz, int ms, long revision)
        {
            if (AudioCurrent(revision)) { Console.Beep(hz, ms); }
        }

        /// <summary>
        /// Build an in-memory 16-bit mono PCM WAV of a sine wave (hz 0 = silence).
        /// Returns a stream positioned at 0; the caller owns it. The BinaryWriter is
        /// intentionally not disposed so the underlying stream stays open.
        /// </summary>
        private static MemoryStream BuildWav(int hz, int ms)
        {
            const int sampleRate = 44100;
            const short bitsPerSample = 16;
            const short channels = 1;
            int samples = (int)((long)sampleRate * ms / 1000);
            int byteCount = samples * 2;

            var stream = new MemoryStream(44 + byteCount);
            var bw = new BinaryWriter(stream);
            // RIFF header
            bw.Write(new[] { 'R', 'I', 'F', 'F' });
            bw.Write(36 + byteCount);
            bw.Write(new[] { 'W', 'A', 'V', 'E' });
            // fmt chunk
            bw.Write(new[] { 'f', 'm', 't', ' ' });
            bw.Write(16);                  // PCM chunk size
            bw.Write((short)1);            // PCM format
            bw.Write(channels);
            bw.Write(sampleRate);
            bw.Write(sampleRate * channels * bitsPerSample / 8); // byte rate
            bw.Write((short)(channels * bitsPerSample / 8));     // block align
            bw.Write(bitsPerSample);
            // data chunk
            bw.Write(new[] { 'd', 'a', 't', 'a' });
            bw.Write(byteCount);

            double twoPiF = 2.0 * Math.PI * hz;
            // Short fade in/out (5 ms) avoids the click at start/end.
            int fade = Math.Min(samples / 10, sampleRate / 200);
            for (int i = 0; i < samples; i++)
            {
                double env = 1.0;
                if (i < fade) env = (double)i / fade;
                else if (i > samples - fade) env = (double)(samples - i) / fade;
                double sample = Math.Sin(twoPiF * i / sampleRate) * env * 0.6;
                bw.Write((short)(sample * short.MaxValue));
            }
            bw.Flush();
            stream.Position = 0;
            return stream;
        }

        // ---- Audio device keep-warm ------------------------------------------
        // Output codecs (USB / Bluetooth especially) power down when idle and take
        // ~1 s to spin back up, which clips the first syllable of speech. Instead of
        // paying that as a pre-roll on every phrase, hold the default device awake
        // with a continuous silent loop so speech and beeps fire instantly.
        // ponytail: held open the whole time audio is enabled. If keeping the device
        // open is ever a problem (battery, an always-on power LED), gate Start/Stop
        // to armed-only via the monitor instead.
        private static SoundPlayer _keepWarm;
        private static readonly object _keepWarmLock = new object();

        /// <summary>Start the silent keep-warm loop on the default device, or start it again.</summary>
        public static void StartKeepWarm()
        {
            lock (_keepWarmLock)
            {
                if (!Enabled) return;
                if (_keepWarm != null)
                {
                    Guard.Try("Audio keep-warm", _keepWarm.PlayLooping, Guard.LogOnly);
                    return;
                }
                // 0.5 s silent buffer, looped seamlessly by the OS (SND_LOOP).
                var stream = BuildWav(0, 500);
                var player = new SoundPlayer(stream);
                // Without this loop, the alerts still play; only their start can be cut. So only the log needs the failure.
                if (Guard.Try("Audio keep-warm", player.PlayLooping, Guard.LogOnly))
                {
                    _keepWarm = player; // holds the stream alive for the life of the loop
                    return;
                }
                player.Dispose(); stream.Dispose();
            }
        }

        /// <summary>Stop the keep-warm loop (lets the device idle again).</summary>
        public static void StopKeepWarm()
        {
            lock (_keepWarmLock)
            {
                if (Enabled) { return; }
                var player = _keepWarm;
                _keepWarm = null;
                if (player == null) { return; }
                var stream = player.Stream;
                // This loop is silent, so only the log needs a failure.
                Guard.Try("Audio keep-warm stop", () => { player.Stop(); player.Dispose(); }, Guard.LogOnly);
                stream.Dispose();
            }
        }

        private static bool _welcomePlayed;

        /// <summary>
        /// Plays the one-time NOMAD startup chime: a ~6 second three-step ascending
        /// tone sequence followed by "Welcome to NOMAD." Safe to call repeatedly —
        /// only fires on the first call per process.
        /// </summary>
        public static void PlayWelcomeOnce()
        {
            lock (_lock)
            {
                if (_welcomePlayed) return;
                _welcomePlayed = true;
            }
            if (!Enabled) return;

            Speak("Welcome to NOMAD.", ignoreRateLimit: true);
        }

        /// <summary>
        /// Speak a message via Windows TTS. Phrases queue and play sequentially on a
        /// single worker thread so callers never speak over each other.
        ///
        /// <paramref name="component"/> is a dedup key: if a phrase from the same
        /// component is still waiting in the queue when a newer one arrives, the
        /// waiting phrase is replaced so we never speak stale info. Pass null for
        /// one-off announcements that should never be replaced.
        ///
        /// <paramref name="ignoreRateLimit"/> skips the identical-phrase rate limit
        /// (SpeechMinIntervalSec); it does NOT bypass the queue.
        ///
        /// <paramref name="critical"/> puts the phrase before all phrases that are not critical.
        /// </summary>
        public static void Speak(string text, string component = null, bool ignoreRateLimit = false, bool critical = false)
        {
            if (string.IsNullOrWhiteSpace(text)) return;
            long revision;
            lock (_queueLock)
            {
                if (!Enabled || !SpeechEnabled) { return; }
                revision = _speechRevision;
            }

            lock (_lock)
            {
                long now = Stopwatch.GetTimestamp();
                if (!ignoreRateLimit
                    && _lastSpoken.TryGetValue(text, out var last)
                    && (now - last) / (double)Stopwatch.Frequency < SpeechMinIntervalSec)
                {
                    return;
                }
                _lastSpoken[text] = now;
            }

            EnqueueSpeech(new SpeechItem { Text = text, Component = component, Revision = revision, Critical = critical });
        }

        /// <summary>Convenience: play the beep pattern and speak a description.</summary>
        public static void PlayAndSpeak(AlertKind kind, string spokenText, string component = null, bool ignoreRateLimit = false)
        {
            Play(kind, ignoreRateLimit);
            Speak(spokenText, component, ignoreRateLimit);
        }

        private static void EnqueueSpeech(SpeechItem item)
        {
            lock (_queueLock)
            {
                if (!Enabled || !SpeechEnabled || item.Revision != _speechRevision ||
                    (item.Component == "altitude" && !AltitudeCalloutsEnabled)) { return; }
                if (!string.IsNullOrEmpty(item.Component))
                {
                    // Drop any still-queued phrases from the same component — the new
                    // one supersedes them, but only a critical one supersedes a critical
                    // one. The currently-playing phrase (already
                    // popped from the queue) is left alone.
                    var node = _speechQueue.First;
                    while (node != null)
                    {
                        var next = node.Next;
                        if (node.Value.Component == item.Component && (item.Critical || !node.Value.Critical))
                            _speechQueue.Remove(node);
                        node = next;
                    }
                }
                Insert(item);
                EnsureSpeechWorker();
            }
            _queueSignal.Set();
        }

        // Call this with _queueLock. A critical phrase goes before each phrase that is not critical.
        private static void Insert(SpeechItem item)
        {
            var next = item.Critical ? _speechQueue.First : null;
            while (next?.Value.Critical == true) { next = next.Next; }
            if (next != null) { _speechQueue.AddBefore(next, item); } else { _speechQueue.AddLast(item); }
        }

        private static void EnsureSpeechWorker()
        {
            if (_speechWorker != null) return;
            _speechWorker = new Thread(SpeechWorkerLoop)
            {
                IsBackground = true,
                Name = "NOMAD-AudioAlerts-Speech",
            };
            _speechWorker.Start();
        }

        private static void SpeechWorkerLoop()
        {
            try
            {
                while (true)
                {
                    SpeechItem item = null;
                    lock (_queueLock)
                    {
                        if (!Enabled || !SpeechEnabled) { return; }
                        if (_speechQueue.Count > 0)
                        {
                            item = _speechQueue.First.Value;
                            _speechQueue.RemoveFirst();
                        }
                    }

                    if (item == null)
                    {
                        _queueSignal.WaitOne();
                        continue;
                    }

                    // After a failure, for example a lost audio device, the next phrase gets a new synthesizer.
                    if (!Guard.Try("Voice alerts", () => SpeakNow(item), Guard.Notify)) { RetireSynth(); TryAgain(item); }
                }
            }
            finally
            {
                RetireSynth();
                lock (_queueLock)
                {
                    _speechWorker = null;
                    if (Enabled && SpeechEnabled && _speechQueue.Count > 0) { EnsureSpeechWorker(); }
                }
            }
        }

        // One more try for a phrase that the audio device did not take. A newer phrase of the same component replaces it.
        private static void TryAgain(SpeechItem item)
        {
            lock (_queueLock)
            {
                bool replaced = item.Component != null && _speechQueue.Any(waiting =>
                    waiting.Component == item.Component && (waiting.Critical || !item.Critical));
                if (item.Failed || replaced || item.Revision != _speechRevision) { return; }
                item.Failed = true;
                Insert(item);
            }
        }

        private static void SpeakNow(SpeechItem item)
        {
            var synth = GetSynth();
            lock (_queueLock)
            {
                if (!Enabled || !SpeechEnabled || item.Revision != _speechRevision ||
                    (item.Component == "altitude" && !AltitudeCalloutsEnabled)) { return; }
            }
            // Synchronous speech already dispatched may finish after mute or shutdown.
            synth.Speak(item.Text);
        }

        // The next phrase does not use this synthesizer, so only the log needs a failure.
        private static void RetireSynth() => Guard.Try("Voice cleanup", () =>
        {
            lock (_ttsLock)
            {
                var retiring = _tts;
                _tts = null;
                retiring?.Dispose();
            }
        }, Guard.LogOnly);

        private static SpeechSynthesizer GetSynth()
        {
            if (_tts != null) return _tts;
            lock (_ttsLock)
            {
                if (_tts != null) return _tts;
                SpeechSynthesizer preparing = null;
                try
                {
                    preparing = new SpeechSynthesizer();
                    preparing.SetOutputToDefaultAudioDevice();
                    preparing.Rate = 1;       // slightly fast — important info in noisy environments
                    preparing.Volume = 100;
                    _tts = preparing;
                    preparing = null;
                }
                finally { preparing?.Dispose(); }
            }
            return _tts;
        }
    }
}
