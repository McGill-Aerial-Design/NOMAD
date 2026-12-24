// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Windows.Forms;
using System.Windows.Interop;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;
using WpfButton = System.Windows.Controls.Button;

internal static partial class VideoLifetimeTests
{
    private const int KeyDown = 0x100, KeyUp = 0x101, SysKeyDown = 0x104, SysKeyUp = 0x105;

    [DllImport("user32.dll")] private static extern bool SetKeyboardState(byte[] keys);
    [DllImport("user32.dll")] private static extern bool GetKeyboardState(byte[] keys);

    // The confirmations of a payload are clicks on its button. Each way to click gets a held input: at most one click.
    private static void HeldPayloadInputs()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ClientSize = new Size(700, 500) })
        {
            peer.Config.ActuatorDefinitions = new JArray(new JObject
            {
                ["id"] = "box", ["name"] = "Box_1", ["behavior"] = "ServoToggle", ["channel"] = 14, ["safe_pwm"] = 1000,
                ["primary_label"] = "Drop_1", ["secondary_label"] = "Safe_2", ["confirmation_count"] = 2,
                ["confirmation_window_ms"] = 5000,
            });
            PayloadController.ApplyProfile(peer.Config);
            try
            {
                using (var panel = new ActuatorControlPanel(peer.Config) { Dock = DockStyle.Fill })
                using (var native = new Button { Text = "Native", Dock = DockStyle.Bottom })
                {
                    form.Controls.Add(panel); form.Controls.Add(native); form.Show(); peer.Pump(80);
                    var drop = FindPayloadControl<WpfButton>(panel, "box:activate");
                    var safe = FindPayloadControl<WpfButton>(panel, "box:safe");
                    IntPtr window = ((HwndSource)System.Windows.PresentationSource.FromVisual(drop)).Handle;
                    // With its Safe, the hazardous payload waits only for its confirmations.
                    var ready = PayloadController.Current.ActAsync("box", "safe");
                    peer.Until(() => ready.IsCompleted, "first Safe of the payload");
                    Check(ready.Result.Contains("Safe confirmed"), "The payload has no confirmed Safe: " + ready.Result);
                    int clicks = 0;
                    drop.Click += (sender, args) => clicks++; safe.Click += (sender, args) => clicks++;
                    int apart = SystemInformation.DoubleClickTime + 50;
                    var wrong = new List<string>();
                    void Send(IntPtr target, int message, Keys key, bool repeat = false)
                    {
                        bool up = message == KeyUp || message == SysKeyUp;
                        var state = new byte[256]; GetKeyboardState(state);
                        state[(int)key] = (byte)(up ? 0 : 0x80); SetKeyboardState(state);
                        long data = 1 | (repeat ? 1L << 30 : 0) | (up ? 3L << 30 : 0) | (message >= SysKeyDown ? 1L << 29 : 0);
                        PostMessage(target, message, (IntPtr)(int)key, (IntPtr)(int)data);
                        Application.DoEvents();
                    }
                    void Hold(IntPtr target, Keys key, int message = KeyDown)
                    { Send(target, message, key); for (int i = 0; i < 4; i++) { Send(target, message, key, true); } }
                    // WPF takes a posted mouse message only while the real pointer is over the window. So this raises the preview
                    // events of WPF, with the click count of Windows, and a press that no handler refused clicks at its release.
                    int lastDown = Environment.TickCount - 10 * apart, count = 0; bool pressed = false;
                    void MouseButton(bool down, WpfButton button)
                    {
                        var args = new System.Windows.Input.MouseButtonEventArgs(System.Windows.Input.Mouse.PrimaryDevice,
                            Environment.TickCount, System.Windows.Input.MouseButton.Left)
                        { RoutedEvent = down ? System.Windows.Input.Mouse.PreviewMouseDownEvent : System.Windows.Input.Mouse.PreviewMouseUpEvent };
                        if (down)
                        {
                            count = unchecked(args.Timestamp - lastDown) < SystemInformation.DoubleClickTime ? count + 1 : 1;
                            lastDown = args.Timestamp;
                            args.GetType().GetProperty("ClickCount").GetSetMethod(true).Invoke(args, new object[] { count });
                        }
                        button.RaiseEvent(args);
                        if (down) { pressed = !args.Handled; }
                        else if (pressed)
                        { pressed = false; button.RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent)); }
                        Application.DoEvents();
                    }
                    string Status() => ((System.Windows.Controls.TextBlock)typeof(ActuatorControlPanel)
                        .GetField("_status", BindingFlags.Instance | BindingFlags.NonPublic).GetValue(panel)).Text;
                    void Way(string name, WpfButton focus, int expected, int? target, Action act)
                    {
                        PayloadController.ApplyProfile(peer.Config); // Starts the confirmations again.
                        peer.Pump(apart); // The last press of the case before is not part of a double-click.
                        SetKeyboardState(new byte[256]);
                        native.Focus(); Application.DoEvents();
                        if (focus != null)
                        {
                            panel.Controls[0].Focus(); focus.Focus(); Application.DoEvents();
                            Check(focus.IsKeyboardFocused, name + ": the fixture has no keyboard focus");
                        }
                        clicks = 0; int sent = peer.ServoTargets.Length;
                        act(); peer.Pump(60);
                        peer.Until(() => !PayloadController.HasPendingWork, name + ": end of the payload commands");
                        Console.WriteLine("  " + name + ": " + clicks + " clicks, " + (peer.ServoTargets.Length - sent) + " commands");
                        if (clicks != expected) { wrong.Add(name + ": " + clicks + " clicks, not " + expected); }
                        var targets = string.Join(",", peer.ServoTargets.Skip(sent).Select(item => item.Pwm).Distinct());
                        if (targets != (target?.ToString() ?? "")) { wrong.Add(name + ": sent \"" + targets + "\", not \"" + target + "\""); }
                        SetKeyboardState(new byte[256]);
                    }
                    Way("letter key", safe, 0, null, () => { Hold(window, Keys.D1); Send(window, KeyUp, Keys.D1); });
                    Way("letter key in a native control", null, 0, null,
                        () => { Hold(native.Handle, Keys.D1); Send(native.Handle, KeyUp, Keys.D1); });
                    Way("Alt and letter", null, 0, null, () =>
                    {
                        Send(native.Handle, SysKeyDown, Keys.Menu); Hold(native.Handle, Keys.D1, SysKeyDown);
                        Send(native.Handle, SysKeyUp, Keys.D1); Send(native.Handle, KeyUp, Keys.Menu);
                    });
                    Way("held Enter", drop, 1, null, () => { Hold(window, Keys.Enter); Send(window, KeyUp, Keys.Enter); });
                    Way("held Enter, other key up", drop, 1, null, () =>
                    {
                        Send(window, KeyDown, Keys.ShiftKey); Send(window, KeyDown, Keys.Enter);
                        Send(window, KeyUp, Keys.ShiftKey); Send(window, KeyDown, Keys.Enter, true);
                        Send(window, KeyDown, Keys.Enter, true); Send(window, KeyUp, Keys.Enter);
                    });
                    Way("Enter held before the focus", null, 0, null, () =>
                    {
                        Hold(native.Handle, Keys.Enter); panel.Controls[0].Focus(); drop.Focus();
                        Send(window, KeyDown, Keys.Enter, true); Send(window, KeyDown, Keys.Enter, true);
                        Send(window, KeyUp, Keys.Enter);
                    });
                    Way("held Space", drop, 1, null, () => { Hold(window, Keys.Space); Send(window, KeyUp, Keys.Space); });
                    Way("held Space, other key up", drop, 1, null, () =>
                    {
                        Send(window, KeyDown, Keys.ShiftKey); Send(window, KeyDown, Keys.Space);
                        Send(window, KeyUp, Keys.ShiftKey); Send(window, KeyDown, Keys.Space, true);
                        Send(window, KeyDown, Keys.Space, true); Send(window, KeyUp, Keys.Space);
                    });
                    Way("Space held before the focus", null, 0, null, () =>
                    {
                        Hold(native.Handle, Keys.Space); panel.Controls[0].Focus(); drop.Focus();
                        Send(window, KeyDown, Keys.Space, true); Send(window, KeyUp, Keys.Space);
                    });
                    Way("held mouse button", drop, 1, null, () =>
                    { MouseButton(true, drop); peer.Pump(700); MouseButton(false, drop); });
                    void Clicks(WpfButton button, int count, int pause)
                    {
                        peer.Pump(apart); // The click before this one is not part of a double-click.
                        for (int i = 0; i < count; i++) { MouseButton(true, button); MouseButton(false, button); peer.Pump(pause); }
                    }
                    Way("double click", drop, 1, null, () => Clicks(drop, 2, 1));
                    Check(Status().StartsWith("Box_1: The last press did not count"), "The refused click tells nothing: " + Status());
                    Way("triple click", drop, 1, null, () => Clicks(drop, 3, 1));
                    Way("two separate clicks", drop, 2, 2000, () => Clicks(drop, 2, apart));
                    Way("double click as the last confirmation", drop, 2, 2000, () =>
                    { Clicks(drop, 1, apart); MouseButton(true, drop); MouseButton(false, drop); MouseButton(true, drop); MouseButton(false, drop); });
                    Check(!Status().Contains("did not count"), "A refused click hid the result: " + Status());
                    Way("double click on Safe", null, 2, 1000, () => Clicks(safe, 2, 1));
                    var peerOfDrop = new System.Windows.Automation.Peers.ButtonAutomationPeer(drop);
                    var invoke = (System.Windows.Automation.Provider.IInvokeProvider)peerOfDrop.GetPattern(
                        System.Windows.Automation.Peers.PatternInterface.Invoke);
                    Way("UI Automation", null, 1, null, () => invoke.Invoke());
                    // Touch and UI Automation give no click count, so the controller measures the time.
                    long now = System.Diagnostics.Stopwatch.GetTimestamp(); PayloadController.Clock = () => now;
                    Way("two fast UI Automation clicks", null, 2, null, () => { invoke.Invoke(); peer.Pump(1); invoke.Invoke(); });
                    PayloadController.Clock = System.Diagnostics.Stopwatch.GetTimestamp;
                    void Press() { Send(window, KeyDown, Keys.Enter); Send(window, KeyUp, Keys.Enter); }
                    Way("two fast Enter presses", drop, 1, null, () => { Press(); Press(); });
                    // A worn key or button bounces at its release, after a long press.
                    Way("Enter bounce after a long press", drop, 1, null, () =>
                    { Send(window, KeyDown, Keys.Enter); peer.Pump(apart); Send(window, KeyUp, Keys.Enter); Press(); });
                    Way("mouse bounce after a long press", drop, 1, null, () =>
                    { peer.Pump(apart); MouseButton(true, drop); peer.Pump(apart); MouseButton(false, drop); MouseButton(true, drop); MouseButton(false, drop); });
                    Way("two separate Enter presses", drop, 2, 2000, () => { Press(); peer.Pump(apart); Press(); });
                    Way("held Enter on Safe", safe, 1, 1000, () => { Hold(window, Keys.Enter); Send(window, KeyUp, Keys.Enter); });
                    // The key comes up in a different window, so WPF does not see it and calls the next press a repeat.
                    void Elsewhere(WpfButton button)
                    {
                        Send(window, KeyDown, Keys.Enter); native.Focus(); Application.DoEvents();
                        Send(native.Handle, KeyUp, Keys.Enter);
                        panel.Controls[0].Focus(); button.Focus(); Application.DoEvents();
                    }
                    Way("Safe after a key-up elsewhere", safe, 2, 1000, () => { Elsewhere(safe); Press(); });
                    Way("Drop after a key-up elsewhere", drop, 2, 2000, () =>
                    { Elsewhere(drop); peer.Pump(apart); Press(); if (clicks < 2) { peer.Pump(apart); Press(); } });
                    Console.WriteLine("  name: " + peerOfDrop.GetName());
                    Check(wrong.Count == 0, string.Join("; ", wrong));
                }
            }
            finally { PayloadController.Shutdown(); }
        }
    }
}
