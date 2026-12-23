// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    /// <summary>
    /// Captures unmodified arrow keys before the focused Mission Planner control
    /// consumes them. The filter is plugin-owned, so it keeps working when the
    /// floating gimbal window is closed or covered by another view.
    /// </summary>
    internal sealed class GimbalArrowKeyFilter : IMessageFilter, IDisposable
    {
        private const int WM_KEYDOWN = 0x0100;
        private const int WM_SYSKEYDOWN = 0x0104;
        private const float KEY_NUDGE_DEG = 2.0f;

        private static GimbalArrowKeyFilter s_current;

        private readonly NOMADConfig _config;
        private readonly NOMADProfiles _profiles;
        private bool _enabled;
        private bool _disposed;

        public static bool Enabled => s_current?._enabled ?? false;
        public static event Action<bool> EnabledChanged;
        internal Func<bool> CanSave { get; set; }

        public GimbalArrowKeyFilter(NOMADProfiles profiles)
        {
            _profiles = profiles ?? throw new ArgumentNullException(nameof(profiles));
            _config = profiles.Selected.Config;
            _enabled = _config.GimbalArrowKeysEnabled;
            s_current = this;
            Application.AddMessageFilter(this);
            EnabledChanged?.Invoke(_enabled);
        }

        public static void SetEnabled(bool enabled)
        {
            if (s_current == null || s_current._enabled == enabled) return;
            if (s_current.CanSave?.Invoke() == false)
            { throw new InvalidOperationException("Wait for the current profile save to finish, then try again."); }

            s_current._config.GimbalArrowKeysEnabled = enabled;
            s_current._enabled = enabled;
            s_current._profiles.SaveChoice("Arrow keys changed.");
            EnabledChanged?.Invoke(enabled);
        }

        // False during another save of the profiles: try again later.
        internal static bool TrySave(string done)
        {
            var current = s_current;
            if (current == null || current.CanSave?.Invoke() == false) { return false; }
            current._profiles.SaveChoice(done);
            return true;
        }

        public bool PreFilterMessage(ref Message m)
        {
            if (_disposed || !_enabled || !OutputController.IsCurrentProfile(_config) ||
                (m.Msg != WM_KEYDOWN && m.Msg != WM_SYSKEYDOWN))
                return false;
            if (Control.ModifierKeys != Keys.None)
                return false;

            return TryHandleMessage(ref m);
        }

        internal static bool TryHandleMessage(ref Message message)
        {
            return TryHandleKey((Keys)message.WParam.ToInt32(), (message.LParam.ToInt64() & (1L << 30)) != 0);
        }

        // A held key moves the gimbal one time. Its repeats are also handled, or the focused control, for example a payload
        // slider, would take them.
        internal static bool TryHandleKey(Keys key, bool repeat = false)
        {
            float x = 0f, y = 0f;
            switch (key & Keys.KeyCode)
            {
                case Keys.Up:
                    y = 1;
                    break;
                case Keys.Down:
                    y = -1;
                    break;
                case Keys.Left:
                    x = -1;
                    break;
                case Keys.Right:
                    x = 1;
                    break;
                default:
                    return false;
            }

            if (!repeat) { GimbalController.NudgeScreenTarget(x, y, KEY_NUDGE_DEG); }
            return true;
        }

        public void Dispose()
        {
            if (_disposed) return;
            _disposed = true;

            Application.RemoveMessageFilter(this);
            if (ReferenceEquals(s_current, this))
                s_current = null;
        }
    }
}
