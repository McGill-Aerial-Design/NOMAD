// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
namespace NOMAD.MissionPlanner
{
    public partial class NOMADPlugin
    {
        private System.Windows.Forms.ToolStripMenuItem _hudVideoMenuItem;

        // The video can start and stop without this menu, so the item gets its text each time the menu opens.
        private void AddHudVideoItem(System.Windows.Forms.ToolStripMenuItem tools)
        {
            var item = new System.Windows.Forms.ToolStripMenuItem("Start HUD Video");
            item.Click += OnHudVideoMenuClicked;
            tools.DropDownItems.Add(item);
            tools.DropDownOpening += (sender, args) => item.Text = _hudVideoStarted ? "Stop HUD Video" : "Start HUD Video";
            _hudVideoMenuItem = item;
        }

        private void OnHudVideoMenuClicked(object sender, System.EventArgs e) => ToggleHudVideo();

        private void ShutdownVideo(bool final = false)
        {
            var shutdown = System.Threading.Interlocked.Exchange(ref _videoShutdown, null);
            var hud = System.Threading.Interlocked.Exchange(ref _hudVideo, null);
            var menu = System.Threading.Interlocked.Exchange(ref _hudVideoMenuItem, null);
            NOMADMainScreen.SetVideoShutdown(new System.Threading.CancellationToken(true));
            NOMADMainScreen.SetVideoInputSelection(null);
            NOMADMainScreen.SetVideoInputUpdate(null);
            Guard.Try("Video shutdown", () => shutdown?.Cancel(), Guard.LogOnly);
            shutdown?.Dispose();
            hud?.Retire();
            if (final) { MediaWorkerHost.Shutdown(); }
            System.Action cleanup = () =>
            {
                Guard.Try("HUD video cleanup", () => hud?.Dispose(), Guard.LogOnly);
                if (menu != null)
                {
                    menu.Click -= OnHudVideoMenuClicked;
                    menu.Dispose();
                }
            };
            var form = Host?.MainForm;
            if (form != null && !form.IsDisposed && form.InvokeRequired)
            {
                try { form.BeginInvoke(cleanup); }
                // The window of Mission Planner closed first. Retire stopped the video above.
                catch (System.InvalidOperationException error)
                { Log.Info("The HUD video display was not released, because the window closed: " + error.Message); }
            }
            else { cleanup(); }
        }
    }
}
