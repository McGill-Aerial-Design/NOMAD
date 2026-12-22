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
            try { shutdown?.Cancel(); }
            catch (System.Exception error) { Log.Error("Video shutdown cancellation failed: " + error); }
            finally
            {
                shutdown?.Dispose();
                hud?.Retire();
                if (final) { MediaWorkerHost.Shutdown(); }
            }
            System.Action cleanup = () =>
            {
                try { hud?.Dispose(); }
                catch (System.Exception error) { Log.Error("HUD video cleanup failed: " + error); }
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
                catch (System.InvalidOperationException) { }
            }
            else { cleanup(); }
        }
    }
}
