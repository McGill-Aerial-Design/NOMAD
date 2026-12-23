// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Threading;
using System.Windows.Forms;
using System.Windows.Forms.Integration;
using System.Windows.Media.Imaging;
using NOMAD.MissionPlanner;
using Wpf = System.Windows.Controls;

internal static partial class TeamTests
{
    private const BindingFlags Hidden = BindingFlags.Instance | BindingFlags.NonPublic;

    private static T Field<T>(object owner, string name) => (T)owner.GetType().GetField(name, Hidden).GetValue(owner);

    private static void Until(Func<bool> done, string message)
    {
        var clock = Stopwatch.StartNew();
        while (!done() && clock.ElapsedMilliseconds < 60000) { Application.DoEvents(); Thread.Sleep(10); }
        Check(done(), message);
    }

    private static void Click(Wpf.Primitives.ButtonBase button) =>
        button.RaiseEvent(new System.Windows.RoutedEventArgs(Wpf.Primitives.ButtonBase.ClickEvent));

    private static void Capture(Form form, string name)
    {
        var root = (System.Windows.FrameworkElement)form.Controls.OfType<ElementHost>().Single().Child;
        root.UpdateLayout();
        var image = new RenderTargetBitmap((int)root.ActualWidth + 24, (int)root.ActualHeight + 24, 96, 96, System.Windows.Media.PixelFormats.Pbgra32);
        var background = new System.Windows.Media.DrawingVisual();
        using (var context = background.RenderOpen())
        { context.DrawRectangle(NOMAD.MissionPlanner.WpfTheme.Background, null, new System.Windows.Rect(0, 0, image.Width, image.Height)); }
        image.Render(background); image.Render(root);
        var encoder = new PngBitmapEncoder(); encoder.Frames.Add(BitmapFrame.Create(image));
        using (var file = File.Create(Path.Combine(_work, name + ".png"))) { encoder.Save(file); }
    }

    private static void ShowHidden(Form form)
    {
        form.StartPosition = FormStartPosition.Manual; form.Location = new Point(-3000, -3000); form.ShowInTaskbar = false;
        form.Show();
    }

    // An operator sees the team version, saves a change, and must confirm before replacing newer work.
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void AircraftWindow()
    {
        string remote = NewRemote();
        var other = Computer(remote, "pilot"); var mine = Computer(remote, "window");
        var none = CancellationToken.None;
        Wait(TeamProfiles.SaveAsync(other, Aircraft(), null, "First setup", null, none));
        var changed = Aircraft(); changed.VideoInputs[0].LatencyMs = 250;
        var second = Aircraft("Second"); Wait(TeamProfiles.SaveAsync(other, second, null, "First setup", null, none));
        second.VideoInputs[0].LatencyMs = 300;
        var local = new NOMADProfiles(second); local.Add(changed);
        var settings = new TeamSettings();
        using (var form = new TeamAircraftForm(local, settings, mine, "RC5_OPTION,153\n", "system 1"))
        {
            var status = Field<Wpf.TextBlock>(form, "_status"); var save = Field<Wpf.Button>(form, "_save");
            var replace = Field<Wpf.CheckBox>(form, "_replace"); var reason = Field<Wpf.TextBox>(form, "_reason");
            Check(!save.IsEnabled && !Field<Wpf.Button>(form, "_load").IsEnabled, "A button worked before the team repository was read");
            ShowHidden(form);
            Until(() => Field<Wpf.Button>(form, "_load").IsEnabled, "The window did not read the team repository: " + status.Text);
            string differences = Field<Wpf.TextBox>(form, "_differences").Text;
            Check(differences.Contains("LatencyMs: 100 → 250") && !differences.Contains("w0rd"), "The window shows wrong differences: " + differences);
            Check(!save.IsEnabled && replace.Visibility == System.Windows.Visibility.Visible &&
                Field<Wpf.TextBlock>(form, "_saved").Text.Contains("does not have the newest"), "The window did not stop a save over newer team work");
            Capture(form, "aircraft-newer");
            replace.IsChecked = true; Click(replace);
            Check(save.IsEnabled, "The operator could not confirm the replacement");
            var aircraft = Field<Wpf.ComboBox>(form, "_aircraft");
            var withParameters = Field<Wpf.CheckBox>(form, "_withParameters"); withParameters.IsChecked = true;
            aircraft.SelectedItem = "Second";
            Check(!save.IsEnabled && replace.IsChecked == false && withParameters.IsChecked == false,
                "The confirmation or the parameters for one aircraft were used for another aircraft");
            aircraft.SelectedItem = "MegaQuad V1"; replace.IsChecked = true; Click(replace);
            Click(save);
            Until(() => save.IsEnabled && status.Text != "Saving…", "The save did not end");
            Check(status.Text.Contains("reason"), "A save without a reason was accepted: " + status.Text);
            reason.Text = "More latency"; withParameters.IsChecked = true;
            form.BeforeSave = config => throw new InvalidOperationException("Disarm first");
            Click(save); Until(() => status.Text == "Disarm first", "The save was not refused");
            Check(save.IsEnabled && reason.Text == "More latency", "A save that was refused lost the text of the operator");
            form.BeforeSave = config => { };
            Click(save); Click(replace);
            Check(!save.IsEnabled && !Field<Wpf.Button>(form, "_load").IsEnabled, "A button worked during the save");
            Until(() => status.Text != "Saving…" && save.IsEnabled, "The save did not end");
            Check(status.Text.StartsWith("Saved") && replace.Visibility == System.Windows.Visibility.Collapsed &&
                Field<Wpf.TextBox>(form, "_differences").Text.Contains("the same"), "The saved state is wrong: " + status.Text);
            Capture(form, "aircraft-saved");
            var team = Wait(TeamProfiles.ListAsync(other, none)).Single(item => item.AircraftName == "MegaQuad V1");
            Check(team.Reason == "More latency" && team.Parameters == "RC5_OPTION,153\n" && settings.SyncedVersion("MegaQuad V1") == team.Version,
                "The team did not get the save");
            Check(withParameters.IsChecked == false, "The next save would also send the parameters");
            // Another person saves while this window is open.
            changed = Aircraft(); changed.VideoInputs[0].LatencyMs = 400;
            Wait(TeamProfiles.SaveAsync(other, changed, team.Version, "Their change", null, none));
            reason.Text = "My change"; Click(save);
            Until(() => status.Text.Contains("team version changed"), "A save replaced the work of another person: " + status.Text);
            Check(!save.IsEnabled && replace.Visibility == System.Windows.Visibility.Visible && reason.Text == "My change" &&
                Field<Wpf.TextBox>(form, "_differences").Text.Contains("LatencyMs: 400 → 250"), "The window did not show the new team version");
            changed.VideoInputs[0].LatencyMs = 250;
            Wait(TeamProfiles.SaveAsync(other, changed, Wait(TeamProfiles.ListAsync(other, none)).Single(item => item.AircraftName == "MegaQuad V1").Version, "Back", null, none));
            settings.SetSynced("MegaQuad V1", Wait(TeamProfiles.ListAsync(other, none)).Single(item => item.AircraftName == "MegaQuad V1").Version);
            form.Close();
        }
        // The operator loads one aircraft. A damaged one is explained and cannot be loaded.
        Wait(other.PublishAsync("Damage", root =>
        {
            Directory.CreateDirectory(Path.Combine(root, "aircraft", "Broken"));
            File.WriteAllText(Path.Combine(root, "aircraft", "Broken", TeamProfiles.ProfileFile), "{");
            return new[] { "aircraft/Broken/" + TeamProfiles.ProfileFile };
        }, none));
        using (var form = new TeamAircraftForm(new NOMADProfiles(Aircraft("Other")), settings, mine, null, ""))
        {
            var load = Field<Wpf.Button>(form, "_load"); var aircraft = Field<Wpf.ComboBox>(form, "_aircraft");
            ShowHidden(form);
            Until(() => aircraft.Items.Count == 4, "The window did not list each aircraft");
            aircraft.SelectedItem = "Broken";
            Check(!load.IsEnabled && Field<Wpf.TextBlock>(form, "_saved").Text.Contains("cannot be read"), "A damaged aircraft was not explained");
            Capture(form, "aircraft-damaged");
            aircraft.SelectedItem = "MegaQuad V1"; Click(load);
            Check(form.DialogResult == DialogResult.OK && form.Loaded.AircraftName == "MegaQuad V1" && form.Loaded.VideoInputs[0].LatencyMs == 250 &&
                form.LoadedVersion == settings.SyncedVersion("MegaQuad V1") && form.Notes.Count == 3, "The load is wrong: " + string.Join("|", form.Notes));
            form.Close();
        }
        using (var form = new TeamAircraftForm(new NOMADProfiles(Aircraft("Other")), settings,
            new TeamRepository("https://no-such-host.invalid/a/b", Path.Combine(_work, "offline"), false, false, null), null, ""))
        {
            ShowHidden(form);
            var status = Field<Wpf.TextBlock>(form, "_status");
            Until(() => status.Text.Contains("cannot be reached"), "No internet was not explained: " + status.Text);
            Check(!Field<Wpf.Button>(form, "_save").IsEnabled && !Field<Wpf.Button>(form, "_load").IsEnabled &&
                !Field<Wpf.CheckBox>(form, "_withParameters").IsEnabled, "An unread team repository allowed an action");
            form.Close();
        }
    }

    // A loaded aircraft is a draft in the settings window. The other aircraft and the active set do not change.
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void LoadIntoSettings()
    {
        var active = new NOMADProfiles(Aircraft("Mine")); string id = active.Selected.Id;
        using (var form = new NOMADSettingsForm(active))
        {
            typeof(NOMADSettingsForm).GetField("_team", Hidden).SetValue(form, TeamSettings.Load());
            form.LoadTeamAircraft(Aircraft("MegaQuad V1"), "one");
            Check(form.Profiles.Aircraft.Count == 2 && form.Config.AircraftName == "MegaQuad V1", "A new team aircraft was not added");
            var next = Aircraft("Mine"); next.VideoInputs[0].LatencyMs = 300;
            form.LoadTeamAircraft(next, "two");
            Check(form.Profiles.Aircraft.Count == 2 && form.Profiles.SelectedId == id && form.Config.VideoInputs[0].LatencyMs == 300,
                "A team aircraft with the same name did not replace its draft");
            Check(active.Aircraft.Count == 1 && active.Selected.Config.VideoInputs[0].LatencyMs == 100, "A draft changed the active aircraft");
            Check(TeamSettings.Load().SyncedVersion("Mine") == null, "A draft was stored as the version of this computer");
            // The operator saves to the team, then cancels the settings.
            var disk = NOMADProfiles.Load(); disk.Selected.Config.AircraftName = "On disk"; disk.Save();
            NOMADSettingsForm.RefuseOtherValues(disk.Selected.Config);
            var changed = disk.Selected.Config.Clone(); changed.JoystickGimbalMaxRateDegSec += 1;
            string refused = null;
            try { NOMADSettingsForm.RefuseOtherValues(changed); } catch (InvalidOperationException error) { refused = error.Message; }
            Check(refused != null && refused.Contains("On disk"), "Old or draft values can go to the team");
            form.LoadTeamAircraft(disk.Selected.Config, "three");
            form.StoreSentVersions(new[] { disk.Selected.Config, next });
            Check(TeamSettings.Load().SyncedVersion("On disk") == "three" && TeamSettings.Load().SyncedVersion("Mine") == null,
                "The version of a sent aircraft was lost, or a draft was stored");
            var edited = TeamSettings.Load(); edited.FlightLogRepository = "https://github.com/team/flights"; edited.Save();
            form.UseRepositories(edited);
            form.SaveTeamVersions();
            Check(TeamSettings.Load().FlightLogRepository == "https://github.com/team/flights", "Save restored an old flight log address");
            Check(TeamSettings.Load().SyncedVersion("Mine") == "two", "The loaded version was not stored after Save");
        }
        using (var form = new TeamRepositoriesForm(new TeamSettings()))
        {
            ShowHidden(form);
            Capture(form, "repository");
            Field<Wpf.TextBox>(form, "_configuration").Text = "http://example.invalid/x";
            var save = Descendants(form.Controls.OfType<ElementHost>().Single().Child).OfType<Wpf.Button>().Single(button => (string)button.Content == "Save");
            Click(save);
            Check(form.DialogResult != DialogResult.OK && Field<Wpf.TextBlock>(form, "_status").Text.Contains("Enter an address"), "A wrong address was accepted");
            form.Close();
        }
    }

    private static IEnumerable<System.Windows.DependencyObject> Descendants(System.Windows.DependencyObject root)
    {
        yield return root;
        for (int i = 0; i < System.Windows.Media.VisualTreeHelper.GetChildrenCount(root); i++)
        { foreach (var child in Descendants(System.Windows.Media.VisualTreeHelper.GetChild(root, i))) { yield return child; } }
    }
}
