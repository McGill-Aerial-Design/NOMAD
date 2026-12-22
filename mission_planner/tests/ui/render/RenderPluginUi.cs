// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;
using System.Windows.Forms;
using System.Windows.Forms.Integration;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using MissionPlanner.Utilities;
using Newtonsoft.Json;
using NOMAD.MissionPlanner;
using Brushes = System.Drawing.Brushes;
using Color = System.Drawing.Color;

// Renders every NOMAD screen in every reachable state for review. It observes: findings never fail the run.
// It fails when a UI class is neither rendered nor excluded, when an image is blank, or when it takes the focus.
internal static class RenderPluginUi
{
    private const string Approximation = "150 % is an approximation. Mission Planner declares dpiAware=false, so Windows gives " +
        "it a smaller logical window and stretches the pixels. The harness does the same: it lays out at the listed size " +
        "divided by 1.5 and stretches the image. The filter can differ from Windows. True per-monitor DPI is not emulated.";
    private static readonly Size[] PageSizes = { new Size(1180, 760), new Size(1366, 768), new Size(1920, 1080) };
    private static readonly List<Shot> Shots = new List<Shot>();
    private static readonly HashSet<string> Pages = new HashSet<string>();
    private static string _output, _only = "";

    private sealed class Shot
    {
        public string page, state, size, file;
        public int scale, dpi, scroll;
        public List<Finding> findings;
    }

    [DllImport("user32.dll")] private static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] private static extern uint GetWindowThreadProcessId(IntPtr window, out uint process);

    [STAThread]
    private static int Main(string[] args)
    {
        AppDomain.CurrentDomain.AssemblyResolve += (sender, request) =>
        {
            string name = new AssemblyName(request.Name).Name;
            string path = Path.Combine(args[0], name == "MissionPlanner" ? name + ".exe" : name + ".dll");
            return File.Exists(path) ? Assembly.LoadFrom(path) : null;
        };
        new Thread(() =>
        {
            Thread.Sleep(TimeSpan.FromMinutes(15));
            Console.Error.WriteLine("UI render exceeded 15 minutes after " + Shots.Count + " images.");
            Environment.Exit(1);
        }) { IsBackground = true }.Start();
        // An exception in a timer must end the run, not open a dialog that waits for the 15 minutes.
        Application.SetUnhandledExceptionMode(UnhandledExceptionMode.ThrowException);
        try { Run(args[1], args[2], args.Length > 3 ? args[3] : ""); return 0; }
        catch (Exception error) { Console.Error.WriteLine(error); return 1; }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Run(string output, string repository, string only)
    {
        _output = output; _only = only;
        string settings = Path.Combine(Path.GetTempPath(), "nomad-ui-render-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(settings);
        try
        {
            Settings.CustomUserDataDirectory = settings;
            Settings.AppConfigName = "NOMAD-UI-Render";
            Settings.FileName = Path.Combine(settings, "host.xml");
            // Off-screen images need no GPU; a busy desktop GPU can block a 3D capture without end.
            RenderOptions.ProcessRenderMode = System.Windows.Interop.RenderMode.SoftwareOnly;
            // WinForms would remove the context after each event pump, and later awaits would leave this thread.
            WindowsFormsSynchronizationContext.AutoInstall = false;
            SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
            UiFindings.ProveDetectors();
            ProveGates();
            UiFindings.Seen.Clear();
            UiStates.RenderAll(repository);
            Check(Shots.Count > 0, "No page matches '" + only + "'. The pages are: " + string.Join(", ", Pages) + ".");
            Check(MediaWorkerHost.WorkerEpoch == 0, "The harness started the media worker process.");
            var excluded = UiStates.Excluded;
            string[] problems = only == "" ? CoverageProblems(UiClasses(), UiFindings.Seen, excluded) : new string[0];
            var sheets = Shots.GroupBy(shot => shot.page).SelectMany(group => Sheets(group.Key, group.ToList())).ToList();
            WriteIndex(excluded, sheets);
            Check(problems.Length == 0, "UI coverage: " + string.Join(" ", problems));
            Console.WriteLine($"PASS: {Shots.Count} images, {Shots.Select(shot => shot.page).Distinct().Count()} pages, " +
                $"{Shots.Sum(shot => shot.findings.Count)} findings in {_output}");
        }
        finally
        {
            try { Directory.Delete(settings, true); }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            { Console.Error.WriteLine("Temporary folder left behind: " + settings + ". " + error.Message); }
        }
    }

    // Every class that can put NOMAD pixels on the screen: windows, controls, views and custom WPF elements.
    private static Type[] UiClasses() => typeof(NOMADConfig).Assembly.GetTypes().Where(type => type.IsClass &&
        (typeof(Control).IsAssignableFrom(type) || typeof(System.Windows.FrameworkElement).IsAssignableFrom(type) ||
        typeof(ToolStripItem).IsAssignableFrom(type) || typeof(IUpdatableView).IsAssignableFrom(type))).ToArray();

    private static string[] CoverageProblems(Type[] classes, ICollection<Type> seen, IDictionary<string, string> excluded) =>
        classes.Where(type => !seen.Contains(type) && !excluded.ContainsKey(type.Name))
            .Select(type => type.FullName + " is not rendered and has no exclusion reason.")
            .Concat(excluded.Where(item => !classes.Any(type => type.Name == item.Key && !seen.Contains(type)))
                .Select(item => "The exclusion of " + item.Key + " is stale: the class is rendered or gone.")).ToArray();

    // One count for each defect of one element, whatever the number of states, sizes, scales and pages that show it.
    private static Dictionary<string, int> DistinctByType(IEnumerable<Finding> findings) =>
        findings.Select(finding => new { finding.type, finding.path }).Distinct()
            .GroupBy(item => item.type).ToDictionary(group => group.Key, group => group.Count());

    private static void ProveGates()
    {
        var classes = new[] { typeof(Button), typeof(Label) };
        var none = new Dictionary<string, string>();
        var label = new Dictionary<string, string> { ["Label"] = "reason" };
        Check(CoverageProblems(classes, new[] { typeof(Button) }, none).Length == 1, "The coverage gate missed an unrendered class.");
        Check(CoverageProblems(classes, new[] { typeof(Button) }, label).Length == 0, "The coverage gate refused an exclusion.");
        Check(CoverageProblems(classes, classes, label).Length == 1, "The coverage gate kept a stale exclusion.");
        using (var blank = new Bitmap(300, 200))
        using (var drawn = new Bitmap(300, 200))
        {
            using (var graphics = Graphics.FromImage(blank)) { graphics.Clear(Color.Black); }
            using (var graphics = Graphics.FromImage(drawn))
            { graphics.DrawString("A drawn page", SystemFonts.DefaultFont, Brushes.Gray, 10, 10); }
            Check(IsBlank(blank) && !IsBlank(drawn), "The blank image check failed its fixtures.");
        }
        List<Finding> Inspect(System.Windows.UIElement content)
        {
            content.Measure(new System.Windows.Size(200, 200));
            content.Arrange(new System.Windows.Rect(0, 0, 200, 200));
            return UiFindings.Inspect(content, new System.Windows.Size(200, 200), Colors.Black, Point.Empty, "fixture");
        }
        var slider = new System.Windows.Controls.Slider { Visibility = System.Windows.Visibility.Collapsed };
        var panel = new System.Windows.Controls.StackPanel { Children = { slider } };
        UiFindings.Seen.Clear();
        Inspect(panel);
        Check(CoverageProblems(new[] { typeof(System.Windows.Controls.Slider) }, UiFindings.Seen, none).Length == 1,
            "The coverage gate accepted a control that is always collapsed.");
        slider.Visibility = System.Windows.Visibility.Visible;
        Inspect(panel);
        Check(CoverageProblems(new[] { typeof(System.Windows.Controls.Slider) }, UiFindings.Seen, none).Length == 0,
            "The coverage gate missed a visible control.");
        var boxes = new System.Windows.Controls.StackPanel
        { Children = { new System.Windows.Controls.CheckBox(), new System.Windows.Controls.CheckBox() } };
        int unnamed = DistinctByType(Inspect(boxes).Concat(Inspect(boxes)))["no-automation-name"];
        Check(unnamed == 2, "Two unnamed check boxes, each seen twice, counted as " + unnamed + " defects.");
        using (var timer = new System.Windows.Forms.Timer { Interval = 1 })
        {
            timer.Tick += (sender, args) => { timer.Stop(); throw new TimeoutException(); };
            timer.Start();
            bool ended = false;
            try { Pump(2000); } catch (TimeoutException) { ended = true; }
            Check(ended, "An exception in a timer did not end the run.");
        }
    }

    private static bool Selected(string page)
    {
        Pages.Add(page);
        return page.IndexOf(_only, StringComparison.OrdinalIgnoreCase) >= 0;
    }

    internal static void Page(string page, string state, Func<Control> build, Action<Control> settle = null) =>
        Shoot(page, state, build, settle, PageSizes, false);

    internal static void Dialog(string page, string state, Func<Control> build, Action<Control> settle = null, params Size[] sizes) =>
        Shoot(page, state, build, settle, sizes, true);

    // At 150 % a dialog grows on the screen; a page keeps the window size and loses room for its layout.
    private static void Shoot(string page, string state, Func<Control> build, Action<Control> settle, Size[] sizes, bool grows)
    {
        if (!Selected(page)) { return; }
        Console.WriteLine(page + " / " + state);
        IntPtr foreground = GetForegroundWindow();
        using (var control = build())
        using (var host = new InactiveForm { ClientSize = new Size(200, 200) })
        {
            if (sizes.Length == 0) { sizes = new[] { control is Form form ? form.ClientSize : control.Size }; }
            if (control is Form dialog) { dialog.TopLevel = false; dialog.FormBorderStyle = FormBorderStyle.None; }
            control.Dock = DockStyle.None;
            control.Bounds = new Rectangle(Point.Empty, sizes[0]);
            host.Controls.Add(control);
            host.Show(); control.Show();
            Pump(150);
            foreach (int scale in new[] { 100, 150 })
            {
                foreach (var size in sizes)
                {
                    var room = grows ? size : new Size(size.Width * 100 / scale, size.Height * 100 / scale);
                    var shown = grows ? new Size(size.Width * scale / 100, size.Height * scale / 100) : size;
                    control.Bounds = new Rectangle(Point.Empty, room);
                    Pump(60);
                    settle?.Invoke(control);
                    Pump(60);
                    Check(control.Size == room, page + " refused the size " + room + " and took " + control.Size + ".");
                    Save(page, state, scale, 0, shown, NOMAD.Testing.ControlRender.Capture(control), UiFindings.Inspect(control));
                    if (scale == 100 && size == sizes[0]) { SaveScrolled(page, state, control); }
                }
            }
            control.Hide();
        }
        IntPtr after = GetForegroundWindow();
        GetWindowThreadProcessId(after, out uint owner);
        Check(after == foreground || owner != (uint)Process.GetCurrentProcess().Id, page + " took the foreground focus.");
    }

    // The rest of a page that scrolls, one screen at a time. The first image already lists the findings of the whole page.
    private static void SaveScrolled(string page, string state, Control control)
    {
        var viewer = Hosts(control).SelectMany(host => UiFindings.Descendants(host.Child))
            .OfType<System.Windows.Controls.ScrollViewer>()
            .Where(item => item.IsVisible && item.ScrollableHeight > 8 && item.ActualHeight > 150 && item.TemplatedParent == null)
            .OrderByDescending(item => item.ActualHeight).FirstOrDefault();
        if (viewer == null) { return; }
        for (int part = 1; part <= 6 && viewer.VerticalOffset < viewer.ScrollableHeight - 1; part++)
        {
            viewer.ScrollToVerticalOffset(viewer.VerticalOffset + viewer.ViewportHeight - 30);
            Pump(40);
            Save(page, state, 100, part, control.Size, NOMAD.Testing.ControlRender.Capture(control), new List<Finding>());
        }
        if (viewer.VerticalOffset < viewer.ScrollableHeight - 1)
        { Console.WriteLine("  The images do not show the end of this page. index.json has the findings of the full page."); }
        viewer.ScrollToTop();
        Pump(40);
    }

    // A popup is its own window on the desktop: render its content without opening it.
    internal static void Popup(string page, string state, System.Windows.FrameworkElement content)
    {
        if (!Selected(page)) { return; }
        // The second pass draws the text that data binding fills after the first layout.
        for (int pass = 0; pass < 2; pass++)
        {
            content.Measure(new System.Windows.Size(double.PositiveInfinity, double.PositiveInfinity));
            content.Arrange(new System.Windows.Rect(content.DesiredSize));
            content.UpdateLayout();
            Pump(60);
        }
        var size = new Size((int)Math.Ceiling(content.DesiredSize.Width), (int)Math.Ceiling(content.DesiredSize.Height));
        var target = new RenderTargetBitmap(size.Width, size.Height, 96, 96, PixelFormats.Pbgra32);
        target.Render(content);
        var back = NOMADTheme.BG_DARK;
        foreach (int scale in new[] { 100, 150 })
        {
            var encoder = new PngBitmapEncoder();
            encoder.Frames.Add(BitmapFrame.Create(target));
            var image = new Bitmap(size.Width, size.Height);
            using (var stream = new MemoryStream())
            using (var graphics = Graphics.FromImage(image))
            {
                encoder.Save(stream);
                graphics.Clear(back);
                using (var layer = new Bitmap(stream)) { graphics.DrawImageUnscaled(layer, 0, 0); }
            }
            Save(page, state, scale, 0, new Size(size.Width * scale / 100, size.Height * scale / 100), image,
                UiFindings.Inspect(content, new System.Windows.Size(size.Width, size.Height),
                    System.Windows.Media.Color.FromRgb(back.R, back.G, back.B), Point.Empty, page));
        }
    }

    private static void Save(string page, string state, int scale, int scroll, Size shown, Bitmap drawn,
        List<Finding> findings)
    {
        // The images of the last run stay until this run has its first one.
        if (Shots.Count == 0) { foreach (string old in Directory.GetFiles(_output)) { File.Delete(old); } }
        foreach (var finding in findings) { finding.bounds = finding.bounds.Select(value => value * scale / 100).ToArray(); }
        using (drawn)
        using (var image = new Bitmap(drawn, shown))
        {
            string size = image.Width + "x" + image.Height;
            string file = $"{page}--{state}--{size}--{scale}{(scroll == 0 ? "" : "--scroll" + scroll)}.png";
            image.Save(Path.Combine(_output, file));
            Check(!IsBlank(image), file + " is blank: the harness did not draw the control.");
            Check(Shots.All(shot => shot.file != file), file + " was rendered twice.");
            Shots.Add(new Shot { page = page, state = state, size = size, scale = scale, dpi = 96 * scale / 100, scroll = scroll,
                file = file, findings = findings });
        }
    }

    private static bool IsBlank(Bitmap image)
    {
        var colours = new Dictionary<int, int>();
        int samples = 0;
        for (int y = 0; y < image.Height; y += 2)
        {
            for (int x = 0; x < image.Width; x += 2)
            {
                int colour = image.GetPixel(x, y).ToArgb();
                colours[colour] = colours.TryGetValue(colour, out int count) ? count + 1 : 1;
                samples++;
            }
        }
        return colours.Count < 6 || samples - colours.Values.Max() < samples / 1000;
    }

    // Twelve labelled thumbnails a sheet, so each stays large enough to judge.
    private static IEnumerable<string> Sheets(string page, List<Shot> shots)
    {
        const int Columns = 3, Rows = 4, CellWidth = 620, CellHeight = 420, Caption = 24;
        for (int start = 0; start < shots.Count; start += Columns * Rows)
        {
            var part = shots.Skip(start).Take(Columns * Rows).ToList();
            string file = $"sheet-{page}-{start / (Columns * Rows) + 1}.png";
            using (var sheet = new Bitmap(Columns * CellWidth, (part.Count + Columns - 1) / Columns * CellHeight))
            using (var graphics = Graphics.FromImage(sheet))
            {
                graphics.Clear(Color.FromArgb(70, 80, 95));
                graphics.InterpolationMode = System.Drawing.Drawing2D.InterpolationMode.HighQualityBicubic;
                for (int index = 0; index < part.Count; index++)
                {
                    int left = index % Columns * CellWidth, top = index / Columns * CellHeight;
                    graphics.DrawString(part[index].file.Replace(".png", ""), SystemFonts.CaptionFont, Brushes.White, left + 4, top + 4);
                    using (var image = new Bitmap(Path.Combine(_output, part[index].file)))
                    {
                        float fit = Math.Min(1, Math.Min((CellWidth - 8f) / image.Width, (CellHeight - Caption - 8f) / image.Height));
                        graphics.DrawImage(image, left + 4, top + Caption, image.Width * fit, image.Height * fit);
                    }
                }
                sheet.Save(Path.Combine(_output, file));
            }
            yield return file;
        }
    }

    private static void WriteIndex(IDictionary<string, string> excluded, List<string> sheets)
    {
        var all = Shots.SelectMany(shot => shot.findings.Select(finding => new { shot.page, finding.type })).ToList();
        var index = new
        {
            scale_note = Approximation,
            findings_note = "Bounds are x, y, width, height in image pixels. A scrolled image has no findings: the first image " +
                "lists those of the whole page. by_type counts a defect in each image. distinct_by_type counts it one time " +
                "for each path: the place of the element in its window. Text drawn on video, on the joystick pad and in " +
                "the 3D map is not measured.",
            totals = new
            {
                images = Shots.Count, pages = Shots.Select(shot => shot.page).Distinct().Count(),
                page_states = Shots.Select(shot => shot.page + shot.state).Distinct().Count(),
                by_type = all.GroupBy(item => item.type).ToDictionary(group => group.Key, group => group.Count()),
                distinct_by_type = DistinctByType(Shots.SelectMany(shot => shot.findings)),
                by_page = all.GroupBy(item => item.page).ToDictionary(group => group.Key,
                    group => group.GroupBy(item => item.type).ToDictionary(kind => kind.Key, kind => kind.Count())),
            },
            excluded, unavailable = UiStates.Unavailable, sheets, images = Shots,
        };
        File.WriteAllText(Path.Combine(_output, "index.json"), JsonConvert.SerializeObject(index, Formatting.Indented));
    }

    internal static IEnumerable<ElementHost> Hosts(Control root) => (root is ElementHost host && host.Child != null
        ? new[] { host } : new ElementHost[0]).Concat(root.Controls.Cast<Control>().SelectMany(Hosts));

    internal static void Pump(int milliseconds, Func<bool> done = null)
    {
        for (var clock = Stopwatch.StartNew(); clock.ElapsedMilliseconds < milliseconds && done?.Invoke() != true; Thread.Sleep(2))
        { Application.DoEvents(); }
    }

    internal static void Check(bool condition, string message)
    { if (!condition) { throw new InvalidOperationException(message); } }

    // Off screen, no taskbar button and never activated: the operator keeps the focus.
    internal sealed class InactiveForm : Form
    {
        internal InactiveForm()
        { StartPosition = FormStartPosition.Manual; Location = new Point(-20000, -20000); ShowInTaskbar = false; }
        protected override bool ShowWithoutActivation => true;
        protected override CreateParams CreateParams
        { get { var value = base.CreateParams; value.ExStyle |= 0x08000000; return value; } }
    }
}
