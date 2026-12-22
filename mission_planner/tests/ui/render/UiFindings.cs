// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows;
using System.Windows.Automation.Peers;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Forms.Integration;
using System.Windows.Media;
using System.Windows.Shapes;
using NOMAD.MissionPlanner;
using Forms = System.Windows.Forms;

internal sealed class Finding
{
    // clipped-text, truncated-text, outside-parent, low-contrast, small-target, no-automation-name
    public string type, element, detail;
    // The place in the control tree. Pages that show the same part of a window, such as the sidebar, share its paths.
    public string path;
    public int[] bounds;
}

// Reads one rendered control tree and lists its visible defects. It judges layout data, not pixels: text that a
// control draws itself (video overlays, the joystick pad, the 3D map) is not measured.
internal static class UiFindings
{
    private const double MinimumContrast = 4.5, MinimumTarget = 24;

    // Every UI class met during the run: the coverage gate compares it with the classes in the plugin.
    internal static readonly HashSet<Type> Seen = new HashSet<Type>();

    internal static List<Finding> Inspect(Forms.Control root)
    {
        var found = new List<Finding>();
        InspectForms(root, root, root.GetType().Name, found);
        return found;
    }

    private static void InspectForms(Forms.Control root, Forms.Control control, string path, List<Finding> found)
    {
        if (!control.Visible) { return; }
        Seen.Add(control.GetType());
        if (control is Forms.ButtonBase || control is Forms.Label || control is Forms.TextBoxBase || control is Forms.ListControl)
        { throw new InvalidOperationException("No detector reads the WinForms widget " + control.GetType().Name + "."); }
        var origin = root.PointToClient(control.PointToScreen(System.Drawing.Point.Empty));
        if (control != root && !new System.Drawing.Rectangle(-1, -1, control.Parent.ClientSize.Width + 2,
            control.Parent.ClientSize.Height + 2).Contains(control.Bounds))
        { Report(found, "outside-parent", control.GetType().Name, "Bounds " + control.Bounds + " in " + control.Parent.ClientSize,
            new Rect(0, 0, control.Width, control.Height), origin, path); }
        if (control is ElementHost host && host.Child != null)
        {
            var surface = Color.FromRgb(host.BackColor.R, host.BackColor.G, host.BackColor.B);
            found.AddRange(Inspect(host.Child, new Size(host.Width, host.Height), surface, origin,
                path + "/" + host.Child.GetType().Name));
        }
        for (int index = 0; index < control.Controls.Count; index++)
        { InspectForms(root, control.Controls[index], path + "/" + Step(control.Controls[index], index), found); }
    }

    internal static List<Finding> Inspect(UIElement root, Size area, Color surface, System.Drawing.Point origin,
        string path)
    {
        var found = new List<Finding>();
        // A hosted child sits under the window's root visual; its own offset counts.
        Visual frame = PresentationSource.FromVisual(root)?.RootVisual ?? root;
        Walk(root, path);
        return found;

        void Walk(DependencyObject node, string place)
        {
            if (node is UIElement element && (element.Visibility != Visibility.Visible || element.Opacity == 0)) { return; }
            Seen.Add(node.GetType());
            if (node is TextBlock lost && !string.IsNullOrWhiteSpace(lost.Text) && (lost.ActualWidth <= 0 || lost.ActualHeight <= 0))
            {
                Report(found, "clipped-text", Describe(lost), "The text has no room at all",
                    lost.TransformToAncestor(frame).TransformBounds(new Rect(lost.RenderSize)), origin, place);
            }
            if (node is FrameworkElement item && item.ActualWidth > 0 && item.ActualHeight > 0)
            {
                var bounds = item.TransformToAncestor(frame).TransformBounds(new Rect(item.RenderSize));
                void Add(string type, string detail) => Report(found, type, Describe(item), detail, bounds, origin, place);
                if (item is TextBlock text && !string.IsNullOrWhiteSpace(text.Text))
                {
                    if (Truncation(text) is string cut) { Add("truncated-text", cut); }
                    if (Clipping(text, frame, bounds, area) is string clip) { Add("clipped-text", clip); }
                    Contrast(text, text.Foreground, text, surface, detail => Add("low-contrast", detail));
                }
                if (item is TextBox box && box.Text.Length > 0)
                {
                    if (!box.AcceptsReturn && box.ExtentWidth > box.ViewportWidth + 1)
                    { Add("truncated-text", $"Field shows {box.ViewportWidth:0} of {box.ExtentWidth:0} px"); }
                    Contrast(box, box.Foreground, Descendants(box).OfType<ScrollContentPresenter>().FirstOrDefault() ?? (Visual)box,
                        surface, detail => Add("low-contrast", detail));
                }
                if (item.TemplatedParent == null && (item is Control || item is TextBlock) &&
                    Outside(item) is string outside) { Add("outside-parent", outside); }
                if (Interactive(item))
                {
                    if (Math.Round(bounds.Width, 1) < MinimumTarget || Math.Round(bounds.Height, 1) < MinimumTarget)
                    { Add("small-target", $"{bounds.Width:0.#} x {bounds.Height:0.#} px at 100 %"); }
                    if (!Named(item)) { Add("no-automation-name", "UI Automation reads no name"); }
                }
            }
            for (int index = 0; index < VisualTreeHelper.GetChildrenCount(node); index++)
            {
                var child = VisualTreeHelper.GetChild(node, index);
                Walk(child, place + "/" + Step(child, index));
            }
        }
    }

    // All tabs put their content in one place, so the header of the open tab is part of the step.
    private static string Step(object child, int index) => child.GetType().Name + "[" + index + "]" +
        (child is ContentPresenter content && content.TemplatedParent is TabControl tabs &&
            content.ContentSource == "SelectedContent" ? "(" + (tabs.SelectedItem as TabItem)?.Header + ")" : "");

    private static void Report(List<Finding> found, string type, string element, string detail, Rect bounds,
        System.Drawing.Point origin, string path) => found.Add(new Finding { type = type, element = element, detail = detail,
            path = path,
            bounds = new[] { (int)bounds.X + origin.X, (int)bounds.Y + origin.Y, (int)bounds.Width, (int)bounds.Height } });

    private static string Describe(FrameworkElement item)
    {
        string text = item is TextBlock block ? block.Text : item is TextBox box ? box.Text :
            (item as ContentControl)?.Content as string ?? item.ToolTip as string ?? "";
        text = text.Replace("\n", " ");
        return item.GetType().Name + (item.Name == "" ? "" : " " + item.Name) +
            (text == "" ? "" : " \"" + (text.Length > 60 ? text.Substring(0, 60) + "…" : text) + "\"");
    }

    // Desired size of the same text without a limit, against the size it got.
    private static string Truncation(TextBlock text)
    {
        var free = new TextBlock
        {
            Text = text.Text, FontFamily = text.FontFamily, FontSize = text.FontSize, FontWeight = text.FontWeight,
            FontStyle = text.FontStyle, FontStretch = text.FontStretch, TextWrapping = text.TextWrapping,
            Padding = text.Padding, LineHeight = text.LineHeight,
        };
        bool wraps = text.TextWrapping != TextWrapping.NoWrap;
        free.Measure(new Size(wraps ? text.ActualWidth + .5 : double.PositiveInfinity, double.PositiveInfinity));
        return free.DesiredSize.Width > text.ActualWidth + 1.5 || free.DesiredSize.Height > text.ActualHeight + 1.5
            ? $"Needs {free.DesiredSize.Width:0} x {free.DesiredSize.Height:0}, has {text.ActualWidth:0} x {text.ActualHeight:0} px"
            : null;
    }

    // The part that an ancestor's layout clip or the host window leaves visible. Scrolled content is reachable.
    private static string Clipping(TextBlock text, Visual frame, Rect bounds, Size area)
    {
        var visible = bounds;
        bool scrolled = false;
        for (DependencyObject node = text; node != null && node != frame; node = VisualTreeHelper.GetParent(node))
        {
            if (node is ScrollContentPresenter) { scrolled = true; break; }
            if (!(node is FrameworkElement item)) { continue; }
            var clip = LayoutInformation.GetLayoutClip(item)?.Bounds ??
                (item.ClipToBounds ? new Rect(item.RenderSize) : Rect.Empty);
            if (!clip.IsEmpty) { visible.Intersect(item.TransformToAncestor(frame).TransformBounds(clip)); }
        }
        if (!scrolled) { visible.Intersect(new Rect(area)); }
        double width = visible.IsEmpty ? 0 : visible.Width, height = visible.IsEmpty ? 0 : visible.Height;
        return bounds.Width - width > 2 || bounds.Height - height > 3
            ? $"Shows {width:0} x {height:0} of {bounds.Width:0} x {bounds.Height:0} px" : null;
    }

    private static string Outside(FrameworkElement item)
    {
        if (!(VisualTreeHelper.GetParent(item) is FrameworkElement parent) ||
            parent is ScrollContentPresenter || parent is VirtualizingPanel) { return null; }
        var bounds = item.TransformToAncestor(parent).TransformBounds(new Rect(item.RenderSize));
        return bounds.Left < -1.5 || bounds.Top < -1.5 || bounds.Right > parent.ActualWidth + 1.5 ||
            bounds.Bottom > parent.ActualHeight + 1.5
            ? $"{bounds.Left:0},{bounds.Top:0} to {bounds.Right:0},{bounds.Bottom:0} in {parent.GetType().Name} " +
                $"{parent.ActualWidth:0} x {parent.ActualHeight:0}" : null;
    }

    private static void Contrast(UIElement owner, Brush brush, Visual start, Color surface, Action<string> add)
    {
        if (!(brush is SolidColorBrush ink)) { return; }
        var chain = new List<DependencyObject>();
        for (DependencyObject node = start; node != null; node = VisualTreeHelper.GetParent(node)) { chain.Insert(0, node); }
        double opacity = 1;
        var back = surface;
        var center = new Point(start is FrameworkElement size ? size.ActualWidth / 2 : 0, 2);
        for (int depth = 0; depth < chain.Count; depth++)
        {
            // An earlier sibling that covers the text is also behind it.
            for (int index = 0; depth > 0 && index < VisualTreeHelper.GetChildrenCount(chain[depth - 1]); index++)
            {
                var sibling = VisualTreeHelper.GetChild(chain[depth - 1], index);
                if (sibling == chain[depth]) { break; }
                if (sibling is FrameworkElement cover && cover.Visibility == Visibility.Visible && !(sibling is TextBlock) &&
                    new Rect(cover.RenderSize).Contains(start.TransformToVisual(cover).Transform(center)))
                { back = Paint(back, cover, opacity * cover.Opacity); }
            }
            if (chain[depth] is UIElement element) { opacity *= element.Opacity; }
            back = Paint(back, chain[depth], opacity);
        }
        var shown = Blend(back, ink.Color, opacity * ink.Opacity);
        double ratio = Ratio(shown, back);
        if (ratio < MinimumContrast)
        { add($"{ratio:0.00}:1, {shown} on {back}" + (owner.IsEnabled ? "" : " (disabled)")); }
    }

    private static Color Paint(Color back, DependencyObject node, double opacity)
    {
        var brush = node is Border border ? border.Background : node is Panel panel ? panel.Background :
            node is TextBlock text ? text.Background : node is Shape shape && !(shape is Path) ? shape.Fill : null;
        return brush is SolidColorBrush solid ? Blend(back, solid.Color, opacity * solid.Opacity) : back;
    }

    private static Color Blend(Color back, Color ink, double opacity)
    {
        double alpha = ink.A / 255.0 * opacity;
        byte Mix(byte under, byte over) => (byte)Math.Round(under + (over - under) * alpha);
        return Color.FromRgb(Mix(back.R, ink.R), Mix(back.G, ink.G), Mix(back.B, ink.B));
    }

    // WCAG 2 relative luminance and contrast ratio.
    private static double Ratio(Color a, Color b)
    {
        double Channel(byte value)
        { double c = value / 255.0; return c <= .03928 ? c / 12.92 : Math.Pow((c + .055) / 1.055, 2.4); }
        double Luminance(Color c) => .2126 * Channel(c.R) + .7152 * Channel(c.G) + .0722 * Channel(c.B);
        double first = Luminance(a), second = Luminance(b);
        return (Math.Max(first, second) + .05) / (Math.Min(first, second) + .05);
    }

    private static bool Interactive(FrameworkElement item) => item.TemplatedParent == null &&
        (item is ButtonBase || item is TextBoxBase || item is ComboBox || item is ListBox || item is ListBoxItem ||
        item is TabItem || item is MenuItem || item is Slider || item is DataGrid ||
        (item.Focusable && item.GetType().Assembly == typeof(NOMADConfig).Assembly && !(item is UserControl)));

    // An icon font glyph is not a name.
    private static bool Named(UIElement item) => (UIElementAutomationPeer.CreatePeerForElement(item)?.GetName() ?? "")
        .Any(letter => !char.IsWhiteSpace(letter) && (letter < '\uE000' || letter > '\uF8FF'));

    internal static IEnumerable<DependencyObject> Descendants(DependencyObject root)
    {
        for (int index = 0; index < VisualTreeHelper.GetChildrenCount(root); index++)
        {
            var child = VisualTreeHelper.GetChild(root, index);
            yield return child;
            foreach (var nested in Descendants(child)) { yield return nested; }
        }
    }

    // Each detector must find its defect and accept the same control without the defect.
    internal static void ProveDetectors()
    {
        TextBlock Text(string value) => new TextBlock { Text = value, Foreground = Brushes.White };
        const string Long = "A sentence that is much wider than its place";
        Prove("truncated-text", new TextBlock { Text = Long, Width = 60, TextTrimming = TextTrimming.CharacterEllipsis },
            Text(Long));
        Prove("truncated-text", new TextBox { Text = Long, Width = 60 }, new TextBox { Text = "Short", Width = 60 });
        Prove("clipped-text", new Border { Height = 8, Child = Text(Long) }, new Border { Height = 40, Child = Text(Long) });
        Prove("clipped-text", new Border { Width = 40, Child = new TextBlock { Text = Long, Width = 0 } }, new Border { Child = Text(Long) });
        var scrolled = new ScrollViewer { Height = 30, Content = new Border { Height = 200, Child = Text(Long) } };
        Prove("clipped-text", new Border { Width = 40, Child = new StackPanel { Children = { Text(Long) } } }, scrolled);
        Canvas Placed(double left)
        {
            var button = new Button { Content = "Go", Width = 40, Height = 30 };
            Canvas.SetLeft(button, left);
            return new Canvas { Width = 80, Height = 40, Children = { button } };
        }
        Prove("outside-parent", Placed(60), Placed(20));
        Border Tinted(byte ink, byte back) => new Border
        {
            Background = new SolidColorBrush(Color.FromRgb(back, back, back)),
            Child = new TextBlock { Text = Long, Foreground = new SolidColorBrush(Color.FromRgb(ink, ink, ink)) },
        };
        Prove("low-contrast", Tinted(100, 30), Tinted(150, 30));
        var faint = Tinted(255, 30);
        faint.Child.Opacity = .3;
        Prove("low-contrast", faint, Tinted(255, 30));
        Prove("small-target", new Button { Content = "Go", Width = 40, Height = 20 }, new Button { Content = "Go", Width = 40, Height = 24 });
        var named = new ComboBox { Width = 90, Height = 30 };
        System.Windows.Automation.AutomationProperties.SetName(named, "Transport");
        Prove("no-automation-name", new ComboBox { Width = 90, Height = 30 }, named);
        Prove("no-automation-name", new Button { Content = "\uE711", Width = 40, Height = 30 }, new Button { Content = "Clear", Height = 30 });
        using (var parent = new Forms.Panel { Size = new System.Drawing.Size(100, 40) })
        {
            var child = new Forms.Panel { Bounds = new System.Drawing.Rectangle(80, 0, 40, 20) };
            parent.Controls.Add(child);
            RenderPluginUi.Check(Inspect(parent).Count(item => item.type == "outside-parent") == 1, "WinForms overflow was not found.");
            child.Left = 20;
            RenderPluginUi.Check(Inspect(parent).Count == 0, "A WinForms child inside its parent was reported.");
        }
    }

    private static void Prove(string type, FrameworkElement defect, FrameworkElement clean)
    {
        int Count(FrameworkElement content)
        {
            var root = new Grid { Background = Brushes.Black };
            content.HorizontalAlignment = HorizontalAlignment.Left;
            content.VerticalAlignment = VerticalAlignment.Top;
            root.Children.Add(content);
            using (var host = new RenderPluginUi.InactiveForm { ClientSize = new System.Drawing.Size(500, 300) })
            {
                host.Controls.Add(new ElementHost { Dock = Forms.DockStyle.Fill, Child = root });
                host.Show(); Forms.Application.DoEvents(); root.UpdateLayout();
                return Inspect(host).Count(item => item.type == type);
            }
        }
        RenderPluginUi.Check(Count(defect) > 0, "The " + type + " detector missed its defect fixture (" + Describe(defect) + ").");
        RenderPluginUi.Check(Count(clean) == 0, "The " + type + " detector reported its clean fixture (" + Describe(clean) + ").");
    }
}
