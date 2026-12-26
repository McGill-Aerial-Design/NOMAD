// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Data;
using Form = System.Windows.Forms.Form;
using MessageBox = System.Windows.Forms.MessageBox;
using DialogResult = System.Windows.Forms.DialogResult;
using FormStartPosition = System.Windows.Forms.FormStartPosition;
using MessageBoxButtons = System.Windows.Forms.MessageBoxButtons;
using MessageBoxIcon = System.Windows.Forms.MessageBoxIcon;
using TabPage = System.Windows.Controls.TabItem;
using TextBox = System.Windows.Controls.TextBox;
using CheckBox = System.Windows.Controls.CheckBox;
using ComboBox = System.Windows.Controls.ComboBox;
using Label = System.Windows.Controls.TextBlock;
using Button = System.Windows.Controls.Button;
using NumericUpDown = NOMAD.MissionPlanner.WpfNumberBox;

namespace NOMAD.MissionPlanner
{
    [global::MissionPlanner.Utilities.PreventTheming]
    public partial class NOMADSettingsForm : NOMADForm
    {
        private TabControl _tabControl;
        private TextBox _txtVideoUrl;
        private CheckBox _chkAutoStartHudVideo, _chkRouterClientEnabled, _chkDebugMode, _chkAudioAlerts, _chkAltitudeCallouts;
        private NumericUpDown _numRouterLocalPort, _numJoyGimbalMaxRate;
        private Label _profileContext;
        private readonly bool _canSave;
        private readonly NOMADConfig _inUse;
        private Button _save, _actions;
        private MenuItem _exportInUse;

        public NOMADProfiles Profiles { get; private set; }
        public NOMADConfig Config { get => Profiles.Selected.Config; private set => Profiles.Selected.Config = value; }

        public NOMADSettingsForm(NOMADProfiles profiles) :
            this(new SettingsDraft { Profiles = (profiles ?? new NOMADProfiles(null)).Clone() }, profiles?.Selected.Config) { }

        // inUse: what the plugin uses now. Settings only exports it.
        internal NOMADSettingsForm(SettingsDraft draft, NOMADConfig inUse)
        {
            Profiles = draft.Profiles;
            _inUse = inUse;
            _askExportPath = AskExportPath;
            _canSave = draft.CanSave;
            InitializeComponents(draft.Notice);
            LoadSettings();
            if (!draft.HasAircraft) { _cmbAircraft.SelectedItem = null; }
        }

        private void InitializeComponents(string notice)
        {
            Text = "NOMAD Settings"; ClientSize = new System.Drawing.Size(780, 670);
            MinimumSize = new System.Drawing.Size(760, 600);
            StartPosition = FormStartPosition.CenterParent;
            var root = new DockPanel { Margin = new Thickness(12) };
            var context = new DockPanel { Margin = new Thickness(0, 0, 0, 8) };
            DockPanel.SetDock(context, System.Windows.Controls.Dock.Top);
            var hint = WpfUi.Text("· Save activates this profile");
            DockPanel.SetDock(hint, System.Windows.Controls.Dock.Right); context.Children.Add(hint);
            _profileContext = WpfUi.Section(""); _profileContext.Margin = new Thickness(0); context.Children.Add(_profileContext);
            root.Children.Add(context);
            var warning = WpfUi.Text("WARNING: " + notice);
            warning.Foreground = WpfTheme.Warning; warning.Visibility = notice == "" ? Visibility.Collapsed : Visibility.Visible;
            DockPanel.SetDock(warning, System.Windows.Controls.Dock.Top); root.Children.Add(warning);
            var footer = new DockPanel(); DockPanel.SetDock(footer, System.Windows.Controls.Dock.Bottom);
            var actions = _actions = WpfUi.Action("Profile actions ▾", () => { });
            var menu = new ContextMenu();
            var reset = new MenuItem { Header = "Reset profile…" }; reset.Click += BtnReset_Click; menu.Items.Add(reset);
            menu.Items.Add(new Separator());
            var load = new MenuItem { Header = "Load configuration…" }; load.Click += BtnLoadConfig_Click; menu.Items.Add(load);
            var export = new MenuItem { Header = "Export configuration…" }; export.Click += (sender, args) =>
                Export(() => { SaveSettings(); return Config; }); menu.Items.Add(export);
            _exportInUse = new MenuItem { Header = "Export the values in use…" }; menu.Items.Add(_exportInUse);
            _exportInUse.Click += (sender, args) => Export(() => _inUse);
            menu.Items.Add(new Separator());
            var team = new MenuItem { Header = "Team aircraft…" }; team.Click += TeamAircraft_Click; menu.Items.Add(team);
            actions.ContextMenu = menu; actions.Click += (sender, args) => { menu.PlacementTarget = actions; menu.IsOpen = true; };
            DockPanel.SetDock(actions, System.Windows.Controls.Dock.Left); footer.Children.Add(actions);
            var buttons = new StackPanel { Orientation = Orientation.Horizontal, HorizontalAlignment = HorizontalAlignment.Right };
            var save = _save = WpfUi.Action("Save", () =>
            {
                if (Review("Save of the settings", "Configuration requires review", SaveSettings)) { DialogResult = DialogResult.OK; }
            });
            save.IsDefault = true; buttons.Children.Add(save);
            var cancel = WpfUi.Action("Cancel", () => { DialogResult = DialogResult.Cancel; Close(); });
            cancel.IsCancel = true; buttons.Children.Add(cancel);
            footer.Children.Add(buttons); root.Children.Add(footer);
            _tabControl = new TabControl(); root.Children.Add(_tabControl);
            _tabControl.Items.Add(CreateAircraftTab()); _tabControl.Items.Add(CreateMultiLinkTab());
            _tabControl.Items.Add(CreateVideoTab()); _tabControl.Items.Add(CreateActuatorsTab());
            _tabControl.Items.Add(CreateJoystickTab()); _tabControl.Items.Add(CreatePreferencesTab());
            // Not the preview event: an open list or a table cell in edit gets Escape first.
            root.KeyDown += (sender, args) => { if (args.Key == System.Windows.Input.Key.Escape)
                { DialogResult = DialogResult.Cancel; Close(); args.Handled = true; } };
            Controls.Add(WpfUi.Host(root));
        }

        // Shows a problem in a box of this window. Most problems are a wrong entry, so there is no notification.
        private bool Review(string work, string title, Action action, Action undo = null) => Guard.Try(work, action, (name, error) =>
        {
            undo?.Invoke();
            MessageBox.Show(this, error.Message, title, MessageBoxButtons.OK, MessageBoxIcon.Warning);
        });

        private void UpdateProfileContext()
        {
            string name = string.IsNullOrWhiteSpace(_txtAircraftName.Text) ? "(unnamed aircraft)" : _txtAircraftName.Text.Trim();
            _profileContext.Text = "Editing: " + name; _profileContext.ToolTip = _profileContext.Text;
        }

        private const double LabelWidth = 210;

        // Tabs stack sections, rows and lists top to bottom; theme margins space them.
        private static TabPage CreateTabPage(string text) => new TabPage { Header = text, Content = new ScrollViewer
        {
            Content = new StackPanel { Margin = new Thickness(NOMADTheme.PAD) },
            VerticalScrollBarVisibility = ScrollBarVisibility.Auto, HorizontalScrollBarVisibility = ScrollBarVisibility.Disabled,
        } };

        private static T Add<T>(TabPage tab, T element) where T : UIElement
        {
            ((StackPanel)((ScrollViewer)tab.Content).Content).Children.Add(element);
            return element;
        }

        private static void AddSection(TabPage tab, string text) => Add(tab, WpfUi.Section(text));

        /// <summary>One form row: a fixed label column, then the fields left to right.</summary>
        private static Grid AddRow(TabPage tab, string label, params FrameworkElement[] fields)
        {
            var row = new Grid();
            row.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(LabelWidth) });
            row.ColumnDefinitions.Add(new ColumnDefinition());
            var text = WpfUi.Text(label);
            text.Margin = new Thickness(0, 0, 8, NOMADTheme.GAP); text.VerticalAlignment = VerticalAlignment.Center;
            row.Children.Add(text);
            var line = new WrapPanel();
            foreach (var field in fields) { line.Children.Add(field); }
            Grid.SetColumn(line, 1); row.Children.Add(line);
            return Add(tab, row);
        }

        private static WrapPanel AddLine(TabPage tab, params FrameworkElement[] fields)
        {
            var line = new WrapPanel();
            foreach (var field in fields) { line.Children.Add(field); }
            return Add(tab, line);
        }

        private static int SelectedRow(DataGrid list) => list.SelectedIndex;
        private static DataGrid CreateDefinitionList(params string[] columns)
        {
            var list = new DataGrid { IsReadOnly = true, AutoGenerateColumns = false, CanUserAddRows = false,
                CanUserDeleteRows = false, CanUserSortColumns = false, SelectionMode = DataGridSelectionMode.Single,
                SelectionUnit = DataGridSelectionUnit.FullRow, HeadersVisibility = DataGridHeadersVisibility.Column };
            var cellStyle = new Style(typeof(TextBlock));
            cellStyle.Setters.Add(new Setter(TextBlock.TextWrappingProperty, TextWrapping.Wrap));
            for (int i = 0; i < columns.Length; i++)
            { list.Columns.Add(new DataGridTextColumn { Header = columns[i], Binding = new Binding("[" + i + "]"),
                ElementStyle = cellStyle, Width = new DataGridLength(1, DataGridLengthUnitType.Star) }); }
            return list;
        }
        private static void AddDefinitionRow(DataGrid list, params object[] values) => list.Items.Add(values);

        private static NumericUpDown Number(double width, decimal min, decimal max, decimal value, int decimals = 0) =>
            new NumericUpDown { Width = width, Minimum = min, Maximum = max, DecimalPlaces = decimals,
                Value = Math.Max(min, Math.Min(max, value)) };
        private static ComboBox Choice(double width, params string[] items)
        {
            var field = new ComboBox { Width = width }; foreach (string item in items) { field.Items.Add(item); }
            if (field.Items.Count > 0) { field.SelectedIndex = 0; }
            return field;
        }

        private void BtnReset_Click(object sender, EventArgs e)
        {
            if (MessageBox.Show("Reset the selected aircraft's settings? Other profiles will stay available.",
                "Reset Settings", MessageBoxButtons.YesNo, MessageBoxIcon.Warning) != DialogResult.Yes) { return; }
            Config = new NOMADConfig { AircraftName = Config.AircraftName, ActuatorDefinitions = new Newtonsoft.Json.Linq.JArray() };
            LoadSettings();
        }
    }
}
