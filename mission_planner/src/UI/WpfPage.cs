// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Text.RegularExpressions;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    // The frame of a page: header, state line, notes, and the content. Only the content scrolls, so the state and the main
    // action stay in view. The page owns the space between its parts: a note or a first part of the content has no top margin.
    internal sealed class WpfPage : DockPanel
    {
        private const double SmallWindow = 800;
        private readonly StackPanel _top = new StackPanel();
        private readonly ScrollViewer _scroll = new ScrollViewer();
        internal PageHeader Header { get; } = new PageHeader();
        internal StateLine State { get; } = new StateLine();
        internal StackPanel Notes { get; } = new StackPanel();
        internal StackPanel Content { get; } = new StackPanel();

        internal WpfPage(string title)
        {
            Header.Title.Text = title;
            _top.Children.Add(Header); _top.Children.Add(State); _top.Children.Add(Notes);
            SetDock(_top, Dock.Top); Children.Add(_top);
            _scroll.SetResourceReference(StyleProperty, "NomadPageScroll");
            AutomationProperties.SetName(_scroll, title);
            _scroll.Content = Content; Children.Add(_scroll);
            Background = WpfTheme.Background;
            SizeChanged += (sender, args) => PlaceParts(args.NewSize.Width);
        }

        private void PlaceParts(double width)
        {
            bool small = width < SmallWindow;
            double edge = small ? NOMADTheme.EDGE_SMALL : NOMADTheme.SECTION_GAP;
            double right = Math.Max(edge, width - NOMADTheme.PAGE_WIDTH - edge);
            double gap = small ? NOMADTheme.GAP : NOMADTheme.PAD;
            _top.Margin = new Thickness(edge, small ? NOMADTheme.PAD : edge, right, 0);
            _scroll.Padding = new Thickness(edge, gap, right, 0);
            Content.Margin = new Thickness(0, 0, 0, edge);
            Header.Margin = new Thickness(0, 0, 0, gap);
            State.Padding = new Thickness(NOMADTheme.GROUP_GAP, gap, NOMADTheme.GROUP_GAP, gap);
            foreach (FrameworkElement note in Notes.Children) { note.Margin = new Thickness(0, gap, 0, 0); }
        }
    }

    // One row of a form: label, field and unit. An error is at the field, in words, and a screen reader reads it with the field.
    internal sealed class FormRow : Grid
    {
        private readonly FrameworkElement _field;
        private readonly string _unit;
        private readonly NoteLine _error = new NoteLine { Margin = new Thickness(0, 0, 0, NOMADTheme.GAP) };

        internal FormRow(string label, FrameworkElement field, string unit = "", double labelWidth = 200)
        {
            _field = field; _unit = unit;
            ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(labelWidth) });
            ColumnDefinitions.Add(new ColumnDefinition());
            ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
            RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
            RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
            var name = new TextBlock { Text = label, TextWrapping = TextWrapping.Wrap, VerticalAlignment = VerticalAlignment.Center,
                Margin = new Thickness(0, 0, NOMADTheme.PAD, NOMADTheme.GAP) };
            var units = new TextBlock { Text = unit, Foreground = WpfTheme.SecondaryText, VerticalAlignment = VerticalAlignment.Center,
                Margin = new Thickness(0, 0, 0, NOMADTheme.GAP) };
            SetColumn(field, 1); SetColumn(units, 2); SetColumn(_error, 1); SetRow(_error, 1);
            Children.Add(name); Children.Add(field); Children.Add(units); Children.Add(_error);
            AutomationProperties.SetName(field, label); AutomationProperties.SetLabeledBy(field, name);
            ShowError("");
        }

        // An empty text removes the error.
        internal void ShowError(string error)
        {
            WpfLook.SetInvalid(_field, error != "");
            AutomationProperties.SetHelpText(_field, (_unit + " " + error).Trim());
            _error.Show(StateLevel.Critical, error);
        }
    }

    // A table to read: column titles, groups with a heading, and one line below each row. In a small window the last
    // column goes below the others.
    internal sealed class TableGrid : Grid
    {
        private const double SmallTable = 640;
        private readonly string[] _titles;
        private readonly List<(FrameworkElement Cell, int Row, bool Title)> _last = new List<(FrameworkElement, int, bool)>();
        private bool _small;

        internal TableGrid(params (string Title, double Width)[] columns)
        {
            _titles = Array.ConvertAll(columns, column => column.Title);
            foreach (var column in columns)
            {
                ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(column.Width, GridUnitType.Star),
                    Tag = column.Width });
            }
            SizeChanged += (sender, args) => Place(args.NewSize.Width < SmallTable);
        }

        internal void Clear() { Children.Clear(); RowDefinitions.Clear(); _last.Clear(); }

        // The columns of all groups are the same, so the first group shows the titles.
        internal void AddGroup(UIElement heading)
        {
            bool first = Children.Count == 0;
            AddLine(heading);
            for (int column = 0; first && column < _titles.Length; column++)
            {
                Add(new TextBlock { Text = _titles[column], FontSize = NOMADTheme.TEXT_META, Foreground = WpfTheme.SecondaryText,
                    Margin = new Thickness(0, 0, NOMADTheme.GROUP_GAP, NOMADTheme.GAP / 2) }, column, true);
            }
            AddRows();
            AddRule();
        }

        // The last cell gives the meaning of the row, or its result with a mark.
        internal void AddRow(string tip, StateLevel? level, params string[] cells)
        {
            for (int column = 0; column < cells.Length; column++)
            {
                FrameworkElement cell;
                if (column == cells.Length - 1 && level != null)
                { var result = new NoteLine(); result.Show(level, cells[column]); cell = result; }
                else
                {
                    cell = new TextBlock { Text = KeepLastWord(cells[column]), TextWrapping = TextWrapping.Wrap,
                        Foreground = column == cells.Length - 1 ? WpfTheme.SecondaryText : WpfTheme.Text };
                }
                cell.ToolTip = tip;
                cell.Margin = new Thickness(0, NOMADTheme.GAP, NOMADTheme.GROUP_GAP, NOMADTheme.GAP);
                Add(cell, column, false);
            }
            AddRows();
            AddRule();
        }

        // A short last word, such as the number of a value, goes to the next line only with the word before it.
        internal static string KeepLastWord(string text) => Regex.Replace(text, @" (\S{1,5})(?=\n|$)", "\u00A0$1");

        // Each row has a second line for the last column of a small table. In a large table that line has no height.
        private void AddRows()
        {
            RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
            RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
        }

        private void AddRule() => AddLine(new Border { Height = 1, Background = WpfTheme.Outline });

        private void AddLine(UIElement item)
        {
            SetRow(item, RowDefinitions.Count); SetColumnSpan(item, _titles.Length); Children.Add(item);
            RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
        }

        private void Add(FrameworkElement cell, int column, bool title)
        {
            SetRow(cell, RowDefinitions.Count); SetColumn(cell, column);
            Children.Add(cell);
            if (column == _titles.Length - 1) { _last.Add((cell, RowDefinitions.Count, title)); PlaceLast(_last[_last.Count - 1]); }
        }

        private void Place(bool small)
        {
            if (small == _small) { return; }
            _small = small;
            var column = ColumnDefinitions[_titles.Length - 1];
            column.Width = small ? new GridLength(0) : new GridLength((double)column.Tag, GridUnitType.Star);
            foreach (var item in _last) { PlaceLast(item); }
        }

        private void PlaceLast((FrameworkElement Cell, int Row, bool Title) item)
        {
            int last = _titles.Length - 1;
            SetRow(item.Cell, item.Row + (_small ? 1 : 0));
            SetColumn(item.Cell, _small ? 0 : last);
            SetColumnSpan(item.Cell, _small ? last : 1);
            if (item.Title) { item.Cell.Visibility = _small ? Visibility.Collapsed : Visibility.Visible; return; }
            item.Cell.Margin = new Thickness(0, _small ? -NOMADTheme.GAP / 2 : NOMADTheme.GAP, NOMADTheme.GROUP_GAP, NOMADTheme.GAP);
        }
    }
}
