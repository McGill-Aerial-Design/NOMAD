// SPDX-License-Identifier: Apache-2.0
using System.Linq;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Data;
using System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // Values that WpfTheme.xaml adds to standard controls.
    public static class WpfLook
    {
        // The surface of a button under the pointer, and while it is pressed.
        public static readonly DependencyProperty HoverProperty =
            DependencyProperty.RegisterAttached("Hover", typeof(Brush), typeof(WpfLook));
        public static Brush GetHover(DependencyObject item) => (Brush)item.GetValue(HoverProperty);
        public static void SetHover(DependencyObject item, Brush value) => item.SetValue(HoverProperty, value);

        public static readonly DependencyProperty PressedProperty =
            DependencyProperty.RegisterAttached("Pressed", typeof(Brush), typeof(WpfLook));
        public static Brush GetPressed(DependencyObject item) => (Brush)item.GetValue(PressedProperty);
        public static void SetPressed(DependencyObject item, Brush value) => item.SetValue(PressedProperty, value);

        // The value in this field is wrong. FormRow shows the reason below the field.
        public static readonly DependencyProperty InvalidProperty =
            DependencyProperty.RegisterAttached("Invalid", typeof(bool), typeof(WpfLook), new PropertyMetadata(false));
        public static bool GetInvalid(DependencyObject item) => (bool)item.GetValue(InvalidProperty);
        public static void SetInvalid(DependencyObject item, bool value) => item.SetValue(InvalidProperty, value);

        // A field without a name takes the text beside it as its label, so a screen reader can read it.
        public static readonly DependencyProperty FindLabelProperty = DependencyProperty.RegisterAttached("FindLabel",
            typeof(bool), typeof(WpfLook), new PropertyMetadata(false, FindLabelChanged));
        public static bool GetFindLabel(DependencyObject item) => (bool)item.GetValue(FindLabelProperty);
        public static void SetFindLabel(DependencyObject item, bool value) => item.SetValue(FindLabelProperty, value);

        private static void FindLabelChanged(DependencyObject item, DependencyPropertyChangedEventArgs args)
        {
            if (!(item is FrameworkElement field)) { return; }
            field.Loaded -= NameField;
            if ((bool)args.NewValue) { field.Loaded += NameField; }
        }

        private static void NameField(object sender, RoutedEventArgs args)
        {
            var field = (FrameworkElement)sender;
            if (field.TemplatedParent != null || AutomationProperties.GetName(field) != "" ||
                AutomationProperties.GetLabeledBy(field) != null || (field as ContentControl)?.Content != null) { return; }
            // The label is beside the field, or beside the line that holds the field.
            FrameworkElement place = field;
            for (int level = 0; level < 3 && place?.Parent is Panel panel; level++, place = panel)
            {
                var label = LabelBeside(panel, place);
                if (label == null) { continue; }
                // LabeledBy gives no name until something reads the label itself, so the name follows the text of the label.
                AutomationProperties.SetLabeledBy(field, label);
                BindingOperations.SetBinding(field, AutomationProperties.NameProperty,
                    new Binding(nameof(TextBlock.Text)) { Source = label, Mode = BindingMode.OneWay });
                return;
            }
        }

        private static TextBlock LabelBeside(Panel panel, UIElement place)
        {
            var before = panel.Children.Cast<UIElement>().TakeWhile(item => item != place);
            var label = panel is Grid ? before.OfType<TextBlock>().LastOrDefault(item => Grid.GetRow(item) == Grid.GetRow(place)) :
                before.Reverse().SkipWhile(item => item is Control).FirstOrDefault() as TextBlock;
            // A heading names a group, not one field.
            return label == null || label.FontSize >= NOMADTheme.TEXT_HEADING || string.IsNullOrWhiteSpace(label.Text) ? null : label;
        }
    }
}
