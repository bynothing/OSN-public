using System;
using System.Collections.Generic;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Markup;
using System.Windows.Media;
using System.Windows.Shapes;

namespace OceanSim.ControlLab.Ui
{
    internal static class Theme
    {
        public static bool Light;
        public static Brush Brush(string value)=>(Brush)new BrushConverter().ConvertFromString(value);
        public static void Apply()
        {
            var r=Application.Current.Resources;
            string[] keys={"Surface","Panel","Input","Ink","Muted","Line","Hover","Selected","Accent","Green","Amber","Red"};
            string[] dark={"#1E1F22","#2B2D30","#25272B","#DFE1E5","#ADB2BD","#45484F","#393B40","#314B73","#77A8FA","#83C99B","#EDB56C","#F18B91"};
            string[] light={"#FFFFFF","#F3F4F6","#FFFFFF","#252830","#5F6570","#D1D4DA","#E7E9ED","#DCE8FA","#225CB5","#287846","#8D5B10","#B3323E"};
            for(int i=0;i<keys.Length;i++)r[keys[i]]=Brush((Light?light:dark)[i]);
        }
        public static void Install()
        {
            Apply();
            Application.Current.Resources.MergedDictionaries.Add((ResourceDictionary)XamlReader.Parse(@"
<ResourceDictionary xmlns='http://schemas.microsoft.com/winfx/2006/xaml/presentation' xmlns:x='http://schemas.microsoft.com/winfx/2006/xaml'>
 <Style TargetType='Window'><Setter Property='Background' Value='{DynamicResource Surface}'/><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='FontFamily' Value='Microsoft YaHei UI'/><Setter Property='FontSize' Value='12'/><Setter Property='UseLayoutRounding' Value='True'/></Style>
 <Style TargetType='TextBlock'><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='VerticalAlignment' Value='Center'/></Style>
 <Style TargetType='Control'><Setter Property='Foreground' Value='{DynamicResource Ink}'/></Style>
 <Style TargetType='Button'><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='Background' Value='{DynamicResource Panel}'/><Setter Property='BorderBrush' Value='{DynamicResource Line}'/><Setter Property='BorderThickness' Value='1'/><Setter Property='Padding' Value='10,5'/><Setter Property='MinHeight' Value='28'/><Setter Property='Margin' Value='0,0,6,0'/><Setter Property='Template'><Setter.Value><ControlTemplate TargetType='Button'><Border x:Name='box' Background='{TemplateBinding Background}' BorderBrush='{TemplateBinding BorderBrush}' BorderThickness='{TemplateBinding BorderThickness}' CornerRadius='4' Padding='{TemplateBinding Padding}'><ContentPresenter HorizontalAlignment='Center' VerticalAlignment='Center'/></Border><ControlTemplate.Triggers><Trigger Property='IsMouseOver' Value='True'><Setter TargetName='box' Property='Background' Value='{DynamicResource Hover}'/></Trigger><Trigger Property='IsKeyboardFocused' Value='True'><Setter TargetName='box' Property='BorderBrush' Value='{DynamicResource Accent}'/></Trigger><Trigger Property='IsPressed' Value='True'><Setter TargetName='box' Property='Background' Value='{DynamicResource Selected}'/></Trigger><Trigger Property='IsEnabled' Value='False'><Setter Property='Opacity' Value='0.45'/></Trigger></ControlTemplate.Triggers></ControlTemplate></Setter.Value></Setter></Style>
 <Style TargetType='TextBox'><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='Background' Value='{DynamicResource Input}'/><Setter Property='BorderBrush' Value='{DynamicResource Line}'/><Setter Property='BorderThickness' Value='1'/><Setter Property='Padding' Value='7,5'/><Setter Property='MinHeight' Value='28'/><Setter Property='VerticalContentAlignment' Value='Center'/><Setter Property='SelectionBrush' Value='{DynamicResource Selected}'/><Setter Property='Template'><Setter.Value><ControlTemplate TargetType='TextBox'><Border x:Name='box' Background='{TemplateBinding Background}' BorderBrush='{TemplateBinding BorderBrush}' BorderThickness='{TemplateBinding BorderThickness}' CornerRadius='4'><ScrollViewer x:Name='PART_ContentHost' Margin='{TemplateBinding Padding}'/></Border><ControlTemplate.Triggers><Trigger Property='IsKeyboardFocused' Value='True'><Setter TargetName='box' Property='BorderBrush' Value='{DynamicResource Accent}'/></Trigger></ControlTemplate.Triggers></ControlTemplate></Setter.Value></Setter></Style>
 <Style TargetType='CheckBox'><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='VerticalAlignment' Value='Center'/><Setter Property='Margin' Value='0,4,0,4'/></Style>
 <Style TargetType='ComboBox'><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='Background' Value='{DynamicResource Input}'/><Setter Property='BorderBrush' Value='{DynamicResource Line}'/><Setter Property='MinHeight' Value='28'/><Setter Property='Padding' Value='6,3'/><Setter Property='Template'><Setter.Value><ControlTemplate TargetType='ComboBox'><Grid><ToggleButton Focusable='False' Background='{TemplateBinding Background}' BorderBrush='{TemplateBinding BorderBrush}' IsChecked='{Binding IsDropDownOpen,RelativeSource={RelativeSource TemplatedParent},Mode=TwoWay}'><ToggleButton.Template><ControlTemplate TargetType='ToggleButton'><Border Background='{TemplateBinding Background}' BorderBrush='{TemplateBinding BorderBrush}' BorderThickness='1' CornerRadius='4'><TextBlock Text='⌄' HorizontalAlignment='Right' Margin='0,0,8,0'/></Border></ControlTemplate></ToggleButton.Template></ToggleButton><ContentPresenter Content='{TemplateBinding SelectionBoxItem}' ContentTemplate='{TemplateBinding SelectionBoxItemTemplate}' IsHitTestVisible='False' Margin='8,3,24,3' VerticalAlignment='Center'/><Popup IsOpen='{TemplateBinding IsDropDownOpen}' Placement='Bottom' AllowsTransparency='True'><Border Background='{DynamicResource Panel}' BorderBrush='{DynamicResource Line}' BorderThickness='1' MinWidth='{Binding ActualWidth,RelativeSource={RelativeSource TemplatedParent}}' MaxHeight='320'><ScrollViewer><ItemsPresenter/></ScrollViewer></Border></Popup></Grid></ControlTemplate></Setter.Value></Setter></Style>
 <Style TargetType='ComboBoxItem'><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='Padding' Value='8,6'/><Setter Property='Background' Value='{DynamicResource Panel}'/><Style.Triggers><Trigger Property='IsHighlighted' Value='True'><Setter Property='Background' Value='{DynamicResource Selected}'/></Trigger></Style.Triggers></Style>
 <Style TargetType='Menu'><Setter Property='Background' Value='{DynamicResource Panel}'/><Setter Property='Foreground' Value='{DynamicResource Ink}'/></Style>
 <Style TargetType='MenuItem'><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='Background' Value='{DynamicResource Panel}'/><Setter Property='Padding' Value='8,3'/></Style>
 <Style TargetType='TabControl'><Setter Property='Background' Value='{DynamicResource Surface}'/><Setter Property='BorderBrush' Value='{DynamicResource Line}'/></Style>
 <Style TargetType='TabItem'><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='Padding' Value='14,8'/><Setter Property='Template'><Setter.Value><ControlTemplate TargetType='TabItem'><Border x:Name='box' CornerRadius='4,4,0,0' Background='{DynamicResource Panel}' Padding='{TemplateBinding Padding}' Margin='0,0,3,0'><ContentPresenter ContentSource='Header'/></Border><ControlTemplate.Triggers><Trigger Property='IsSelected' Value='True'><Setter TargetName='box' Property='Background' Value='{DynamicResource Selected}'/></Trigger><Trigger Property='IsKeyboardFocused' Value='True'><Setter TargetName='box' Property='BorderThickness' Value='1'/><Setter TargetName='box' Property='BorderBrush' Value='{DynamicResource Accent}'/></Trigger></ControlTemplate.Triggers></ControlTemplate></Setter.Value></Setter></Style>
 <Style TargetType='DataGrid'><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='Background' Value='{DynamicResource Surface}'/><Setter Property='RowBackground' Value='{DynamicResource Surface}'/><Setter Property='AlternatingRowBackground' Value='{DynamicResource Input}'/><Setter Property='BorderBrush' Value='{DynamicResource Line}'/><Setter Property='GridLinesVisibility' Value='Horizontal'/><Setter Property='HorizontalGridLinesBrush' Value='{DynamicResource Line}'/><Setter Property='RowHeaderWidth' Value='0'/><Setter Property='AutoGenerateColumns' Value='False'/><Setter Property='IsReadOnly' Value='True'/><Setter Property='CanUserAddRows' Value='False'/><Setter Property='EnableRowVirtualization' Value='True'/><Setter Property='EnableColumnVirtualization' Value='True'/><Setter Property='RowHeight' Value='28'/></Style>
 <Style TargetType='DataGridColumnHeader'><Setter Property='Background' Value='{DynamicResource Panel}'/><Setter Property='Foreground' Value='{DynamicResource Muted}'/><Setter Property='Padding' Value='8,6'/><Setter Property='BorderBrush' Value='{DynamicResource Line}'/></Style>
 <Style TargetType='DataGridCell'><Setter Property='Padding' Value='6,2'/><Setter Property='BorderThickness' Value='0'/><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Style.Triggers><Trigger Property='IsSelected' Value='True'><Setter Property='Background' Value='{DynamicResource Selected}'/></Trigger></Style.Triggers></Style>
 <Style TargetType='ScrollBar'><Setter Property='Width' Value='12'/><Setter Property='Background' Value='{DynamicResource Panel}'/><Setter Property='Foreground' Value='{DynamicResource Muted}'/><Setter Property='Template'><Setter.Value><ControlTemplate TargetType='ScrollBar'><Grid Background='{TemplateBinding Background}'><Track x:Name='PART_Track' Orientation='{TemplateBinding Orientation}' IsDirectionReversed='True'><Track.Thumb><Thumb><Thumb.Template><ControlTemplate TargetType='Thumb'><Border Background='{DynamicResource Line}' CornerRadius='5' Margin='3,2'/></ControlTemplate></Thumb.Template></Thumb></Track.Thumb><Track.DecreaseRepeatButton><RepeatButton x:Name='pageBefore' Command='ScrollBar.PageUpCommand' Opacity='0'/></Track.DecreaseRepeatButton><Track.IncreaseRepeatButton><RepeatButton x:Name='pageAfter' Command='ScrollBar.PageDownCommand' Opacity='0'/></Track.IncreaseRepeatButton></Track></Grid><ControlTemplate.Triggers><Trigger Property='Orientation' Value='Horizontal'><Setter TargetName='PART_Track' Property='IsDirectionReversed' Value='False'/><Setter TargetName='pageBefore' Property='Command' Value='ScrollBar.PageLeftCommand'/><Setter TargetName='pageAfter' Property='Command' Value='ScrollBar.PageRightCommand'/></Trigger></ControlTemplate.Triggers></ControlTemplate></Setter.Value></Setter><Style.Triggers><Trigger Property='Orientation' Value='Horizontal'><Setter Property='Width' Value='Auto'/><Setter Property='Height' Value='12'/></Trigger></Style.Triggers></Style>
 <Style TargetType='ProgressBar'><Setter Property='Template'><Setter.Value><ControlTemplate TargetType='ProgressBar'><Grid ClipToBounds='True'><Border x:Name='PART_Track' Background='{DynamicResource Line}' CornerRadius='3'/><Border x:Name='PART_Indicator' Background='{DynamicResource Accent}' HorizontalAlignment='Left' CornerRadius='3'/></Grid></ControlTemplate></Setter.Value></Setter></Style>
 <Style TargetType='ToolTip'><Setter Property='Background' Value='{DynamicResource Panel}'/><Setter Property='Foreground' Value='{DynamicResource Ink}'/><Setter Property='BorderBrush' Value='{DynamicResource Line}'/></Style>
</ResourceDictionary>"));
        }
        public static void Resource(FrameworkElement e,DependencyProperty p,string key)=>e.SetResourceReference(p,key);
        public static TextBlock Text(string text,bool muted=false){var t=new TextBlock {Text=text,TextWrapping=TextWrapping.Wrap,Margin=new Thickness(0,3,0,3)};Resource(t,TextBlock.ForegroundProperty,muted?"Muted":"Ink");return t;}
        public static TextBox Input(string label,string value="") {var b=new TextBox {Text=value};AutomationProperties.SetName(b,label);return b;}
        public static Button Button(string text,Action action,string tone=null)
        {
            var b=new Button {Content=text,ToolTip=text};AutomationProperties.SetName(b,text);if(tone!=null)Resource(b,Control.ForegroundProperty,tone);b.Click+=(s,e)=>action();return b;
        }
        // Exact paths from workbench/WbIcon.vue (24 unit registry), kept engine/browser independent.
        private static readonly Dictionary<string,string> Glyphs=new Dictionary<string,string> {
            {"folder","M3,6 L9,6 11,8 21,8 21,19 3,19 3,6 M3,10 L21,10"},{"save","M4,3 L17,3 21,7 21,21 4,21 4,3 M8,3 L8,9 16,9 16,3 M8,21 L8,14 17,14 17,21"},
            {"play","M7,4 L20,12 7,20 7,4"},{"stop","M6,6 L18,6 18,18 6,18 6,6"},{"pause","M8,5 L8,19 M16,5 L16,19"},{"chart","M4,3 L4,20 21,20 M7,15 L11,10 15,13 21,5"},{"sensor","M3,7 L15,7 15,17 3,17 3,7 M15,10 L21,7 21,17 15,14"},
            {"settings","M5,5 L5,19 M12,5 L12,19 M19,5 L19,19 M7,9 A2,2 0 1 1 3,9 A2,2 0 1 1 7,9 M14,15 A2,2 0 1 1 10,15 A2,2 0 1 1 14,15 M21,8 A2,2 0 1 1 17,8 A2,2 0 1 1 21,8"},
            {"table","M3,4 L21,4 21,20 3,20 3,4 M3,9 L21,9 M3,14.5 L21,14.5 M10,4 L10,20"},{"moon","M13,3 L9,4 5,7 3,12 5,18 10,21 16,20 20,16 21,12 17,14 12,12 10,8 11,5 13,3"}
        };
        public static Button Icon(string kind,string hint,Action action,string tone="Accent")
        {
            var path=new Path {Data=Geometry.Parse(Glyphs[kind]),Width=18,Height=18,Stretch=Stretch.Uniform,StrokeThickness=1.6,StrokeLineJoin=PenLineJoin.Round,StrokeStartLineCap=PenLineCap.Round,StrokeEndLineCap=PenLineCap.Round};Resource(path,Shape.StrokeProperty,tone);
            var b=Button(hint,action);b.Content=path;b.Width=30;b.Height=28;b.Padding=new Thickness(5);return b;
        }
    }
}
