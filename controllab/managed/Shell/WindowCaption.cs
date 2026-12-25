using System;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Automation;
using System.Windows.Media;
using System.Windows.Shapes;
using System.Windows.Shell;

namespace OceanSim.DesktopShell
{
    // Native WPF chrome keeps resize, caption drag/double-click and system keyboard behavior.
    // WebView content remains opaque and GPU accelerated; no transparent-window workaround.
    internal sealed class WindowCaption
    {
        private readonly Window window;
        private readonly Border frame;
        private readonly Grid header;
        private readonly TextBlock title, subtitle;
        private readonly StackPanel menuStrip = new StackPanel { Orientation = Orientation.Horizontal, VerticalAlignment = VerticalAlignment.Center };
        private string menuLabels = "";
        public Action<bool> MenuVisibility { get; set; }   // property: the control lab compiles this file without the shell that sets it (CS0649)
        public void SetMenus(string labels, Action<string, double> picked)
        {
            if (menuLabels != labels)
            {
                menuLabels = labels;
                openMenu = null;
                menuStrip.Children.Clear();
                foreach (string label in labels.Split(new[]{'\n'}, StringSplitOptions.RemoveEmptyEntries))
                {
                    var button = MenuButton(label);
                    button.Click += (s,e) => { SetOpenMenu(openMenu == button ? null : button); picked(label, button.TranslatePoint(new Point(0,0),root).X); };
                    // Esc 在标题栏按钮上：用同一条 caption-open 让界面收起下拉（界面按同名再点即关闭）
                    button.PreviewKeyDown += (s,e) => { if (e.Key == System.Windows.Input.Key.Escape && openMenu == button) { SetOpenMenu(null); picked(label, button.TranslatePoint(new Point(0,0),root).X); e.Handled = true; } };
                    menuStrip.Children.Add(button);
                }
            }
            subtitle.Visibility = labels.Length == 0 ? Visibility.Visible : Visibility.Collapsed;
            MenuVisibility?.Invoke(!fullScreen && labels.Length > 0);
        }
        // 标题栏菜单项（BUG #1867）：自绘模板，不用系统默认按钮外观（悬停/按下时是浅蓝底，配浅色字看不清）。
        // 悬停与"下拉已打开"都用主题的标题栏悬停色 + 标题栏文字色；键盘聚焦才显示强调色描边，不画系统虚线焦点框。
        // 下拉由界面画：点开时先高亮，之后以界面回报的"当前打开项"（caption-menus 的 arg）为准，下拉收起即取消；窗口失活也取消。
        // 不按键盘焦点判断——点开后焦点要交给界面（键盘操作下拉），按焦点会一点开就把高亮清掉。
        private Button openMenu;
        /// <summary>界面回报的当前打开项（空为都已收起），按标签找到对应按钮高亮。</summary>
        public void ShowOpenMenu(string label)
        {
            Button match = null;
            if (!string.IsNullOrEmpty(label)) foreach (Button b in menuStrip.Children) if ((string)b.Content == label) match = b;
            SetOpenMenu(match);
        }
        // 正文字号（#1869 字阶：正文 = 界面字号设置，默认 12），标题栏标题、菜单和"有新版本"提示共用
        private double fontSize = 12;
        private Button MenuButton(string label)
        {
            var button = new Button { Content = label, Foreground = foreground, Background = Brushes.Transparent, BorderBrush = Brushes.Transparent, BorderThickness = new Thickness(0), Padding = new Thickness(7,2,7,2), MinHeight = 26, FontSize = fontSize, FocusVisualStyle = null };
            AutomationProperties.SetAutomationId(button, "oceansim.menu." + label);
            AutomationProperties.SetName(button, label);
            WindowChrome.SetIsHitTestVisibleInChrome(button, true);
            var border = new FrameworkElementFactory(typeof(Border));
            border.SetBinding(Border.BackgroundProperty,new System.Windows.Data.Binding("Background") { RelativeSource = new System.Windows.Data.RelativeSource(System.Windows.Data.RelativeSourceMode.TemplatedParent) });
            border.SetBinding(Border.BorderBrushProperty,new System.Windows.Data.Binding("BorderBrush") { RelativeSource = new System.Windows.Data.RelativeSource(System.Windows.Data.RelativeSourceMode.TemplatedParent) });
            border.SetValue(Border.BorderThicknessProperty,new Thickness(1));
            border.SetValue(Border.CornerRadiusProperty,new CornerRadius(4));
            border.SetBinding(Border.PaddingProperty,new System.Windows.Data.Binding("Padding") { RelativeSource = new System.Windows.Data.RelativeSource(System.Windows.Data.RelativeSourceMode.TemplatedParent) });
            var presenter = new FrameworkElementFactory(typeof(ContentPresenter));
            presenter.SetValue(FrameworkElement.HorizontalAlignmentProperty,HorizontalAlignment.Center);
            presenter.SetValue(FrameworkElement.VerticalAlignmentProperty,VerticalAlignment.Center);
            border.AppendChild(presenter); button.Template = new ControlTemplate(typeof(Button)) { VisualTree = border };
            button.MouseEnter += (s,e) => PaintMenu(button);
            button.MouseLeave += (s,e) => PaintMenu(button);
            button.IsKeyboardFocusedChanged += (s,e) => PaintMenu(button);
            return button;
        }
        private void PaintMenu(Button button)
        {
            button.Foreground = foreground;
            button.Background = button.IsMouseOver || openMenu == button ? hover : Brushes.Transparent;
            bool keyboard = button.IsKeyboardFocused && System.Windows.Input.InputManager.Current.MostRecentInputDevice is System.Windows.Input.KeyboardDevice;
            button.BorderBrush = keyboard ? ColorBrush("#5AA2FF") : Brushes.Transparent;
        }
        private void SetOpenMenu(Button button)
        {
            var previous = openMenu; openMenu = button;
            if (previous != null) PaintMenu(previous);
            if (button != null) PaintMenu(button);
        }
        private readonly Button minimize, maximize, close;
        // 有新版本时出现在窗口按钮左边的提示（ADR-0113），点开即升级对话框
        private readonly Button update;
        private Action updateClick;
        private readonly Path maximizeGlyph;
        private readonly Grid root;
        // 真全屏（F11）：铺满整个显示器、隐藏标题栏；退出时按进入前的窗口位置（含最大化与还原尺寸）恢复
        private bool fullScreen;
        private ScreenPlacement.WindowPlacementData? beforeFullScreen;
        public bool FullScreen => fullScreen;
        private Brush foreground = ColorBrush("#E4EDF4"), hover = ColorBrush("#1A2C3B");
        public void SetActivity(string value){subtitle.Text="  /  "+value;}
        /// <summary>独立窗口用：标题取页面标题，不带"/ 海洋应用"副标题。</summary>
        /// <summary>显示/隐藏"有新版本"提示；text 为空即隐藏。</summary>
        public void SetUpdateNotice(string text, string tip, Action onClick)
        {
            updateClick = onClick;
            update.Content = text; update.ToolTip = tip; AutomationProperties.SetName(update, text ?? "");
            update.Visibility = string.IsNullOrEmpty(text) ? Visibility.Collapsed : Visibility.Visible;
        }
        public void SetTitle(string value){title.Text=string.IsNullOrWhiteSpace(value)?"海洋智能装备仿真平台":value;subtitle.Text="";}
        /// <summary>当前标题栏配色（背景、文字、悬停），新开的独立窗口沿用。</summary>
        public string[] Theme { get; private set; } = { "#0C1720", "#E4EDF4", "#1A2C3B", "12" };

        public WindowCaption(Window target, FrameworkElement content)
        {
            window = target;
            window.WindowStyle = WindowStyle.None;
            window.ResizeMode = ResizeMode.CanResize;
            window.UseLayoutRounding = true;
            WindowChrome.SetWindowChrome(window, Chrome(false));
            root = new Grid();
            root.RowDefinitions.Add(new RowDefinition { Height = new GridLength(36) });
            root.RowDefinitions.Add(new RowDefinition { Height = new GridLength(1, GridUnitType.Star) });
            header = new Grid { Background = ColorBrush("#0C1720") };
            header.ColumnDefinitions.Add(new ColumnDefinition());
            header.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
            var brand = new StackPanel { Orientation = Orientation.Horizontal, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(13,0,0,0) };
            var emblem = new Border { Width = 20, Height = 20, CornerRadius = new CornerRadius(5), Background = ColorBrush("#1F6BE0"), Margin = new Thickness(0,0,9,0) };
            emblem.Child = new Path { Data = Geometry.Parse("M2,5 C4,1 7,9 10,5 M2,9 C4,5 7,13 10,9"), Stroke = Brushes.White, StrokeThickness = 1.3, Width = 12, Height = 14, Stretch = Stretch.None, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center };
            brand.Children.Add(emblem);
            title = new TextBlock { Text = "海洋智能装备仿真平台", FontSize = fontSize, FontWeight = FontWeights.SemiBold, VerticalAlignment = VerticalAlignment.Center };
            subtitle = new TextBlock { Text = "  /  海洋应用", FontSize = fontSize, VerticalAlignment = VerticalAlignment.Center };
            brand.Children.Add(title); brand.Children.Add(subtitle); menuStrip.Margin = new Thickness(14,0,0,0); brand.Children.Add(menuStrip); header.Children.Add(brand);
            var buttons = new StackPanel { Orientation = Orientation.Horizontal, Margin = new Thickness(0,0,5,0) };
            Grid.SetColumn(buttons,1); header.Children.Add(buttons);
            minimize = CaptionButton("最小化", "M3,8.5 L11,8.5", false);
            maximize = CaptionButton("最大化", "M3.5,3.5 L11.5,3.5 11.5,11.5 3.5,11.5 Z", false);
            maximizeGlyph = (Path)maximize.Content;
            close = CaptionButton("关闭", "M4,4 L11,11 M11,4 L4,11", true);
            minimize.Click += (s,e) => SystemCommands.MinimizeWindow(window);
            maximize.Click += (s,e) => { if (window.WindowState == WindowState.Maximized) SystemCommands.RestoreWindow(window); else SystemCommands.MaximizeWindow(window); };
            close.Click += (s,e) => window.Close(); // Existing active-run confirmation stays in ShellWindow.OnClosing.
            update = new Button { Height = 24, Padding = new Thickness(10,0,10,0), Margin = new Thickness(0,6,8,6), BorderThickness = new Thickness(0), FontSize = fontSize,
                Foreground = Brushes.White, Background = ColorBrush("#1F6BE0"), Visibility = Visibility.Collapsed, Cursor = System.Windows.Input.Cursors.Hand };
            WindowChrome.SetIsHitTestVisibleInChrome(update,true);
            var pill = new FrameworkElementFactory(typeof(Border));
            pill.SetBinding(Border.BackgroundProperty,new System.Windows.Data.Binding("Background") { RelativeSource = new System.Windows.Data.RelativeSource(System.Windows.Data.RelativeSourceMode.TemplatedParent) });
            pill.SetValue(Border.CornerRadiusProperty,new CornerRadius(12));
            pill.SetBinding(Border.PaddingProperty,new System.Windows.Data.Binding("Padding") { RelativeSource = new System.Windows.Data.RelativeSource(System.Windows.Data.RelativeSourceMode.TemplatedParent) });
            var pillText = new FrameworkElementFactory(typeof(ContentPresenter));
            pillText.SetValue(FrameworkElement.VerticalAlignmentProperty,VerticalAlignment.Center);
            pill.AppendChild(pillText); update.Template = new ControlTemplate(typeof(Button)) { VisualTree = pill };
            update.MouseEnter += (s,e) => update.Opacity = .88; update.MouseLeave += (s,e) => update.Opacity = 1;
            update.Click += (s,e) => updateClick?.Invoke();
            buttons.Children.Add(update);
            buttons.Children.Add(minimize); buttons.Children.Add(maximize); buttons.Children.Add(close);
            root.Children.Add(header); Grid.SetRow(content,1); root.Children.Add(content);
            frame = new Border { BorderThickness = new Thickness(1), BorderBrush = ColorBrush("#1A2C3B"), Background = header.Background, Child = root };
            window.Content = frame;
            window.StateChanged += (s,e) => UpdateWindowState();
            window.Activated += (s,e) => { title.Opacity = 1; subtitle.Opacity = .72; };
            window.Deactivated += (s,e) => { title.Opacity = .65; subtitle.Opacity = .5; SetOpenMenu(null); };
            ApplyTheme("#0C1720", "#E4EDF4", "#1A2C3B");
            UpdateWindowState();
        }

        private static WindowChrome Chrome(bool full) => new WindowChrome {
            CaptionHeight = full ? 0 : 36, ResizeBorderThickness = new Thickness(full ? 0 : 6),
            GlassFrameThickness = new Thickness(0), CornerRadius = new CornerRadius(0),
            UseAeroCaptionButtons = false
        };

        public void ToggleFullScreen()
        {
            var handle = new System.Windows.Interop.WindowInteropHelper(window).Handle;
            if (handle == IntPtr.Zero) return;
            if (!fullScreen)
            {
                beforeFullScreen = ScreenPlacement.SavePlacement(handle);
                var monitor = ScreenPlacement.MonitorOf(handle);
                fullScreen = true;
                if (window.WindowState != WindowState.Normal) window.WindowState = WindowState.Normal;
                WindowChrome.SetWindowChrome(window, Chrome(true));
                root.RowDefinitions[0].Height = new GridLength(0);
                frame.BorderThickness = new Thickness(0); frame.Margin = new Thickness(0);
                ScreenPlacement.Cover(handle, monitor);
            }
            else
            {
                fullScreen = false;
                WindowChrome.SetWindowChrome(window, Chrome(false));
                root.RowDefinitions[0].Height = new GridLength(36);
                ScreenPlacement.RestorePlacement(handle, beforeFullScreen);
                UpdateWindowState();
            }
            MenuVisibility?.Invoke(!fullScreen && menuLabels.Length > 0);
        }

        private static Brush ColorBrush(string color)
        {
            var brush = (SolidColorBrush)new BrushConverter().ConvertFromString(color);
            brush.Freeze(); return brush;
        }
        private Button CaptionButton(string label, string geometry, bool danger)
        {
            var glyph = new Path { Data = Geometry.Parse(geometry), Width = 15, Height = 15, StrokeThickness = 1.15, Stretch = Stretch.None, StrokeStartLineCap = PenLineCap.Round, StrokeEndLineCap = PenLineCap.Round, StrokeLineJoin = PenLineJoin.Round };
            var button = new Button { Width = 42, Height = 36, Padding = new Thickness(0), BorderThickness = new Thickness(0), BorderBrush = Brushes.Transparent, Background = Brushes.Transparent, Foreground = foreground, Content = glyph, ToolTip = label };
            AutomationProperties.SetName(button,label);
            WindowChrome.SetIsHitTestVisibleInChrome(button,true);
            var border = new FrameworkElementFactory(typeof(Border));
            border.SetBinding(Border.BackgroundProperty,new System.Windows.Data.Binding("Background") { RelativeSource = new System.Windows.Data.RelativeSource(System.Windows.Data.RelativeSourceMode.TemplatedParent) });
            border.SetValue(Border.BorderThicknessProperty,new Thickness(1));
            border.SetValue(Border.CornerRadiusProperty,new CornerRadius(5));
            border.SetValue(FrameworkElement.MarginProperty,new Thickness(3,4,3,4));
            border.SetBinding(Border.BorderBrushProperty,new System.Windows.Data.Binding("BorderBrush") { RelativeSource = new System.Windows.Data.RelativeSource(System.Windows.Data.RelativeSourceMode.TemplatedParent) });
            var presenter = new FrameworkElementFactory(typeof(ContentPresenter));
            presenter.SetValue(FrameworkElement.HorizontalAlignmentProperty,HorizontalAlignment.Center);
            presenter.SetValue(FrameworkElement.VerticalAlignmentProperty,VerticalAlignment.Center);
            border.AppendChild(presenter); button.Template = new ControlTemplate(typeof(Button)) { VisualTree = border };
            button.PreviewMouseLeftButtonDown += (s,e) => { button.Opacity = .72; };
            button.PreviewMouseLeftButtonUp += (s,e) => { button.Opacity = 1; };
            button.LostMouseCapture += (s,e) => { button.Opacity = 1; };
            button.MouseEnter += (s,e) => { button.Background = danger ? ColorBrush("#C64146") : hover; glyph.Stroke = danger ? Brushes.White : foreground; };
            button.MouseLeave += (s,e) => { button.Opacity = 1; button.Background = Brushes.Transparent; glyph.Stroke = foreground; };
            button.IsKeyboardFocusedChanged += (s,e) => button.BorderBrush = button.IsKeyboardFocused ? ColorBrush("#5AA2FF") : Brushes.Transparent;
            return button;
        }
        private void UpdateWindowState()
        {
            if (fullScreen) return;
            bool expanded = window.WindowState == WindowState.Maximized;
            string label = expanded ? "还原" : "最大化";
            maximize.ToolTip = label; AutomationProperties.SetName(maximize,label);
            maximizeGlyph.Data = Geometry.Parse(expanded ? "M5.5,5.5 L5.5,2.5 12.5,2.5 12.5,9.5 9.5,9.5 M2.5,5.5 L9.5,5.5 9.5,12.5 2.5,12.5 Z" : "M3.5,3.5 L11.5,3.5 11.5,11.5 3.5,11.5 Z");
            frame.BorderThickness = new Thickness(expanded ? 0 : 1);
            // 最大化时系统把无边框窗口放到工作区外一圈（BUG #1648 同类）：内容按实际超出量内缩，标题栏与边缘不被裁掉
            frame.Margin = new Thickness(0);
            if (expanded) window.Dispatcher.BeginInvoke(new Action(() => { if (window.WindowState == WindowState.Maximized) frame.Margin = WindowPlacement.MaximizedInset(window); }), System.Windows.Threading.DispatcherPriority.Loaded);
        }
        public void ApplyTheme(string background, string ink, string hoverColor, double bodyFontSize = 0)
        {
            if (!ValidColor(background) || !ValidColor(ink) || !ValidColor(hoverColor)) return;
            if (bodyFontSize >= 10 && bodyFontSize <= 18)
            {
                fontSize = bodyFontSize;
                title.FontSize = subtitle.FontSize = update.FontSize = fontSize;
                foreach (Button b in menuStrip.Children) b.FontSize = fontSize;
            }
            Theme = new[] { background, ink, hoverColor, fontSize.ToString(System.Globalization.CultureInfo.InvariantCulture) };
            header.Background = ColorBrush(background); frame.Background = header.Background;
            foreground = ColorBrush(ink); hover = ColorBrush(hoverColor);
            foreach (Button b in menuStrip.Children) PaintMenu(b);
            title.Foreground = foreground; subtitle.Foreground = foreground;
            foreach (var button in new[] { minimize, maximize, close }) { button.Foreground = foreground; ((Path)button.Content).Stroke = foreground; }
        }
        private static bool ValidColor(string value) => value != null && System.Text.RegularExpressions.Regex.IsMatch(value,"^#[0-9A-Fa-f]{6}$");
    }
}
