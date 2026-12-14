using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;

namespace OceanSim.ControlLab.Ui
{
    internal sealed class GuidanceWindow : ToolWindow
    {
        private readonly StackPanel form = new StackPanel();
        private readonly Dictionary<string, TextBox> fields = new Dictionary<string, TextBox>();
        private readonly Dictionary<string, object> seed;
        private readonly bool reference;
        private readonly CheckBox keepDepth = new CheckBox { Content = "以俯仰保持深度" };
        private readonly ComboBox end = new ComboBox();
        private TextBox points;

        public GuidanceWindow(Window owner, string kind, string json, bool reference, Func<string, Task> save)
            : base(owner, ChannelGuidance.Title(kind) + (reference ? " · 在线参考" : " · 导引设置"), 500, 620)
        {
            this.reference = reference;
            seed = Json.Parse(json);
            var footer = new StackPanel { Margin = new Thickness(0, 8, 0, 0) };
            DockPanel.SetDock(footer, Dock.Bottom);
            Body.Children.Add(footer);
            var error = Theme.Text("", true);
            error.TextWrapping = TextWrapping.Wrap;
            footer.Children.Add(error);
            var submit = Theme.Button(reference ? "提交参考" : "应用设置", async () =>
            {
                try { await save(Collect(kind)); PermitClose = true; Close(); }
                catch (Exception ex) { error.Text = ex.Message; }
            }, "Accent");
            footer.Children.Add(submit);
            Body.Children.Add(new ScrollViewer { Content = form, VerticalScrollBarVisibility = ScrollBarVisibility.Auto });
            if (!reference) Number("everySteps", "导引间隔（物理步）");
            Number("surgeSpeedMps", "前进速度（m/s）");
            if (kind == "los-path")
            {
                points = Theme.Input("航点北东坐标");
                points.AcceptsReturn = true;
                points.MinHeight = 80;
                points.Text = string.Join(Environment.NewLine, Json.Array(seed["waypointsNeM"]).Select(p =>
                    string.Join("   ", Json.Vector(p, 2).Select(v => v.ToString("R", CultureInfo.InvariantCulture)))));
                Add("航点（每行北、东坐标，单位 m）", points);
                if (!reference)
                {
                    Number("lookaheadM", "前视距离（m）");
                    Number("acceptanceM", "到达半径（m）");
                    Number("integralGain", "积分增益（选填）");
                    Number("integralLimit", "积分上限（选填）");
                    end.Items.Add("停止前进");
                    end.Items.Add("沿最后一段继续");
                    end.SelectedIndex = Json.Text(seed,"endBehavior") == "continue-last-leg" ? 1 : 0;
                    Add("到达终点", end);
                    keepDepth.IsChecked = Json.Flag(seed,"depthKeeping");
                    form.Children.Add(keepDepth);
                }
            }
            if (kind == "depth-pitch" || !reference || seed.ContainsKey("targetDepthM"))
            {
                Number("targetDepthM", "目标深度（m）");
                if (!reference) { Number("depthGain", "深度增益"); Number("maximumPitchRad", "俯仰限幅（rad）"); }
                if (kind == "los-path" && !reference)
                {
                    Action update = () => { foreach (string key in new[]{"targetDepthM","depthGain","maximumPitchRad"}) fields[key].IsEnabled = keepDepth.IsChecked == true; };
                    keepDepth.Checked += (s,e) => update();
                    keepDepth.Unchecked += (s,e) => update();
                    update();
                }
            }
        }

        private void Add(string title, Control control)
        {
            var label = Theme.Text(title, true);
            label.Margin = new Thickness(0,8,0,3);
            form.Children.Add(label);
            form.Children.Add(control);
        }

        private void Number(string key, string title)
        {
            var box = Theme.Input(title, seed.ContainsKey(key) ? Json.Value(seed[key]) : "");
            fields.Add(key, box);
            Add(title, box);
        }

        private string Collect(string kind)
        {
            var value = new Dictionary<string, object>();
            if (!reference) value["kind"] = kind;
            foreach (var pair in fields)
            {
                if (!pair.Value.IsEnabled) continue;
                string text = pair.Value.Text.Trim();
                if (text.Length == 0 && (pair.Key == "integralGain" || pair.Key == "integralLimit")) continue;
                if (!double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out double number)
                    || double.IsInfinity(number) || double.IsNaN(number)) throw new ArgumentException("请填写有效的数值。");
                value.Add(pair.Key, number);
            }
            if (points != null)
            {
                value["waypointsNeM"] = points.Text.Split(new[]{'\r','\n'}, StringSplitOptions.RemoveEmptyEntries)
                    .Select(line => {
                        string[] tokens = line.Trim().Split(new[]{' ', '\t', ',', '，'}, StringSplitOptions.RemoveEmptyEntries);
                        if (tokens.Length != 2) throw new ArgumentException("每个航点应有北、东两个坐标。");
                        return tokens.Select(t => double.Parse(t, NumberStyles.Float, CultureInfo.InvariantCulture)).ToArray();
                    }).ToArray();
                if (!reference)
                {
                    value["endBehavior"] = end.SelectedIndex == 1 ? "continue-last-leg" : "stop-surge";
                    value["depthKeeping"] = keepDepth.IsChecked == true;
                }
            }
            return Json.Encode(value);
        }
    }
}
