using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using HelixToolkit.Wpf;
using Microsoft.Win32;
using Forms = System.Windows.Forms;

namespace MulCamPointMerge
{
    /// <summary>
    /// 管理离线检测窗口的路径、图片选择与参数覆盖，后台执行计算，主线程呈现原图、激光、点云、融合截面和截面激光融合结果。
    /// 参数和结果只在当前窗口使用，原产品参数、标定和采集文件保持只读。
    /// </summary>
    public partial class MainWindow : Window
    {
        /// <summary>当前匹配请求的版本，输入变动和启动检测时递增，用于拒收过时结果。</summary>
        private int cameraMatchVersion;
        /// <summary>当前 Cam1 输入仍需匹配。手动填写 Cam2 或匹配成功时清除。</summary>
        private bool cameraMatchPending;

        /// <summary>建立窗口并预填 P131 样本及截面坐标读数。帧号可独立修改，也可按 Cam1 拍摄时间匹配。</summary>
        /// <param name="runtime">GB 软件的 x64 Debug 运行目录，用于填写产品文件和标定路径。</param>
        /// <remarks>在界面线程创建窗口，注册输入匹配和两种截面视图的读数回调。</remarks>
        public MainWindow(string runtime)
        {
            InitializeComponent();
            ProductPath.Text = Path.Combine(runtime, "Data", "Project", "4", "CutSet.xml");
            CalibrationPath.Text = Path.Combine(runtime, "Data", "CamSet", "迈德威视_kuka");
            DataPath.Text = @"E:\data\GB\P07260057-aian\mulCamTest\mulCamTestData_20261208_2\2026-12-08 15_18_10 P131 OK";
            PlaneView.CoordinatesChanged += text => PointReadout.Text = text;
            LaserFusionView.CoordinatesChanged += text => FusedPointReadout.Text = text;
            PlaneView.MeasurementChanged += text => MeasurementReadout.Text = text;
            Id1.TextChanged += ScheduleAutomaticMatch;
            SectionId.TextChanged += ScheduleAutomaticMatch;
            DataPath.TextChanged += ScheduleAutomaticMatch;
            Id2.TextChanged += CancelAutomaticMatch;
            AutoMatchCamera.Checked += ScheduleAutomaticMatch;
            AutoMatchCamera.Unchecked += CancelAutomaticMatch;
        }

        /// <summary>打开文件选择器，并用所选 GB 产品设置替换路径字段。</summary>
        /// <param name="sender">产品设置浏览按钮。</param>
        /// <param name="e">本次按钮点击的路由事件。</param>
        private void BrowseProduct(object sender, RoutedEventArgs e)
        {
            var dialog = new OpenFileDialog { Filter = "产品检测参数 (CutSet.xml)|CutSet.xml|XML (*.xml)|*.xml",
                FileName = "CutSet.xml" };
            if (File.Exists(ProductPath.Text)) dialog.InitialDirectory = Path.GetDirectoryName(ProductPath.Text);
            if (dialog.ShowDialog(this) == true) ProductPath.Text = dialog.FileName;
        }

        /// <summary>打开目录选择器，根据触发按钮设置相机组或采集批次路径。</summary>
        /// <param name="sender">浏览按钮。Tag 为 Calibration 时编辑相机组路径。</param>
        /// <param name="e">本次按钮点击的路由事件。</param>
        private void BrowseDirectory(object sender, RoutedEventArgs e)
        {
            TextBox target = (string)((Button)sender).Tag == "Calibration" ? CalibrationPath : DataPath;
            using (var dialog = new Forms.FolderBrowserDialog { ShowNewFolderButton = false })
            {
                if (Directory.Exists(target.Text)) dialog.SelectedPath = target.Text;
                if (dialog.ShowDialog() == Forms.DialogResult.OK) target.Text = dialog.SelectedPath;
            }
        }

        /// <summary>等待 Cam1 ID 或采集输入停止变化后自动查找 Cam2，通过版本号丢弃过时的异步结果。</summary>
        /// <param name="sender">改变的 Cam1 ID、段号、采集目录输入框，或开启自动匹配的复选框。</param>
        /// <param name="e">本次界面输入的路由事件。</param>
        /// <remarks>在界面线程登记请求，后台枚举目录。手动选择 Cam2 或立即检测时让更新后的操作接管。</remarks>
        private async void ScheduleAutomaticMatch(object sender, RoutedEventArgs e)
        {
            if (AutoMatchCamera.IsChecked != true) return;
            int version = ++cameraMatchVersion;
            cameraMatchPending = true;
            await Task.Delay(250);
            if (version != cameraMatchVersion || !cameraMatchPending || !Inputs.IsEnabled) return;
            if (!int.TryParse(SectionId.Text, NumberStyles.Integer, CultureInfo.InvariantCulture, out int section) || section < 0 ||
                !int.TryParse(Id1.Text, NumberStyles.Integer, CultureInfo.InvariantCulture, out int id) || id < 0)
                return;

            try
            {
                var match = await FindCameraMatch(DataPath.Text.Trim(), section, id);
                if (version == cameraMatchVersion && cameraMatchPending && Inputs.IsEnabled)
                    ApplyCameraMatch(id, match);
            }
            catch (Exception error)
            {
                if (version == cameraMatchVersion && cameraMatchPending && Inputs.IsEnabled)
                    Status.Text = "自动匹配失败：" + error.GetBaseException().Message;
            }
        }

        /// <summary>使正在等待或计算的自动匹配结果失效，保留当前界面中的 Cam2 ID。</summary>
        /// <param name="sender">Cam2 ID 输入框或关闭自动匹配的复选框。</param>
        /// <param name="e">本次修改的路由事件。</param>
        private void CancelAutomaticMatch(object sender, RoutedEventArgs e)
        {
            cameraMatchVersion++;
            cameraMatchPending = false;
        }

        /// <summary>根据按钮指令立即匹配当前 Cam1 帧，等待后台返回后填写 Cam2 ID。</summary>
        /// <param name="sender">匹配按钮。</param>
        /// <param name="e">本次按钮点击的路由事件。</param>
        /// <remarks>枚举目录在后台完成。若时间差相同，选择时间更早的帧。</remarks>
        private async void MatchCamera(object sender, RoutedEventArgs e)
        {
            Inputs.IsEnabled = false;
            cameraMatchVersion++;
            try
            {
                int section = ReadInteger(SectionId.Text, "段号", 0);
                int id = ReadInteger(Id1.Text, "Cam1 图片 ID", 0);
                var match = await FindCameraMatch(DataPath.Text.Trim(), section, id);
                ApplyCameraMatch(id, match);
            }
            catch (Exception error)
            {
                Status.Text = "匹配失败：" + error.GetBaseException().Message;
            }
            finally
            {
                Inputs.IsEnabled = true;
            }
        }

        /// <summary>在后台枚举两路拍摄记录，匹配与 Cam1 指定图片时间键距离最小的 Cam2 图片。</summary>
        /// <param name="directory">采集批次根目录。</param>
        /// <param name="section">从 0 开始的采集段号。</param>
        /// <param name="id">从 0 开始的 Cam1 图片 ID，须落在本路范围内。</param>
        /// <returns>完成时返回 Cam2 原始图片 ID 和相对 Cam1 的时间键差。同差取较早的一帧。</returns>
        /// <exception cref="InvalidDataException">所选 Cam1 帧超出范围，或采集图片无法建立有效编号。</exception>
        private static Task<(int Index, long KeyDelta)> FindCameraMatch(string directory, int section, int id)
        {
            return Task.Run(() =>
            {
                var first = Inspection.LoadImages(directory, section, "Cam1");
                var second = Inspection.LoadImages(directory, section, "Cam2");
                if (id >= first.Length) throw new InvalidDataException($"Cam1 图片 ID 有效范围为 0～{first.Length - 1}。");
                long time = first[id].Time;
                int index = Enumerable.Range(0, second.Length).OrderBy(i => Math.Abs(second[i].Time - time)).First();
                return (Index: index, KeyDelta: second[index].Time - time);
            });
        }

        /// <summary>在界面线程写入已匹配的 Cam2 ID 及时间键差，并结束当前匹配请求。</summary>
        /// <param name="id">该匹配对应的 Cam1 图片 ID。</param>
        /// <param name="match">最近 Cam2 图片的原始 ID 和该图片减去 Cam1 图片的时间键差。</param>
        private void ApplyCameraMatch(int id, (int Index, long KeyDelta) match)
        {
            cameraMatchPending = false;
            Id2.Text = match.Index.ToString(CultureInfo.InvariantCulture);
            Status.Text = $"Cam1 ID {id} 对应 Cam2 ID {match.Index}，Cam2 相对 Cam1 的时间键差 {match.KeyDelta}。";
        }

        /// <summary>先完成待处理的时间匹配，再读取检测输入、拟合参考相机和异常点剔除距离，后台融合完成后刷新全部视图。</summary>
        /// <param name="sender">检测按钮。</param>
        /// <param name="e">本次按钮点击的路由事件。</param>
        /// <remarks>检测期间禁用输入以防并发重入。UI 仅接收已完成的结果。</remarks>
        private async void RunClicked(object sender, RoutedEventArgs e)
        {
            Inputs.IsEnabled = false;
            cameraMatchVersion++;
            try
            {
                string product = ProductPath.Text.Trim(), group = CalibrationPath.Text.Trim(), data = DataPath.Text.Trim();
                int section = ReadInteger(SectionId.Text, "段号", 0);
                var mode = (HandEyeMode)Mode.SelectedIndex;
                // 直接按 Enter 时，输入框可能还在等待自动匹配。先补齐当前帧，避免拿上一次的 Cam2 ID 检测。
                if (cameraMatchPending)
                {
                    int id = ReadInteger(Id1.Text, "Cam1 图片 ID", 0);
                    var match = await FindCameraMatch(data, section, id);
                    ApplyCameraMatch(id, match);
                }
                double minTravel = ReadNumber(MinTravel.Text, "最小五帧位移");
                if (minTravel <= 0) throw new InvalidDataException("最小五帧位移必须大于 0 mm。");
                int referenceCamera = LaserFitCamera.SelectedIndex;
                double fitTolerance = ReadNumber(LaserFitTolerance.Text, "拟合剔除距离");
                if (fitTolerance <= 0) throw new InvalidDataException("拟合剔除距离必须大于 0 mm。");
                var options = new[]
                {
                    ReadOptions("Cam1", Id1.Text, Threshold1.Text, Width1.Text, Crop1.Text, Offset1.Text),
                    ReadOptions("Cam2", Id2.Text, Threshold2.Text, Width2.Text, Crop2.Text, Offset2.Text)
                };
                Status.Text = "正在提取激光点、重建截面并融合双路激光…";
                var result = await Task.Run(() => Inspection.Run(product, group, data, section, mode, options,
                    minTravel, referenceCamera, fitTolerance));
                Display(result, referenceCamera);
            }
            catch (Exception error)
            {
                Status.Text = "检测失败：" + error.Message;
            }
            finally
            {
                Inputs.IsEnabled = true;
            }
        }

        /// <summary>把一路界面输入转换为后台检测选项。留空的覆盖项由对应配置提供。</summary>
        /// <param name="camera">相机名称，用于错误定位。</param>
        /// <param name="id">零基图片 ID 的十进制文本。</param>
        /// <param name="threshold">可空的灰度阈值文本，范围 0～255。</param>
        /// <param name="width">可空的激光最小宽度文本，单位像素，至少为 1。</param>
        /// <param name="crop">可空的裁剪值文本，按左、上、右、下以逗号分隔，范围 0～1。</param>
        /// <param name="offset">可空的原始采集偏移，按 X、Y 以逗号分隔，单位像素，均须非负。</param>
        /// <returns>本次检测使用的一路选项，提交后在检测返回前保持不变。</returns>
        /// <exception cref="InvalidDataException">包含无法解析的数字、超出范围的值或错误的字段数。</exception>
        private static CameraOptions ReadOptions(string camera, string id, string threshold, string width, string crop, string offset)
        {
            var options = new CameraOptions { Id = ReadInteger(id, camera + " 图片 ID", 0) };
            if (!string.IsNullOrWhiteSpace(threshold))
            {
                options.Threshold = ReadNumber(threshold, camera + " 灰度阈值");
                if (options.Threshold < 0 || options.Threshold > 255)
                    throw new InvalidDataException(camera + " 灰度阈值超出 0～255。");
            }
            if (!string.IsNullOrWhiteSpace(width))
                options.MinWidth = ReadInteger(width, camera + " 激光最小宽度", 1);
            if (!string.IsNullOrWhiteSpace(crop))
            {
                string[] values = crop.Split(',', '，');
                if (values.Length != 4) throw new InvalidDataException(camera + " 裁剪需填写四个数值。");
                options.Crop = values.Select(value => ReadNumber(value, camera + " 裁剪")).ToArray();
            }
            if (!string.IsNullOrWhiteSpace(offset))
            {
                string[] values = offset.Split(',', '，');
                if (values.Length != 2) throw new InvalidDataException(camera + " 采集偏移需填写 X、Y 两个整数。");
                options.Offset = values.Select(value => ReadInteger(value, camera + " 采集偏移", 0)).ToArray();
            }
            return options;
        }

        /// <summary>读取界面整数，确保图片索引及像素参数满足各自下限。</summary>
        /// <param name="text">十进制整数文本，允许头尾空格。</param>
        /// <param name="name">用于给出错误位置的字段名。</param>
        /// <param name="minimum">包含端点的最小允许值。</param>
        /// <returns>不小于指定下限的 32 位整数。</returns>
        /// <exception cref="InvalidDataException">格式、取值或整数范围无效。</exception>
        private static int ReadInteger(string text, string name, int minimum)
        {
            if (!int.TryParse(text, NumberStyles.Integer, CultureInfo.InvariantCulture, out int value) || value < minimum)
                throw new InvalidDataException($"{name}须为不小于 {minimum} 的整数。");
            return value;
        }

        /// <summary>读取以小数点表达的有限数值，供阈值、裁剪和移动量设置使用。</summary>
        /// <param name="text">十进制数值文本。</param>
        /// <param name="name">供错误定位的字段名。</param>
        /// <returns>解析后的有限数值，各业务范围由调用方校验。</returns>
        /// <exception cref="InvalidDataException">格式无效或数值非有限。</exception>
        private static double ReadNumber(string text, string name)
        {
            if (!double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out double value) ||
                double.IsInfinity(value) || double.IsNaN(value))
                throw new InvalidDataException($"{name}须为有效数值。");
            return value;
        }

        /// <summary>刷新各检测视图、中心平面夹角、参考相机拟合直线及双路激光法向融合点。</summary>
        /// <param name="result">已从后台检测返回的完整结果，通过两路相机的顺序映射到界面。</param>
        /// <param name="referenceCamera">本次实际用于激光拟合的相机索引，0 为 Cam1，1 为 Cam2，用于图例。</param>
        /// <remarks>仅在 UI 线程调用。历史中心点显示为不同颜色和更大的标记。</remarks>
        private void Display(InspectionResult result, int referenceCamera)
        {
            var a = result.Frames[0];
            var b = result.Frames[1];
            Original1.ShowImage(a.Image);
            Original2.ShowImage(b.Image);
            Laser1.ShowImage(a.Image, a.Pixels);
            Laser2.ShowImage(b.Image, b.Pixels);
            OriginalLabel1.Text = $"Cam1　ID {a.Id}　时间键 {a.Time}";
            OriginalLabel2.Text = $"Cam2　ID {b.Id}　时间键 {b.Time}";
            LaserLabel1.Text = "Cam1　" + a.Summary;
            LaserLabel2.Text = "Cam2　" + b.Summary;

            CloudView.Children.Clear();
            AddPoints(a.Cloud, Colors.DeepSkyBlue, 2.5);
            AddPoints(b.Cloud, Colors.DarkOrange, 2.5);
            AddPoints(a.History.Select(item => item.Position), Colors.SeaGreen, 7);
            AddPoints(b.History.Select(item => item.Position), Colors.MediumOrchid, 7);
            if (CloudView.IsVisible) CloudView.ZoomExtents();

            HistoryText.Text = string.Join(Environment.NewLine, result.Frames.SelectMany((frame, camera) =>
                frame.History.Select(sample =>
                    $"Cam{camera + 1}   ID {sample.Id,5}   X {sample.Position.X,10:F3}   Y {sample.Position.Y,10:F3}   Z {sample.Position.Z,10:F3} mm")));

            var projection = result.Projection;
            PlaneView.ShowProjection(projection);
            LaserFusionView.ShowProjection(projection, showFused: true);
            LaserFitLegend.Text = projection.Laser?.Line != null ? $"╌╌ Cam{referenceCamera + 1} 拟合直线" : "";
            LaserFusionSummary.Text = projection.Laser?.Message ?? projection.Message;
            MeasureToggle.IsChecked = false;
            MeasureToggle.IsEnabled = projection.Points != null;
            ClearMeasureButton.IsEnabled = MeasureToggle.IsEnabled;
            PlaneSummary.Text = projection.Message;
            PlaneOrigin.Text = projection.Points == null ? "" : string.Format(CultureInfo.CurrentCulture,
                "{0}　平面原点 XYZ ({1:F3}, {2:F3}, {3:F3}) mm　U 向右，V 向上",
                result.CoordinateFrame, projection.Origin.X, projection.Origin.Y, projection.Origin.Z);
            CameraAngles.Text = projection.CameraZAngles == null ? "" :
                "传感器中心系 XOY 投影夹角（相机 +Z 与截面法向）　" + string.Join("　",
                    projection.CameraZAngles.Select((angle, index) =>
                        $"Cam{index + 1} {(angle.HasValue ? $"{angle:F2}°" : "未定义（投影方向无效）")}"));
            string outside = a.OutsideCalibration + b.OutsideCalibration > 0
                ? $"　标定幅面外点数 Cam1 {a.OutsideCalibration} / Cam2 {b.OutsideCalibration}，坐标为外推值"
                : "";
            Status.Text = $"{result.CoordinateFrame}（mm）　Cam1 ID {a.Id} / {a.Cloud.Length} 点　" +
                $"Cam2 ID {b.Id} / {b.Cloud.Length} 点　Cam2 相对 Cam1 时间键差 {b.Time - a.Time}{outside}";
        }

        /// <summary>按按钮选中状态开启或关闭当前融合截面的两点测距。</summary>
        /// <param name="sender">测距切换按钮。</param>
        /// <param name="e">本次按钮点击的路由事件。</param>
        private void ToggleMeasurement(object sender, RoutedEventArgs e)
        {
            PlaneView.SetMeasurementEnabled(MeasureToggle.IsChecked == true);
        }

        /// <summary>清除当前测量的端点、线段和数值，保留截面数据及当前视角。</summary>
        /// <param name="sender">清除测量按钮。</param>
        /// <param name="e">本次按钮点击的路由事件。</param>
        private void ClearMeasurement(object sender, RoutedEventArgs e)
        {
            PlaneView.ClearMeasurement();
        }

        /// <summary>将同一路且同类别的毫米坐标绘成一个可随三维视角旋转的点集。</summary>
        /// <param name="points">基坐标或法兰盘坐标的点序列，允许为空序列。</param>
        /// <param name="color">用来区分相机和中心轨迹的颜色。</param>
        /// <param name="size">Helix 屏幕标记大小，须大于零。</param>
        private void AddPoints(System.Collections.Generic.IEnumerable<Point3D> points, Color color, double size)
        {
            var coordinates = new Point3DCollection(points);
            if (coordinates.Count > 0)
                CloudView.Children.Add(new PointsVisual3D { Points = coordinates, Color = color, Size = size });
        }

        /// <summary>将当前三维视角调整为可容纳两路点云及历史传感器中心。</summary>
        /// <param name="sender">三维视图的适应点云按钮。</param>
        /// <param name="e">本次按钮点击的路由事件。</param>
        private void FitCloud(object sender, RoutedEventArgs e)
        {
            if (CloudView.Children.Count > 0) CloudView.ZoomExtents();
        }
    }
}
