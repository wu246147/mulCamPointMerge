using System;
using System.Globalization;
using System.Linq;
using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace MulCamPointMerge
{
    /// <summary>
    /// 在界面线程绘制采集图、激光叠加图或毫米截面。融合结果统一绘制法向均值点和未配对投影点。缩放和平移仅改变数据到屏幕的转换，
    /// 拾取点始终读取原始数值。截面测量端点以 U、V 毫米坐标保存，随缩放和平移重绘，换帧时清除。
    /// </summary>
    public sealed class ZoomView : FrameworkElement
    {
        private BitmapSource image;
        private Point[] pixels;
        private ProjectedPoint[][] projected;
        /// <summary>当前分色截面的拟合线段，端点为 U、V 毫米坐标。</summary>
        private (Point Start, Point End)? fittedLine;
        /// <summary>当前融合结果的 U、V 毫米坐标。分色投影和图像模式下为空引用。</summary>
        private Point[] fused;
        private Rect bounds = Rect.Empty;
        private double zoom = 1;
        private Vector pan;
        private Point? dragStart;
        private bool isPanning;
        /// <summary>为真时将视图中的左键单击解释为投影点拾取，左键拖动仍用于平移。</summary>
        private bool measurementEnabled;
        /// <summary>截面测量的起点与终点，单位毫米。仅选择起点时终点为空。</summary>
        private Point? measurementStart, measurementEnd;
        private static readonly Brush BackgroundBrush = new SolidColorBrush(Color.FromRgb(20, 29, 41));
        private static readonly Brush[] CameraBrushes = { Brushes.DeepSkyBlue, Brushes.Orange };
        private static readonly Pen FittedLinePen = new Pen(Brushes.LimeGreen, 1.5) { DashStyle = DashStyles.Dash };
        private static readonly Pen MeasurementPen = new Pen(Brushes.PaleGreen, 1.5);

        /// <summary>非拖动时报告光标附近的坐标。订阅者在界面线程接收文本。</summary>
        internal event Action<string> CoordinatesChanged;

        /// <summary>在界面线程发布端点选择状态及截面距离文本。</summary>
        internal event Action<string> MeasurementChanged;

        /// <summary>替换采集图或激光叠加图，并以整图适应当前窗口。</summary>
        /// <param name="source">已加载的采集图，允许为空以清空图像。</param>
        /// <param name="laser">要叠加的亚像素激光点，单位像素。只看原图时传空。</param>
        /// <remarks>在界面线程调用，同时清除之前的截面绘制数据。</remarks>
        internal void ShowImage(BitmapSource source, Point[] laser = null)
        {
            image = source;
            pixels = laser;
            projected = null;
            fittedLine = null;
            fused = null;
            bounds = source == null ? Rect.Empty : new Rect(0, 0, source.PixelWidth, source.PixelHeight);
            RenderOptions.SetBitmapScalingMode(this, BitmapScalingMode.NearestNeighbor);
            Fit();
        }

        /// <summary>切换到分色投影或完整激光融合结果，清除旧测距端点，并按当前数据的范围自适应视角。</summary>
        /// <param name="projection">同一正交截面的两路投影、拟合直线及融合结果。为空时清空视图。</param>
        /// <param name="showFused">为真时同色显示双路法向均值点和未配对的原始投影点。默认为假，显示分色投影和拟合直线。</param>
        /// <remarks>在界面线程调用，本次显示期间只读使用已完成的检测结果。</remarks>
        internal void ShowProjection(Projection projection, bool showFused = false)
        {
            image = null;
            pixels = null;
            projected = showFused ? projection?.Laser?.Unmatched : projection?.Points;
            fittedLine = showFused ? null : projection?.Laser?.Line;
            fused = showFused ? projection?.Laser?.Points : null;
            bounds = Rect.Empty;
            if (projected != null)
                foreach (var point in projected.SelectMany(camera => camera))
                    bounds.Union(new Point(point.Plane.X, -point.Plane.Y));
            if (fused != null)
                foreach (var point in fused)
                    bounds.Union(new Point(point.X, -point.Y));
            if (fittedLine.HasValue)
            {
                bounds.Union(new Point(fittedLine.Value.Start.X, -fittedLine.Value.Start.Y));
                bounds.Union(new Point(fittedLine.Value.End.X, -fittedLine.Value.End.Y));
            }
            // 单点和共线截面仍可适应窗口，给数据范围留出少量毫米边距。
            if (!bounds.IsEmpty)
                bounds.Inflate(Math.Max(0.1, bounds.Width * 0.05), Math.Max(0.1, bounds.Height * 0.05));
            SetMeasurementEnabled(false);
            ClearMeasurement();
            Fit();
        }

        /// <summary>切换截面测距模式。关闭后保留已经选择的端点，便于平移查看。</summary>
        /// <param name="enabled">为真时请求开启，存在可显示的融合截面时生效。</param>
        internal void SetMeasurementEnabled(bool enabled)
        {
            measurementEnabled = enabled && projected != null && !bounds.IsEmpty;
            Cursor = measurementEnabled ? Cursors.Cross : null;
            UpdateMeasurement();
        }

        /// <summary>清除端点和线段，保留当前视角与测距模式。开启时等待重新选第一点。</summary>
        internal void ClearMeasurement()
        {
            measurementStart = null;
            measurementEnd = null;
            UpdateMeasurement();
        }

        /// <summary>把当前数据恢复为完整适应窗口的状态，并清空旧坐标提示。</summary>
        private void Fit()
        {
            zoom = 1;
            pan = new Vector();
            CoordinatesChanged?.Invoke("");
            InvalidateVisual();
        }

        /// <summary>计算均匀显示比例和偏移，图像保持像素比例，截面保持两轴等比例。</summary>
        /// <returns>每数据单位对应的屏幕单位，以及对应数据原点的屏幕偏移。</returns>
        private (double Scale, Vector Offset) Transform()
        {
            double scale = zoom * Math.Min(Math.Max(1, ActualWidth - 24) / bounds.Width,
                Math.Max(1, ActualHeight - 24) / bounds.Height);
            var offset = new Vector(ActualWidth / 2, ActualHeight / 2) + pan -
                new Vector(bounds.X + bounds.Width / 2, bounds.Y + bounds.Height / 2) * scale;
            return (scale, offset);
        }

        /// <summary>绘制图像和亚像素标记，或按毫米比例绘制截面内容、测距端点和比例尺。完整激光融合结果统一使用浅青色。</summary>
        /// <param name="dc">WPF 绘图上下文，调用后由框架管理。</param>
        protected override void OnRender(DrawingContext dc)
        {
            var surface = new Rect(RenderSize);
            dc.DrawRectangle(BackgroundBrush, null, surface);
            if (bounds.IsEmpty) return;
            var (scale, offset) = Transform();
            dc.PushClip(new RectangleGeometry(surface));
            if (image != null)
            {
                dc.DrawImage(image, new Rect((Point)offset, new Size(image.PixelWidth * scale, image.PixelHeight * scale)));
                if (pixels != null)
                    foreach (var point in pixels)
                        dc.DrawEllipse(Brushes.GreenYellow, null, (Point)((Vector)point * scale + offset), 1.35, 1.35);
            }
            else
            {
                if (projected != null)
                {
                    for (int camera = 0; camera < projected.Length; camera++)
                    {
                        Brush brush = fused == null ? CameraBrushes[camera] : Brushes.PaleTurquoise;
                        foreach (var point in projected[camera])
                            dc.DrawEllipse(brush, null,
                                (Point)(new Vector(point.Plane.X, -point.Plane.Y) * scale + offset), 2, 2);
                    }
                }
                if (fused != null)
                    foreach (Point point in fused)
                        dc.DrawEllipse(Brushes.PaleTurquoise, null, (Point)(new Vector(point.X, -point.Y) * scale + offset), 2, 2);
                if (fittedLine.HasValue)
                {
                    var (start, end) = fittedLine.Value;
                    dc.DrawLine(FittedLinePen, (Point)(new Vector(start.X, -start.Y) * scale + offset),
                        (Point)(new Vector(end.X, -end.Y) * scale + offset));
                }

                if (measurementStart.HasValue)
                {
                    Point start = measurementStart.Value;
                    var first = (Point)(new Vector(start.X, -start.Y) * scale + offset);
                    if (measurementEnd.HasValue)
                    {
                        Point end = measurementEnd.Value;
                        var second = (Point)(new Vector(end.X, -end.Y) * scale + offset);
                        dc.DrawLine(MeasurementPen, first, second);
                        dc.DrawEllipse(null, MeasurementPen, second, 5, 5);
                    }
                    dc.DrawEllipse(null, MeasurementPen, first, 5, 5);
                }

                double available = Math.Min(120, ActualWidth / 3);
                double target = available / scale;
                if (target > 0)
                {
                    double power = Math.Pow(10, Math.Floor(Math.Log10(target)));
                    double length = target >= 5 * power ? 5 * power : target >= 2 * power ? 2 * power : power;
                    double baseline = ActualHeight - 18;
                    dc.DrawLine(new Pen(Brushes.Silver, 1.5), new Point(16, baseline), new Point(16 + length * scale, baseline));
                    dc.DrawText(new FormattedText($"{length:G4} mm", CultureInfo.CurrentCulture, FlowDirection.LeftToRight,
                        new Typeface("Segoe UI"), 12, Brushes.White, VisualTreeHelper.GetDpi(this).PixelsPerDip),
                        new Point(16, baseline - 19));
                }
            }
            dc.Pop();
        }

        /// <summary>以光标所在的数据位置为锚点放大或缩小视图。</summary>
        /// <param name="e">滚轮输入，包含当前位置及滚动量。</param>
        protected override void OnMouseWheel(MouseWheelEventArgs e)
        {
            if (bounds.IsEmpty) return;
            var pivot = (Vector)e.GetPosition(this) - new Vector(ActualWidth / 2, ActualHeight / 2);
            double next = Math.Max(0.1, Math.Min(100, zoom * Math.Pow(1.2, e.Delta / 120.0)));
            pan = pivot + (pan - pivot) * (next / zoom);
            zoom = next;
            InvalidateVisual();
            e.Handled = true;
        }

        /// <summary>捕获左键用于平移或测距选点，普通模式下双击恢复完整视图。</summary>
        /// <param name="e">鼠标按键事件，位置以当前视图为参考。</param>
        protected override void OnMouseLeftButtonDown(MouseButtonEventArgs e)
        {
            if (bounds.IsEmpty) return;
            if (!measurementEnabled && e.ClickCount == 2) Fit();
            else if (CaptureMouse()) dragStart = e.GetPosition(this);
            e.Handled = true;
        }

        /// <summary>交还鼠标捕获权。测距模式下，未超过拖动阈值的单击用于拾取端点。</summary>
        /// <param name="e">鼠标左键释放事件。</param>
        protected override void OnMouseLeftButtonUp(MouseButtonEventArgs e)
        {
            if (!IsMouseCaptured) return;
            bool pick = measurementEnabled && dragStart.HasValue && !isPanning;
            ReleaseMouseCapture();
            if (pick) PickMeasurementPoint(e.GetPosition(this));
            e.Handled = true;
        }

        /// <summary>清理拖动状态，覆盖窗口切换等导致鼠标捕获提前结束的情况。</summary>
        /// <param name="e">捕获已结束的鼠标事件。</param>
        protected override void OnLostMouseCapture(MouseEventArgs e)
        {
            dragStart = null;
            isPanning = false;
            base.OnLostMouseCapture(e);
        }

        /// <summary>处理平移和坐标悬停。测距时使用系统拖动阈值，避免选点时的轻微位移平移画面。</summary>
        /// <param name="e">鼠标移动事件，提供与当前视图对应的屏幕位置。</param>
        protected override void OnMouseMove(MouseEventArgs e)
        {
            if (bounds.IsEmpty) return;
            Point cursor = e.GetPosition(this);
            if (dragStart.HasValue)
            {
                Vector shift = cursor - dragStart.Value;
                if (measurementEnabled && !isPanning &&
                    Math.Abs(shift.X) < SystemParameters.MinimumHorizontalDragDistance &&
                    Math.Abs(shift.Y) < SystemParameters.MinimumVerticalDragDistance)
                    return;
                isPanning = true;
                pan += shift;
                dragStart = cursor;
                InvalidateVisual();
                return;
            }
            var (scale, offset) = Transform();
            var position = (Point)(((Vector)cursor - offset) / scale);
            if (image != null)
            {
                CoordinatesChanged?.Invoke(bounds.Contains(position) ? $"列 {position.X:F2}，行 {position.Y:F2} px" : "");
                return;
            }
            ShowPointCoordinates(new Point(position.X, -position.Y), 9 / scale);
        }

        /// <summary>将视图内的点击换算为截面毫米坐标，优先吸附附近的投影点。完成两点后，下一次点击开始新测量。</summary>
        /// <param name="cursor">相对视图的屏幕位置。视图外的点击无效，视图内的吸附半径为 9 个 WPF 设备无关单位。</param>
        private void PickMeasurementPoint(Point cursor)
        {
            if (!new Rect(RenderSize).Contains(cursor)) return;

            var (scale, offset) = Transform();
            var data = (Point)(((Vector)cursor - offset) / scale);
            var position = new Point(data.X, -data.Y);
            double radius = 9 / scale;
            double limit = radius * radius;
            ProjectedPoint? nearest = null;
            foreach (var cloud in projected)
                nearest = FindNearestPoint(cloud, position, ref limit) ?? nearest;

            Point endpoint = nearest?.Plane ?? position;
            if (!measurementStart.HasValue || measurementEnd.HasValue)
            {
                measurementStart = endpoint;
                measurementEnd = null;
            }
            else
            {
                measurementEnd = endpoint;
            }
            UpdateMeasurement();
        }

        /// <summary>根据端点的毫米坐标更新直线距离、标记和选点提示，适用于轮廓点及截面空白处。</summary>
        private void UpdateMeasurement()
        {
            string text = "";
            if (measurementStart.HasValue && measurementEnd.HasValue)
            {
                Vector difference = measurementEnd.Value - measurementStart.Value;
                text = $"截面距离 {difference.Length:F3} mm　ΔU {difference.X:F3} mm　ΔV {difference.Y:F3} mm";
            }
            else if (measurementEnabled)
            {
                text = measurementStart.HasValue ? "点击截面上的第二点。" : "点击截面上的第一点，可选空白处。";
            }
            MeasurementChanged?.Invoke(text);
            InvalidateVisual();
        }

        /// <summary>在一路点云中找出当前容差内的最近投影点，并收紧下一路可用的距离上限。</summary>
        /// <param name="cloud">本路融合截面的投影点，可以为空数组。</param>
        /// <param name="position">光标的截面 U、V 坐标，单位毫米。</param>
        /// <param name="limit">输入可接受的最大距离平方。找到时写回最近距离平方，单位平方毫米。</param>
        /// <returns>距离范围内的最近点，未找到时为空。</returns>
        private static ProjectedPoint? FindNearestPoint(ProjectedPoint[] cloud, Point position, ref double limit)
        {
            ProjectedPoint? nearest = null;
            foreach (var point in cloud)
            {
                double distance = (point.Plane - position).LengthSquared;
                if (distance > limit) continue;
                limit = distance;
                nearest = point;
            }
            return nearest;
        }

        /// <summary>显示完整激光融合结果中最近截面点的 U、V，或分色视图中各路最近投影点的截面及三维坐标。</summary>
        /// <param name="position">以截面原点为参考的光标 U、V，单位毫米，V 向上。</param>
        /// <param name="radius">由屏幕拾取容差折算的查找半径，单位毫米。</param>
        private void ShowPointCoordinates(Point position, double radius)
        {
            if (fused != null)
            {
                Point? nearest = null;
                double limit = radius * radius;
                foreach (Point point in fused)
                {
                    double distance = (point - position).LengthSquared;
                    if (distance > limit) continue;
                    limit = distance;
                    nearest = point;
                }
                foreach (var camera in projected)
                    nearest = FindNearestPoint(camera, position, ref limit)?.Plane ?? nearest;
                Point target = nearest ?? position;
                string label = nearest.HasValue ? "截面点" : "光标";
                CoordinatesChanged?.Invoke($"{label} U,V ({target.X:F3}, {target.Y:F3}) mm");
                return;
            }
            var labels = new System.Collections.Generic.List<string>(2);
            for (int camera = 0; camera < projected.Length; camera++)
            {
                double limit = radius * radius;
                var nearest = FindNearestPoint(projected[camera], position, ref limit);
                if (!nearest.HasValue) continue;
                var target = nearest.Value;
                var from = target.Original;
                var to = target.Projected;
                labels.Add($"Cam{camera + 1}　U,V ({target.Plane.X:F3}, {target.Plane.Y:F3})　" +
                    $"原始 XYZ ({from.X:F3}, {from.Y:F3}, {from.Z:F3})　投影 XYZ ({to.X:F3}, {to.Y:F3}, {to.Z:F3}) mm");
            }
            CoordinatesChanged?.Invoke(labels.Count > 0 ? string.Join(Environment.NewLine, labels) :
                $"光标 U,V ({position.X:F3}, {position.Y:F3}) mm");
        }
    }
}
