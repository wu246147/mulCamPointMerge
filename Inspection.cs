using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Windows;
using System.Windows.Media.Imaging;
using System.Windows.Media.Media3D;
using System.Xml;
using System.Xml.Linq;
using OpenCvSharp;
using Wpf_Replace_halcon;
using _3DLaserGlueInspection;
using Point = System.Windows.Point;

namespace MulCamPointMerge
{
    /// <summary>一路相机的图片选择及覆盖参数。调用方提交后，在本次后台检测结束前保持字段和数组不变。</summary>
    internal sealed class CameraOptions
    {
        /// <summary>以时间键排序后的零基图片 ID。</summary>
        internal int Id;
        /// <summary>覆盖灰度阈值，范围为 0～255；为空时读取当前帧设置。</summary>
        internal double? Threshold;
        /// <summary>覆盖激光最小宽度，单位像素，至少为 1；为空时读取当前帧设置。</summary>
        internal int? MinWidth;
        /// <summary>覆盖裁剪，按左、上、右、下排列，范围 0～1。全图用 0,0,1,1；为空时读取当前帧设置。</summary>
        internal double[] Crop;
        /// <summary>覆盖采集原点偏移，按 X、Y 排列，单位像素，均须非负；为空时读取相机文件。</summary>
        internal int[] Offset;
    }

    /// <summary>
    /// 一路相机单次检测结果。激光像素与点云按相同顺序存储，有位姿时一一对应。
    /// 历史中心按旧到新排列，遇到缺帧或缺少位姿会少于五个。检测结束后由界面只读访问。
    /// </summary>
    internal sealed class CameraFrame
    {
        /// <summary>按本路采集顺序得到的零基图片 ID。</summary>
        internal int Id;
        /// <summary>图片拍摄时刻，使用与机器人位姿一致的时间键。</summary>
        internal long Time;
        /// <summary>已冻结且可跨线程读取的采集原图，不占用原图文件句柄。</summary>
        internal BitmapSource Image;
        /// <summary>提取点在采集原图中的列、行亚像素坐标。</summary>
        internal Point[] Pixels;
        /// <summary>激光像素反投影得到的基坐标或法兰盘坐标，单位毫米。</summary>
        internal Point3D[] Cloud;
        /// <summary>五个历史帧中可获得的传感器中心，单位毫米。</summary>
        internal (int Id, Point3D Position)[] History;
        /// <summary>选中帧的传感器中心原点（毫米）及中心系 X、Y 单位轴，均位于点云输出坐标系。缺少位姿或中心标定时为空。</summary>
        internal (Point3D Position, Vector3D X, Vector3D Y)? Center;
        /// <summary>相机 +Z 轴在共同的 Cam1 传感器中心 XOY 平面上的投影。共同中心标定缺失时为空。</summary>
        internal Vector? CameraZInCenterXoy;
        /// <summary>本帧实际采用的阈值、裁剪及重建状态，供界面显示。</summary>
        internal string Summary;
        /// <summary>恢复采集偏移后落在内参标定幅面外的激光点数。</summary>
        internal int OutsideCalibration;
    }

    /// <summary>离线两路激光检测结果。两路共用同一输出坐标系，在后台完成后由 UI 读取。</summary>
    internal sealed class InspectionResult
    {
        /// <summary>按 Cam1、Cam2 顺序排列的结果。</summary>
        internal CameraFrame[] Frames;
        /// <summary>点云及传感器中心所在坐标系的界面名称。</summary>
        internal string CoordinateFrame;
        /// <summary>经过运动判断生成的融合截面，或说明缺少截面的原因。</summary>
        internal Projection Projection;
    }

    /// <summary>
    /// 从 GB 的配置和采集目录执行双路单帧离线检测。以时间键关联图像与机器人位姿，
    /// 使用原软件的激光提取和位姿插值，保留用于检查重建结果的采集图像和短轨迹。
    /// </summary>
    internal static class Inspection
    {
        private static readonly Point3D[] EmptyCloud = Array.Empty<Point3D>();

        /// <summary>加载两路采集图像、位姿和标定，完成激光提取、截面投影、激光异常点剔除与拟合、双路融合及共同中心系下的夹角计算。</summary>
        /// <param name="product">产品目录中的 CutSet.xml 文件路径。</param>
        /// <param name="cameraGroup">包含 Cam1、Cam2 标定子目录的相机组目录。</param>
        /// <param name="data">含记录位姿 XML 和分段图像目录的采集根目录。</param>
        /// <param name="section">与产品设置和采集目录对应的零基段号。</param>
        /// <param name="mode">手眼安装方式，允许按标定文件自动判断。</param>
        /// <param name="options">按 Cam1、Cam2 排列的两个有效参数对象，后台执行期间由调用方保持不变。</param>
        /// <param name="minimumTravel">判断轨迹方向所需的最小前进位移，单位毫米，须为有限正数。</param>
        /// <param name="referenceCamera">激光拟合参考相机的零基索引，0 为 Cam1，1 为 Cam2。</param>
        /// <param name="fitTolerance">拟合内点到三维直线的最大垂直距离，单位毫米，须为有限正数。</param>
        /// <returns>包含图像、三维坐标、历史中心和截面激光融合状态的结果。</returns>
        /// <exception cref="InvalidDataException">所选帧、参数格式、位姿记录或标定无效。</exception>
        /// <remarks>在后台运行，释放所有本次创建的原生数据。输入文件只读。</remarks>
        internal static InspectionResult Run(string product, string cameraGroup, string data, int section,
            HandEyeMode mode, CameraOptions[] options, double minimumTravel, int referenceCamera, double fitTolerance)
        {
            string[] cameraNames = { "Cam1", "Cam2" };
            long[] keys = XDocument.Load(Path.Combine(data, "robotPoseKeys.xml")).Root.Elements().Select(node => (long)node).ToArray();
            var poses = XDocument.Load(Path.Combine(data, "robotPoseValues.xml")).Root.Elements().Select(ReadPose).ToArray();
            if (keys.Length < 2 || keys.Length != poses.Length ||
                Enumerable.Range(1, keys.Length - 1).Any(i => keys[i] <= keys[i - 1]))
                throw new InvalidDataException("机器人位姿键值数量不一致，或时间键未严格递增。");

            MethodInfo interpolate = typeof(Vision).Assembly.GetType("Wpf_Replace_halcon.HMatrixTransform", true)
                .GetMethod("mathHPose", BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic);
            if (interpolate == null) throw new InvalidDataException("当前 GB 运行库缺少位姿插值方法 mathHPose。");

            using (var first = Calibration.Load(cameraGroup, cameraNames[0], mode, options[0].Offset))
            using (var second = Calibration.Load(cameraGroup, cameraNames[1], mode, options[1].Offset))
            {
                if (first.EyeInHand != second.EyeInHand)
                    throw new InvalidDataException("两路相机的手眼方式不同，请检查相机组或手动指定。");
                var calibrations = new[] { first, second };
                var frames = new CameraFrame[2];
                for (int camera = 0; camera < frames.Length; camera++)
                {
                    try
                    {
                        var images = LoadImages(data, section, cameraNames[camera]);
                        var settings = ReadSettings(product, section, camera, options[camera].Id);
                        frames[camera] = InspectCamera(images, options[camera], settings, calibrations[camera], keys, poses, interpolate);
                        frames[camera].CameraZInCenterXoy = first.ProjectCameraZToCenter(calibrations[camera]);
                    }
                    catch (Exception error) when (error is InvalidDataException || error is IOException || error is XmlException ||
                        error is FormatException || error is OpenCVException || error is HalconDotNet.HalconException ||
                        error is TargetInvocationException)
                    {
                        throw new InvalidDataException($"{cameraNames[camera]} 图片 ID {options[camera].Id}：{error.GetBaseException().Message}", error);
                    }
                }
                return new InspectionResult
                {
                    Frames = frames,
                    CoordinateFrame = first.EyeInHand ? "机器人基坐标系" : "法兰盘坐标系",
                    Projection = Projection.Create(frames, minimumTravel, referenceCamera, fitTolerance)
                };
            }
        }

        /// <summary>枚举指定段和相机的采集图像，按数字时间键排序后得到用于检测的原始编号。</summary>
        /// <param name="data">采集根目录。</param>
        /// <param name="section">对应采集子目录的零基段号。</param>
        /// <param name="camera">相机目录名 Cam1 或 Cam2。</param>
        /// <returns>按时间排序的时间键及图像路径。第一个元素的 ID 为 0。</returns>
        /// <exception cref="InvalidDataException">本路没有图片，或存在重复时间键。</exception>
        internal static (long Time, string Path)[] LoadImages(string data, int section, string camera)
        {
            string directory = Path.Combine(data, section.ToString(CultureInfo.InvariantCulture), camera);
            string[] formats = { ".png", ".bmp", ".jpg", ".jpeg", ".tif", ".tiff" };
            var images = new System.Collections.Generic.SortedDictionary<long, string>();
            foreach (string path in Directory.EnumerateFiles(directory))
            {
                if (!formats.Contains(Path.GetExtension(path), StringComparer.OrdinalIgnoreCase) ||
                    !long.TryParse(Path.GetFileNameWithoutExtension(path), NumberStyles.None, CultureInfo.InvariantCulture, out long time))
                    continue;
                if (images.ContainsKey(time))
                    throw new InvalidDataException(camera + " 存在重复的图片时间键 " + time + "。");
                images.Add(time, path);
            }
            if (images.Count == 0) throw new InvalidDataException(directory + " 没有按时间键命名的图片。");
            return images.Select(image => (image.Key, image.Value)).ToArray();
        }

        /// <summary>按产品段、相机序号和图片 ID 读取一项激光提取设置。</summary>
        /// <param name="product">GB 产品 CutSet.xml 路径。</param>
        /// <param name="section">CutSet 元素的零基序号。</param>
        /// <param name="camera">imageSet 下的零基相机序号，0 为 Cam1、1 为 Cam2。</param>
        /// <param name="id">相机逐帧设置的零基索引。</param>
        /// <returns>本帧设置 XML 节点，仅载入当前帧内容。</returns>
        /// <exception cref="InvalidDataException">目标段、相机、图片参数缺失，或需要图像起点映射。</exception>
        private static XElement ReadSettings(string product, int section, int camera, int id)
        {
            // CutSet.xml 可包含数万条设置，流式跳过无关元素，避免为一次单帧重建加载整个文件。
            using (var reader = XmlReader.Create(product))
            {
                if (!reader.ReadToFollowing("CutSet")) throw new InvalidDataException("产品文件没有检测段。");
                for (int i = 0; i < section; i++)
                    if (!reader.ReadToNextSibling("CutSet")) throw new InvalidDataException("产品文件缺少所选检测段。");
                using (var cut = reader.ReadSubtree())
                {
                    int imageCount = -1;
                    cut.Read();
                    cut.Read();
                    while (!cut.EOF && !(cut.NodeType == XmlNodeType.Element && cut.Name == "imageSet"))
                    {
                        if (cut.NodeType != XmlNodeType.Element)
                        {
                            cut.Read();
                            continue;
                        }
                        if (cut.Name == "ImageNum")
                        {
                            imageCount = cut.ReadElementContentAsInt();
                            continue;
                        }
                        if (cut.Name == "ImageStartReferences")
                        {
                            using (var subtree = cut.ReadSubtree())
                            {
                                var references = XElement.Load(subtree).Elements().ToArray();
                                XNamespace xsi = "http://www.w3.org/2001/XMLSchema-instance";
                                if (references.Length > camera && (bool?)references[camera].Attribute(xsi + "nil") != true)
                                    throw new InvalidDataException("该路启用了图像起点基准，需使用已按起点对齐的逐帧参数。");
                            }
                            cut.Read();
                            continue;
                        }
                        cut.Skip();
                    }
                    if (imageCount >= 0 && id >= imageCount)
                        throw new InvalidDataException($"图片 ID {id} 超出产品段有效范围 0～{imageCount - 1}。");
                    if (cut.EOF || !cut.ReadToDescendant("ArrayOfImageSet"))
                        throw new InvalidDataException("产品文件缺少逐相机参数。");
                    for (int i = 0; i < camera; i++)
                        if (!cut.ReadToNextSibling("ArrayOfImageSet"))
                            throw new InvalidDataException("产品文件缺少当前相机的参数。");
                    if (!cut.ReadToDescendant("ImageSet"))
                        throw new InvalidDataException("产品文件没有本路逐帧设置。");
                    for (int i = 0; i < id; i++)
                        if (!cut.ReadToNextSibling("ImageSet"))
                            throw new InvalidDataException($"产品文件缺少图片 ID {id} 的参数。");
                    using (var frame = cut.ReadSubtree()) return XElement.Load(frame);
                }
            }
        }

        /// <summary>对采集图像执行提取及重建，记录当前帧的中心位姿和严格早于该图的前五帧中心。</summary>
        /// <param name="images">按时间排序的本路完整采集目录。</param>
        /// <param name="options">所选帧 ID 及可选的界面覆盖参数。</param>
        /// <param name="settings">GB 当前帧的默认提取参数。</param>
        /// <param name="calibration">已加载且在本方法期间保持有效的相机标定。</param>
        /// <param name="keys">严格递增的机器人时间键。</param>
        /// <param name="poses">与时间键对应的机器人位姿。</param>
        /// <param name="interpolate">GB 七字段位姿插值方法。</param>
        /// <returns>单路显示结果。选中帧位姿超界时仍有原图和激光图。</returns>
        /// <exception cref="InvalidDataException">帧号、图像大小、裁剪范围或提取参数无效。</exception>
        private static CameraFrame InspectCamera((long Time, string Path)[] images, CameraOptions options, XElement settings,
            Calibration calibration, long[] keys, PoseParameters[] poses, MethodInfo interpolate)
        {
            int id = options.Id;
            if (id < 0 || id >= images.Length)
                throw new InvalidDataException($"采集图片 ID 有效范围为 0～{images.Length - 1}。");
            var image = images[id];
            byte[] bytes = File.ReadAllBytes(image.Path);
            var bitmap = new BitmapImage();
            using (var source = new MemoryStream(bytes, false))
            {
                bitmap.BeginInit();
                bitmap.CacheOption = BitmapCacheOption.OnLoad;
                bitmap.StreamSource = source;
                bitmap.EndInit();
            }
            bitmap.Freeze();
            using (var mat = Cv2.ImDecode(bytes, ImreadModes.Grayscale))
            {
                if (mat.Empty() || mat.Width != calibration.Width || mat.Height != calibration.Height)
                    throw new InvalidDataException($"图像大小 {mat.Width}×{mat.Height} 与采集标定 {calibration.Width}×{calibration.Height} 不符。");

                double threshold = options.Threshold ?? (double?)settings.Element("minThreshold") ?? 40;
                int minWidth = options.MinWidth ?? (int?)settings.Element("laserMinWidth") ?? 2;
                if (!(threshold >= 0 && threshold <= 255) || minWidth < 1)
                    throw new InvalidDataException("灰度阈值须在 0～255 之间，激光最小宽度至少 1 px。");
                double[] crop = options.Crop;
                if (crop == null && (bool?)settings.Element("启用裁剪") == true)
                    crop = new[] { (double)settings.Element("LeftX"), (double)settings.Element("TopY"),
                        (double)settings.Element("RightX"), (double)settings.Element("DownY") };
                var roi = new OpenCvSharp.Rect(0, 0, mat.Width, mat.Height);
                if (crop != null)
                {
                    if (crop.Any(value => !(value >= 0 && value <= 1)) || crop[2] <= crop[0] || crop[3] <= crop[1])
                        throw new InvalidDataException("裁剪须满足 0 ≤ 左 < 右 ≤ 1、0 ≤ 上 < 下 ≤ 1。");
                    roi = new OpenCvSharp.Rect((int)(mat.Width * crop[0]), (int)(mat.Height * crop[1]),
                        (int)(mat.Width * (crop[2] - crop[0])), (int)(mat.Height * (crop[3] - crop[1])));
                    if (roi.Width < 1 || roi.Height < 1)
                        throw new InvalidDataException("裁剪宽度或高度不足 1 px。");
                }

                Point[] pixels;
                using (var region = new Mat(mat, roi))
                {
                    // 先还原检测裁剪偏移，供原图标注；反投影时再加相机采集偏移以恢复标定坐标。
                    Vision.getLaserPosition(region, threshold, minWidth, out Mat points, roi.X, roi.Y);
                    using (points)
                    {
                        if (points == null || !points.Empty() && points.Cols != 2)
                            throw new InvalidDataException("GB 激光提取未返回有效的两列坐标。");
                        pixels = Enumerable.Range(0, points.Rows)
                            .Select(i => new Point(points.At<double>(i, 0), points.At<double>(i, 1))).ToArray();
                    }
                }
                var pose = PoseAt(image.Time, keys, poses, interpolate);
                var history = new System.Collections.Generic.List<(int, Point3D)>(5);
                for (int previous = Math.Max(0, id - 5); previous < id; previous++)
                {
                    var center = calibration.CenterAt(PoseAt(images[previous].Time, keys, poses, interpolate));
                    if (center.HasValue) history.Add((previous, center.Value.Position));
                }
                var cloud = pose == null ? EmptyCloud : calibration.Reconstruct(pixels, pose);
                int outside = pixels.Count(point => point.X + calibration.OffsetX < 0 || point.Y + calibration.OffsetY < 0 ||
                    point.X + calibration.OffsetX > calibration.CalibratedWidth - 1 ||
                    point.Y + calibration.OffsetY > calibration.CalibratedHeight - 1);
                string note = pose == null ? "　无对应机器人位姿" : "";
                if (outside > 0) note += $"　{outside} 点超出标定幅面";
                if ((bool?)settings.Element("轮廓检测") == false) note += "　产品轮廓检测关闭，离线按所选帧显式提取";
                return new CameraFrame
                {
                    Id = id, Time = image.Time, Image = bitmap, Pixels = pixels, Cloud = cloud, History = history.ToArray(),
                    OutsideCalibration = outside,
                    Center = calibration.CenterAt(pose),
                    Summary = $"ID {id}　激光 {pixels.Length}　3D {cloud.Length}　阈值 {threshold:G}　最小宽度 {minWidth}px　裁剪 {roi.Width}×{roi.Height}{note}"
                };
            }
        }

        /// <summary>解析 GB 六轴位姿文件中的一行，保留 HALCON 位姿表示类型。</summary>
        /// <param name="row">包含平移、旋转和位姿类型共七个数字的 XML 行；平移单位为米。</param>
        /// <returns>供原 GB 插值及标定变换使用的位姿。</returns>
        /// <exception cref="InvalidDataException">字段数、数值或位姿类型无效。</exception>
        private static PoseParameters ReadPose(XElement row)
        {
            var values = row.Elements().Select(node => (double)node).ToArray();
            if (values.Length != 7 || values.Any(value => double.IsNaN(value) || double.IsInfinity(value)) ||
                values[6] < 0 || values[6] > int.MaxValue || values[6] != Math.Truncate(values[6]))
                throw new InvalidDataException("机器人位姿须包含七个有效字段。");
            return new PoseParameters { x = values[0], y = values[1], z = values[2],
                rx = values[3], ry = values[4], rz = values[5], PoseType = (int)values[6] };
        }

        /// <summary>在采集记录内查找拍图时刻，命中直接返回，其余时刻使用 GB 的相邻位姿插值。</summary>
        /// <param name="time">采集图像的拍摄时间键。</param>
        /// <param name="keys">与图片相同时钟、严格递增的机器人位姿时间键。</param>
        /// <param name="poses">与 keys 逐项对应的位姿。</param>
        /// <param name="interpolate">GB 的 mathHPose 方法。</param>
        /// <returns>拍摄时刻的位姿；没有两侧采样且没有精确时间命中时返回空。</returns>
        private static PoseParameters PoseAt(long time, long[] keys, PoseParameters[] poses, MethodInfo interpolate)
        {
            int index = Array.BinarySearch(keys, time);
            if (index >= 0) return poses[index];
            index = ~index;
            if (index == 0 || index == keys.Length) return null;
            double fraction = (time - keys[index - 1]) / (double)(keys[index] - keys[index - 1]);
            object[] arguments = { poses[index - 1], poses[index], null, fraction };
            interpolate.Invoke(null, arguments);
            return (PoseParameters)arguments[2] ?? throw new InvalidDataException("GB 位姿插值没有返回结果。");
        }
    }
}
