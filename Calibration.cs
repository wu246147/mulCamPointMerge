using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Windows.Media.Media3D;
using System.Xml.Linq;
using HalconDotNet;
using Wpf_Replace_halcon;

namespace MulCamPointMerge
{
    /// <summary>手眼标定方式，决定采集位姿应用的方向和结果所在的坐标系。</summary>
    internal enum HandEyeMode
    {
        /// <summary>根据两路相机组的标定文件判断。自动判断时两路必须一致。</summary>
        Auto,
        /// <summary>使用 ToolInCam.dat，将点和传感器中心转到机器人基坐标系。</summary>
        InHand,
        /// <summary>使用 CamInBase.dat，将点和传感器中心转到机器人法兰盘坐标系。</summary>
        ToHand
    }

    /// <summary>
    /// 拥有单路相机的采集 ROI、内参和固定标定变换。通过 HALCON 保留镜头畸变参数，
    /// 并按 GB 相机组约定组合光平面与传感器中心的坐标链。由检测线程独占并在处理该路结束后释放。
    /// </summary>
    internal sealed class Calibration : IDisposable
    {
        /// <summary>采集图在标定图上的列和行偏移，单位像素。</summary>
        internal int OffsetX, OffsetY;
        /// <summary>相机文件中的采集图宽高，单位像素，用于检查回放数据。</summary>
        internal int Width, Height;
        /// <summary>内参对应的标定图宽高，单位像素，用于提示幅面外的点。</summary>
        internal int CalibratedWidth, CalibratedHeight;
        /// <summary>为真时输出机器人基坐标，为假时输出法兰盘坐标。</summary>
        internal bool EyeInHand;
        /// <summary>包含畸变系数和标定图尺寸的相机内参，由本对象释放。</summary>
        private HTuple Intrinsics;
        /// <summary>光平面在当前相机中的位姿，平移以米为单位，由本对象释放。</summary>
        private HTuple LightPose;
        /// <summary>光平面到固定参考系的齐次变换，由本对象释放。</summary>
        private HTuple LightToFixed;
        /// <summary>传感器中心系到固定参考系的齐次变换，未标定时为空，由本对象释放。</summary>
        private HTuple CenterToFixed;
        /// <summary>相机局部 +Z 轴在固定参考系中的方向，眼在手上时参考法兰盘，眼在手外时参考机器人基座。</summary>
        private Vector3D cameraZInFixed;

        /// <summary>加载一路 GB 标定，得到光平面、传感器中心及相机 +Z 轴在固定参考系中的变换或方向。</summary>
        /// <param name="group">相机组目录，内含 Cam1、Cam2 子目录。Cam1 是相机组参考坐标系。</param>
        /// <param name="camera">相机子目录名称，必须与采集目录同名。</param>
        /// <param name="mode">文件自动识别方式或明确指定的手眼标定类型。</param>
        /// <param name="offset">可选采集偏移覆盖值，按 X、Y 排列，单位像素，均须非负。为空时用 Param.xml。</param>
        /// <returns>加载完成的标定，调用方负责释放。无中心标定时仍可重建点云。</returns>
        /// <exception cref="InvalidDataException">标定缺失、采集 ROI 无效或自动判断遇到歧义及七轴配置。</exception>
        /// <exception cref="HalconException">HALCON 无法解析内参或位姿文件。</exception>
        internal static Calibration Load(string group, string camera, HandEyeMode mode, int[] offset)
        {
            string directory = Path.Combine(group, camera);
            string reference = Path.Combine(group, "Cam1");
            XElement roi = XDocument.Load(Require(directory, "Param.xml", "Param_bak.xml")).Root;
            string camInBase = Find(directory, "CamInBase.dat") ?? Find(reference, "CamInBase.dat");
            string toolInCam = Find(directory, "ToolInCam.dat", "ToolInCam_bak.dat") ??
                Find(reference, "ToolInCam.dat", "ToolInCam_bak.dat");
            if (mode == HandEyeMode.Auto &&
                (Directory.EnumerateFiles(directory, "CamInBase_*.dat").Any() ||
                 Directory.EnumerateFiles(reference, "CamInBase_*.dat").Any()))
                throw new InvalidDataException(camera + " 包含七轴手眼标定，当前回放使用六轴位姿。");
            if (mode == HandEyeMode.Auto && camInBase != null && toolInCam != null)
                throw new InvalidDataException(camera + " 同时存在两种手眼文件，请选择安装方式。");

            var result = new Calibration
            {
                EyeInHand = mode == HandEyeMode.InHand || mode == HandEyeMode.Auto && camInBase == null,
                OffsetX = offset?[0] ?? (int)roi.Element("OffsetX"),
                OffsetY = offset?[1] ?? (int)roi.Element("OffsetY"),
                Width = (int)roi.Element("SizeWidth"),
                Height = (int)roi.Element("SizeHeight")
            };
            if (result.OffsetX < 0 || result.OffsetY < 0 || result.Width < 1 || result.Height < 1)
                throw new InvalidDataException(camera + " 的采集 ROI 无效。");

            string handEye = result.EyeInHand ? toolInCam : camInBase;
            if (handEye == null)
                throw new InvalidDataException(camera + (result.EyeInHand ? " 缺少 ToolInCam.dat。" : " 缺少 CamInBase.dat。"));

            try
            {
                result.Intrinsics = ReadIntrinsics(Require(directory, "camparam.dat", "camparam_bak.dat", "camparam.cal", "camparam_bak.cal"));
                result.CalibratedWidth = result.Intrinsics[result.Intrinsics.Length - 2].I;
                result.CalibratedHeight = result.Intrinsics[result.Intrinsics.Length - 1].I;
                HOperatorSet.ReadPose(Require(directory, "LightInCam.dat", "LightInCam_bak.dat"), out result.LightPose);
                using (var camFromLight = Matrix(result.LightPose))
                using (var cam1FromCam = ReadMatrix(Require(directory, "CamInCam1.dat", "CamInCam1_bak.dat")))
                using (var handEyeMatrix = ReadMatrix(handEye))
                using (var fixedFromCam1 = result.EyeInHand ? Inverse(handEyeMatrix) : new HTuple(handEyeMatrix))
                using (var fixedFromCam = Compose(fixedFromCam1, cam1FromCam))
                {
                    // ToolInCam 保存法兰到 Cam1 的变换，眼在手上时先取逆；中心标定已经在 Cam1 中。
                    result.LightToFixed = Compose(fixedFromCam, camFromLight);
                    // 行优先 3×4 矩阵的旋转第三列对应相机局部 +Z 轴在固定参考系中的方向。
                    result.cameraZInFixed = new Vector3D(fixedFromCam[2].D, fixedFromCam[6].D, fixedFromCam[10].D);
                    string centerFile = Find(directory, "CenterInCam1.dat", "CenterInCam1_bak.dat") ??
                        Find(reference, "CenterInCam1.dat", "CenterInCam1_bak.dat");
                    if (centerFile != null)
                    {
                        using (var cam1FromCenter = ReadMatrix(centerFile))
                            result.CenterToFixed = Compose(fixedFromCam1, cam1FromCenter);
                    }
                }
                return result;
            }
            catch
            {
                result.Dispose();
                throw;
            }
        }

        /// <summary>用机器人采集位姿构造固定参考系到点云输出坐标系的变换。</summary>
        /// <param name="pose">拍照时刻的 GB 位姿，平移为米，旋转沿用 PoseType 定义。</param>
        /// <returns>眼在手上返回基坐标系 ← 法兰，眼在手外返回法兰 ← 基坐标系。调用方释放。</returns>
        internal HTuple ToOutput(PoseParameters pose)
        {
            using (var values = new HTuple(new[] { pose.x, pose.y, pose.z, pose.rx, pose.ry, pose.rz, (double)pose.PoseType }))
            using (var toolToBase = Matrix(values))
                return EyeInHand ? new HTuple(toolToBase) : Inverse(toolToBase);
        }

        /// <summary>将指定相机的 +Z 轴投影到本标定对象的传感器中心 XOY 平面。</summary>
        /// <param name="camera">待计算相机的标定对象，与本对象使用同一手眼方式及固定参考系。</param>
        /// <returns>相机单位轴在中心 XOY 平面的无量纲投影分量。中心标定缺失时为空。</returns>
        /// <remarks>由持有两路标定的检测线程调用。两路相机和中心系相对同一固定参考系均固定，可直接比较方向。</remarks>
        internal System.Windows.Vector? ProjectCameraZToCenter(Calibration camera)
        {
            if (CenterToFixed == null) return null;
            var matrix = CenterToFixed.DArr;
            var x = new Vector3D(matrix[0], matrix[4], matrix[8]);
            var y = new Vector3D(matrix[1], matrix[5], matrix[9]);
            // 用中心系单位轴与光轴做点积，直接得到逆旋转后的 XY 分量，不涉及拍照时差或平移。
            return new System.Windows.Vector(Vector3D.DotProduct(camera.cameraZInFixed, x), Vector3D.DotProduct(camera.cameraZInFixed, y));
        }

        /// <summary>用与激光点一致的坐标链计算拍照时的传感器中心原点和中心平面方向。</summary>
        /// <param name="pose">当前或历史帧拍摄时刻的机器人位姿，无法取得位姿时允许为空。</param>
        /// <returns>目标坐标系中的中心原点（毫米）及中心系 X、Y 单位轴。位姿或中心标定缺失时为空。</returns>
        /// <remarks>由检测线程调用，释放本次创建的齐次变换元组。</remarks>
        internal (Point3D Position, Vector3D X, Vector3D Y)? CenterAt(PoseParameters pose)
        {
            if (pose == null || CenterToFixed == null) return null;
            using (var output = ToOutput(pose))
            using (var matrix = Compose(output, CenterToFixed))
            {
                var values = matrix.DArr;
                return (Millimeters(values[3], values[7], values[11]),
                    new Vector3D(values[0], values[4], values[8]),
                    new Vector3D(values[1], values[5], values[9]));
            }
        }

        /// <summary>反投影采集图像的激光点，保持原像素顺序，用于同时显示激光标记和真实坐标。</summary>
        /// <param name="pixels">仍以采集图像左上角为原点的亚像素列和行，单位像素，允许无点。</param>
        /// <param name="pose">拍照时刻的 GB 位姿，调用时必须已取得有效位姿。</param>
        /// <returns>与激光像素逐项对应的输出坐标，单位毫米。</returns>
        internal Point3D[] Reconstruct(System.Windows.Point[] pixels, PoseParameters pose)
        {
            if (pixels.Length == 0) return Array.Empty<Point3D>();
            using (var rows = new HTuple(pixels.Select(pixel => pixel.Y + OffsetY).ToArray()))
            using (var columns = new HTuple(pixels.Select(pixel => pixel.X + OffsetX).ToArray()))
            using (var output = ToOutput(pose))
            using (var lightToOutput = Compose(output, LightToFixed))
            using (var localZ = new HTuple(new double[pixels.Length]))
            {
                // HALCON 先将像素交会到标定光平面 Z=0，再将平面上的米制坐标变换到输出坐标系。
                HOperatorSet.ImagePointsToWorldPlane(Intrinsics, LightPose, rows, columns, "m", out HTuple localX, out HTuple localY);
                using (localX)
                using (localY)
                {
                    HOperatorSet.AffineTransPoint3d(lightToOutput, localX, localY, localZ,
                        out HTuple x, out HTuple y, out HTuple z);
                    using (x)
                    using (y)
                    using (z)
                    {
                        double[] xs = x.DArr, ys = y.DArr, zs = z.DArr;
                        return Enumerable.Range(0, xs.Length).Select(i => Millimeters(xs[i], ys[i], zs[i])).ToArray();
                    }
                }
            }
        }

        /// <summary>读取 GB 文本分式内参或 HALCON 原生内参文件，保留镜头畸变参数。</summary>
        /// <param name="file">已存在的 camparam.dat 或 camparam.cal 文件的完整路径。</param>
        /// <returns>HALCON 相机内参元组，调用方负责释放。</returns>
        /// <exception cref="InvalidDataException">字段缺失或数值无效，或原生模型不是支持的面阵模型。</exception>
        private static HTuple ReadIntrinsics(string file)
        {
            if (string.Equals(Path.GetExtension(file), ".cal", StringComparison.OrdinalIgnoreCase))
            {
                HOperatorSet.ReadCamPar(file, out HTuple tuple);
                if (tuple.Length == 9 && tuple[0].S == "area_scan_division" ||
                    tuple.Length == 13 && tuple[0].S == "area_scan_polynomial")
                    return tuple;
                tuple.Dispose();
                throw new InvalidDataException("不支持的面阵内参模型：" + file);
            }

            var fields = File.ReadLines(file).Select(line => line.Trim().Split((char[])null, StringSplitOptions.RemoveEmptyEntries))
                .Where(parts => parts.Length >= 2 && !parts[0].StartsWith("#", StringComparison.Ordinal))
                .ToDictionary(parts => parts[0], parts => parts[1], StringComparer.OrdinalIgnoreCase);
            string[] names = { "Focus", "Kappa", "Sx", "Sy", "Cx", "Cy", "ImageWidth", "ImageHeight" };
            double[] values = new double[names.Length];
            for (int i = 0; i < names.Length; i++)
                if (!fields.TryGetValue(names[i], out string value) ||
                    !double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out values[i]) ||
                    double.IsNaN(values[i]) || double.IsInfinity(values[i]))
                    throw new InvalidDataException(file + " 缺少有效的 " + names[i] + "。");

            if (values[0] <= 0 || values[2] <= 0 || values[3] <= 0 ||
                values.Skip(6).Any(size => size < 1 || size > int.MaxValue || size != Math.Truncate(size)))
                throw new InvalidDataException("焦距、像元尺寸或标定图大小无效：" + file);
            return new HTuple(new object[] { "area_scan_division", values[0], values[1], values[2], values[3],
                values[4], values[5], (int)values[6], (int)values[7] });
        }

        /// <summary>读取 HALCON 位姿文件并生成齐次矩阵，释放位姿元组。</summary>
        /// <param name="file">HALCON 位姿文件路径，文件中的平移以米为单位。</param>
        /// <returns>3×4 行优先刚体变换，由调用方释放。</returns>
        private static HTuple ReadMatrix(string file)
        {
            HOperatorSet.ReadPose(file, out HTuple pose);
            using (pose) return Matrix(pose);
        }

        /// <summary>将 HALCON 七字段位姿转换为齐次矩阵，保留其旋转类型语义。</summary>
        /// <param name="pose">从局部坐标系到父坐标系的 HALCON 位姿，平移为米。</param>
        /// <returns>3×4 行优先刚体变换，由调用方释放。</returns>
        private static HTuple Matrix(HTuple pose)
        {
            HOperatorSet.PoseToHomMat3d(pose, out HTuple matrix);
            return matrix;
        }

        /// <summary>反转刚体变换的源坐标系和目标坐标系。</summary>
        /// <param name="matrix">可逆的 HALCON 齐次矩阵，由调用方保持有效。</param>
        /// <returns>逆矩阵，由调用方释放。</returns>
        private static HTuple Inverse(HTuple matrix)
        {
            HOperatorSet.HomMat3dInvert(matrix, out HTuple inverse);
            return inverse;
        }

        /// <summary>串联两个刚体变换，按先右后左的顺序作用于列向量。</summary>
        /// <param name="left">从中间坐标系到目标坐标系的矩阵。</param>
        /// <param name="right">从局部坐标系到中间坐标系的矩阵。</param>
        /// <returns>局部到目标坐标系的矩阵，由调用方释放。</returns>
        private static HTuple Compose(HTuple left, HTuple right)
        {
            HOperatorSet.HomMat3dCompose(left, right, out HTuple matrix);
            return matrix;
        }

        /// <summary>统一转换为毫米并检查重建结果是否可绘制。</summary>
        /// <param name="x">目标坐标 X，单位米。</param>
        /// <param name="y">目标坐标 Y，单位米。</param>
        /// <param name="z">目标坐标 Z，单位米。</param>
        /// <returns>以毫米表示的三维点。</returns>
        /// <exception cref="InvalidDataException">变换结果包含 NaN 或无穷大。</exception>
        private static Point3D Millimeters(double x, double y, double z)
        {
            x *= 1000;
            y *= 1000;
            z *= 1000;
            if (double.IsNaN(x + y + z) || double.IsInfinity(x + y + z))
                throw new InvalidDataException("重建得到无效坐标，请检查相机和光平面标定。");
            return new Point3D(x, y, z);
        }

        /// <summary>按给出的顺序在目录中查找标定文件，优先正式文件。</summary>
        /// <param name="directory">相机参数目录。</param>
        /// <param name="names">候选文件名，至少提供一个。</param>
        /// <returns>首个存在的文件路径，均不存在时为空。</returns>
        private static string Find(string directory, params string[] names)
        {
            return names.Select(name => Path.Combine(directory, name)).FirstOrDefault(File.Exists);
        }

        /// <summary>查找必需的相机标定文件，缺失时报告所在目录和候选名称。</summary>
        /// <param name="directory">相机参数目录。</param>
        /// <param name="names">按优先级排列的候选文件名，至少提供一个。</param>
        /// <returns>首个存在的文件路径。</returns>
        /// <exception cref="InvalidDataException">候选文件均不存在。</exception>
        private static string Require(string directory, params string[] names)
        {
            return Find(directory, names) ?? throw new InvalidDataException(directory + " 缺少 " + string.Join(" 或 ", names));
        }

        /// <summary>释放本路相机所持有的 HALCON 内参和变换元组。检测线程用完后调用。</summary>
        public void Dispose()
        {
            Intrinsics?.Dispose();
            LightPose?.Dispose();
            LightToFixed?.Dispose();
            CenterToFixed?.Dispose();
        }
    }
}
