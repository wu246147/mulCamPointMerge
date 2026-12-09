using System;
using System.Linq;
using System.Windows;
using System.Windows.Media.Media3D;

namespace MulCamPointMerge
{
    /// <summary>融合截面上的采样，保留逆向查询所需的原始及投影后三维坐标。长度单位均为毫米。</summary>
    internal struct ProjectedPoint
    {
        /// <summary>与融合截面正交单位轴 U、V 对应的局部坐标。</summary>
        internal Point Plane;
        /// <summary>由该路像素重建所得的目标坐标系三维点。</summary>
        internal Point3D Original;
        /// <summary>原始点沿胶向正交投影后的目标坐标系三维点。</summary>
        internal Point3D Projected;
    }

    /// <summary>
    /// 以近期传感器中心运动方向为法向建立的融合截面。平面原点取当前 Cam1 传感器中心，
    /// 过原点的两个单位轴定义 U、V，保留毫米比例，并供激光拟合直线和融合点使用。轨迹不足或不稳定时只生成诊断消息。
    /// </summary>
    internal sealed class Projection
    {
        /// <summary>可融合时包含 Cam1、Cam2 的全部投影点，顺序与激光提取一致；无法融合时为空。</summary>
        internal ProjectedPoint[][] Points;
        /// <summary>两路局部胶向归一化后合成的单位向量，正方向沿拍摄时间增加方向。</summary>
        internal Vector3D Direction;
        /// <summary>共同的传感器中心 XOY 平面上的投影夹角，单位为度，按 Cam1、Cam2 排列。单路角为空时表示未定义。</summary>
        internal double?[] CameraZAngles;
        /// <summary>选中 Cam1 帧中心，作为平面坐标原点，单位毫米。</summary>
        internal Point3D Origin;
        /// <summary>方向一致性、移动量或当前无法融合的原因。</summary>
        internal string Message;
        /// <summary>所选相机的拟合直线、双路融合点和剩余原始投影点。无法建立截面时为空。</summary>
        internal LaserFusion Laser;

        /// <summary>验证两路中心轨迹后投影点云、计算中心平面夹角，并用剔除异常点后拟合出的直线定义截面融合的法向。仅一路有激光点时仍建立截面。</summary>
        /// <param name="frames">Cam1、Cam2 顺序的结果，中心点和点云必须在同一坐标系中。</param>
        /// <param name="minimumTravel">每路拟合要求的最小净前进位移，单位毫米，须为有限正数。</param>
        /// <param name="referenceCamera">用于激光直线拟合和法向采样的相机索引，0 为 Cam1，1 为 Cam2。</param>
        /// <param name="fitTolerance">拟合内点到三维直线的最大垂直距离，单位毫米，须为有限正数。</param>
        /// <returns>包含截面、截面法向和激光融合状态的结果，无法建立截面时保留具体原因。</returns>
        /// <remarks>在后台检测线程执行，读取帧数据并生成独立结果，不修改原点云。</remarks>
        internal static Projection Create(CameraFrame[] frames, double minimumTravel, int referenceCamera, double fitTolerance)
        {
            var result = new Projection();
            var axes = new Vector3D[2];
            var travels = new double[2];
            for (int i = 0; i < frames.Length; i++)
            {
                var frame = frames[i];
                if (frame.History.Length != 5)
                {
                    result.Message = $"Cam{i + 1} 图片 ID {frame.Id} 的前五帧中心仅有效 {frame.History.Length} 个。";
                    return result;
                }
                string issue = FitDirection(frame.History.Select(sample => sample.Position).ToArray(),
                    minimumTravel, out axes[i], out travels[i]);
                if (issue != null)
                {
                    result.Message = $"Cam{i + 1} {issue}";
                    return result;
                }
                if (!frame.Center.HasValue)
                {
                    result.Message = $"Cam{i + 1} 当前帧缺少传感器中心。";
                    return result;
                }
            }
            if (frames.All(frame => frame.Cloud.Length == 0))
            {
                result.Message = "两路相机当前帧均无有效 3D 激光点。";
                return result;
            }

            double alignment = Math.Max(-1, Math.Min(1, Vector3D.DotProduct(axes[0], axes[1])));
            double angle = Math.Acos(alignment) * 180 / Math.PI;
            if (angle > 15)
            {
                result.Message = $"两路局部运动方向相差 {angle:F1}°，超过 15°，请检查所选帧是否对应同一段运动。";
                return result;
            }

            var normal = axes[0] + axes[1];
            normal.Normalize();
            // 优先让 V 轴接近输出坐标系 +Z。胶向接近竖直时切换到 +Y，避免叉积接近零。
            Vector3D up = Math.Abs(normal.Z) < 0.95 ? new Vector3D(0, 0, 1) : new Vector3D(0, 1, 0);
            Vector3D u = Vector3D.CrossProduct(up, normal);
            u.Normalize();
            Vector3D v = Vector3D.CrossProduct(normal, u);
            var center = frames[0].Center.Value;
            Point3D origin = center.Position;
            result.Origin = origin;
            result.Direction = normal;
            // 以 Cam1 当前帧的中心姿态为共同参考，将已拟合的法向换算成中心系 XY 分量。
            var normalInCenterXoy = new Vector(Vector3D.DotProduct(normal, center.X), Vector3D.DotProduct(normal, center.Y));
            result.CameraZAngles = frames.Select(frame => AngleInXoy(frame.CameraZInCenterXoy, normalInCenterXoy)).ToArray();
            result.Points = frames.Select(frame => frame.Cloud.Select(point =>
            {
                Vector3D relative = point - origin;
                double x = Vector3D.DotProduct(relative, u), y = Vector3D.DotProduct(relative, v);
                return new ProjectedPoint { Plane = new Point(x, y), Original = point, Projected = origin + x * u + y * v };
            }).ToArray()).ToArray();
            result.Laser = LaserFusion.Create(frames, result.Points, referenceCamera, origin, u, v, fitTolerance);
            result.Message = $"胶向 ({normal.X:F5}, {normal.Y:F5}, {normal.Z:F5})　" +
                $"五帧位移 {travels[0]:F3} / {travels[1]:F3} mm　两路夹角 {angle:F2}°";
            return result;
        }

        /// <summary>用二维叉积和点积计算共同中心平面内的夹角，保留钝角。</summary>
        /// <param name="cameraZ">相机 +Z 单位轴在中心 XOY 平面上的投影，缺少标定时允许为空。</param>
        /// <param name="normal">截面单位法向在同一中心 XOY 平面上的投影。</param>
        /// <returns>0°～180° 的无符号夹角。缺少相机投影或任一方向的投影长度近零时返回空。</returns>
        private static double? AngleInXoy(Vector? cameraZ, Vector normal)
        {
            if (!cameraZ.HasValue) return null;

            var camera = cameraZ.Value;
            // 两个输入方向均来自单位轴。XY 投影长度低于 1e-9 时，方位角会受舍入误差主导。
            const double squaredTolerance = 1e-18;
            if (!(camera.LengthSquared > squaredTolerance && normal.LengthSquared > squaredTolerance))
                return null;

            return Math.Atan2(Math.Abs(Vector.CrossProduct(camera, normal)), Vector.Multiply(camera, normal)) * 180 / Math.PI;
        }

        /// <summary>通过对采集顺序做最小二乘拟合提取有向轴，并用净位移和直线性排除停止、折返和急转。</summary>
        /// <param name="points">五个按时间由旧到新排列的传感器中心，单位毫米。</param>
        /// <param name="minimumTravel">允许的最小前进位移，单位毫米。</param>
        /// <param name="axis">成功时写入由旧到新指向的单位向量，失败时不得用于投影。</param>
        /// <param name="travel">末点相对首点在拟合轴上的有向位移，单位毫米。</param>
        /// <returns>成功时为空，失败时为可显示的原因。</returns>
        private static string FitDirection(Point3D[] points, double minimumTravel, out Vector3D axis, out double travel)
        {
            // 等周期帧以序号为自变量。均值居中的权重消除绝对坐标偏移并保留时间方向。
            var mean = new Vector3D();
            axis = new Vector3D();
            travel = 0;
            for (int i = 0; i < points.Length; i++)
            {
                Vector3D offset = points[i] - points[0];
                mean += offset / points.Length;
                axis += offset * (i - (points.Length - 1) / 2.0);
            }
            if (axis.Length < 1e-9) return "五帧中心无法拟合有效运动方向。";
            axis.Normalize();
            travel = Vector3D.DotProduct(points[points.Length - 1] - points[0], axis);
            if (travel < minimumTravel) return $"五帧位移 {travel:F3} mm 低于 {minimumTravel:G} mm。";
            for (int i = 0; i < points.Length; i++)
            {
                Vector3D offset = points[i] - points[0] - mean;
                // 允许少量位姿抖动。横向偏差或单步回退达到净位移的两成时，局部胶向不稳定。
                if (Vector3D.CrossProduct(offset, axis).Length > 0.2 * travel ||
                    i > 0 && Vector3D.DotProduct(points[i] - points[i - 1], axis) < -0.2 * travel)
                    return "五帧轨迹出现明显弯曲或折返，胶向不稳定。";
            }
            return null;
        }
    }
}
