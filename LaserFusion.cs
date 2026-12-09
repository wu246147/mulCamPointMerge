using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows;
using System.Windows.Media.Media3D;

namespace MulCamPointMerge
{
    /// <summary>
    /// 记录剔除异常点后的激光拟合直线投影、双路法向均值点和未配对的原始投影点。截面坐标均使用 U、V 毫米坐标，
    /// 不依赖原生标定资源。由检测线程生成，返回后由界面线程只读使用。
    /// </summary>
    internal sealed class LaserFusion
    {
        /// <summary>用于坐标重合和退化判断的舍入容差，单位毫米。</summary>
        private const double CoordinateTolerance = 1e-9;

        /// <summary>拟合直线按参考相机内点范围截取后的投影端点。拟合或投影退化时为空。</summary>
        internal (Point Start, Point End)? Line;
        /// <summary>有双路对应样本的法向均值点，按拟合直线切向排序。无法融合时为空数组。</summary>
        internal Point[] Points = Array.Empty<Point>();
        /// <summary>按 Cam1、Cam2 排列的剩余原始投影点。不能配对时保留两路全部投影点。</summary>
        internal ProjectedPoint[][] Unmatched;
        /// <summary>参考相机、拟合内点与剔除点数、融合点数或无法融合的具体原因。</summary>
        internal string Message;

        /// <summary>
        /// 按三维垂直距离剔除参考相机的拟合异常点，将拟合直线投影到横截面，沿其法向融合两相机点并保留未配对的投影点。
        /// </summary>
        /// <param name="frames">按 Cam1、Cam2 排列的两帧，三维点为毫米，像素按 GB 提取的列顺序排列。</param>
        /// <param name="section">使用相同截面基向量得到的投影点，与各帧的激光像素一一对应。</param>
        /// <param name="referenceCamera">拟合和提供融合采样位置的相机索引，0 为 Cam1，1 为 Cam2。</param>
        /// <param name="origin">融合截面的三维原点，使用与激光点相同的坐标系，单位毫米。</param>
        /// <param name="u">融合截面内向右的单位向量，与 <paramref name="v"/> 正交。</param>
        /// <param name="v">融合截面内向上的单位向量，与 <paramref name="u"/> 正交。</param>
        /// <param name="fitTolerance">拟合内点到三维直线的最大垂直距离，单位毫米，须为有限正数。</param>
        /// <returns>拟合直线投影、双路均值点、未参与配对的原始投影点及处理状态。</returns>
        internal static LaserFusion Create(CameraFrame[] frames, ProjectedPoint[][] section, int referenceCamera,
            Point3D origin, Vector3D u, Vector3D v, double fitTolerance)
        {
            var result = new LaserFusion { Unmatched = section };
            string camera = $"Cam{referenceCamera + 1}";
            var cloud = frames[referenceCamera].Cloud;
            var fit = FitLine(cloud, fitTolerance, out int inlierCount);
            if (!fit.HasValue)
            {
                result.Message = $"{camera} 无法在 {fitTolerance:G} mm 距离阈值内拟合直线，显示两路原始投影点。";
                return result;
            }

            Vector3D startOffset = fit.Value.Start - origin, endOffset = fit.Value.End - origin;
            var start = new Point(Vector3D.DotProduct(startOffset, u), Vector3D.DotProduct(startOffset, v));
            var end = new Point(Vector3D.DotProduct(endOffset, u), Vector3D.DotProduct(endOffset, v));
            Vector tangent = end - start;
            string fitSummary = $"参考 {camera}　拟合保留 {inlierCount}/{cloud.Length} 点，剔除 {cloud.Length - inlierCount} 点";
            if (tangent.Length <= CoordinateTolerance)
            {
                result.Message = $"{fitSummary}　拟合直线投影退化为一点，显示两路原始投影点。";
                return result;
            }

            result.Line = (start, end);
            tangent.Normalize();
            result.Points = Fuse(section, referenceCamera, frames[1 - referenceCamera].Pixels, start, tangent, out result.Unmatched);
            result.Message = $"{fitSummary}　融合点 {result.Points.Length} 个，保留原始投影点 " +
                $"{result.Unmatched[0].Length + result.Unmatched[1].Length} 个";
            return result;
        }

        /// <summary>
        /// 用 RANSAC 筛选参考相机的拟合内点，再用正交最小二乘细化直线。
        /// 重算细化直线的内点范围，避免远离直线的点改变朝向或拉长显示线段。
        /// </summary>
        /// <param name="cloud">同一相机、同一帧内反投影到标定光平面的三维点，单位毫米。忽略非有限点。</param>
        /// <param name="tolerance">点到候选或细化直线允许的最大垂直距离，单位毫米，须为有限正数。</param>
        /// <param name="inlierCount">输出细化直线通过距离筛选的点数。拟合失败时为 0。</param>
        /// <returns>细化后内点在直线上的投影端点。有效点不足、无占多数的内点或主轴无法确定时为空。</returns>
        private static (Point3D Start, Point3D End)? FitLine(Point3D[] cloud, double tolerance, out int inlierCount)
        {
            inlierCount = 0;
            var points = cloud.Where(point => IsFinite(point.X) && IsFinite(point.Y) && IsFinite(point.Z)).ToArray();
            if (points.Length < 2) return null;

            // 仅有两个不同点时可直接成线。点数更多时要求至少三个内点且占多数，避免从噪声中任选两点成线。
            int minimumInliers = points.Length == 2 ? 2 : Math.Max(3, points.Length / 2 + 1);
            double toleranceSquared = tolerance * tolerance;
            int bestCount = 0;
            double bestError = double.PositiveInfinity;
            var bestOrigin = new Point3D();
            var bestAxis = new Vector3D();
            foreach (var (first, second) in CandidatePairs(points.Length))
            {
                Point3D origin = points[first];
                Vector3D axis = points[second] - origin;
                if (axis.LengthSquared <= CoordinateTolerance * CoordinateTolerance) continue;
                axis.Normalize();

                int count = 0;
                double error = 0;
                foreach (Point3D point in points)
                {
                    // 叉积长度是点到单位方向直线的垂直距离，可统一处理竖直和倾斜直线。
                    double distanceSquared = Vector3D.CrossProduct(point - origin, axis).LengthSquared;
                    if (distanceSquared <= toleranceSquared)
                    {
                        count++;
                        error += distanceSquared;
                    }
                }
                if (count < bestCount || count == bestCount && error >= bestError) continue;
                bestCount = count;
                bestError = error;
                bestOrigin = origin;
                bestAxis = axis;
            }
            if (bestCount < minimumInliers) return null;

            var inliers = points.Where(point => Vector3D.CrossProduct(point - bestOrigin, bestAxis).LengthSquared <= toleranceSquared).ToArray();
            var refined = FitLeastSquares(inliers);
            if (!refined.HasValue) return null;

            var (center, direction) = refined.Value;
            double minimum = double.PositiveInfinity, maximum = double.NegativeInfinity;
            int retained = 0;
            foreach (Point3D point in points)
            {
                Vector3D offset = point - center;
                if (Vector3D.CrossProduct(offset, direction).LengthSquared > toleranceSquared) continue;
                double along = Vector3D.DotProduct(offset, direction);
                minimum = Math.Min(minimum, along);
                maximum = Math.Max(maximum, along);
                retained++;
            }
            if (retained < minimumInliers || maximum - minimum <= CoordinateTolerance) return null;
            inlierCount = retained;
            return (center + minimum * direction, center + maximum * direction);
        }

        /// <summary>生成 RANSAC 的候选点对。小点集穷举，大点集使用固定种子采样，使同一输入的结果可复现。</summary>
        /// <param name="pointCount">已去除非有限点的点数，至少为 2。</param>
        /// <returns>构造候选三维直线的两个不同索引。索引范围为 0 到点数减 1。</returns>
        private static IEnumerable<(int First, int Second)> CandidatePairs(int pointCount)
        {
            if (pointCount <= 20)
            {
                for (int first = 0; first < pointCount - 1; first++)
                    for (int second = first + 1; second < pointCount; second++)
                        yield return (first, second);
                yield break;
            }

            var random = new Random(0);
            // 固定候选数量使大点集的评分开销随点数线性增长。
            for (int i = 0; i < 192; i++)
            {
                int first = random.Next(pointCount);
                int second = random.Next(pointCount - 1);
                if (second >= first) second++;
                yield return (first, second);
            }
        }

        /// <summary>
        /// 从共面的拟合内点得到光平面的正交基，再取平面协方差最大主轴，使正交最小二乘统一处理竖直线和斜线。
        /// </summary>
        /// <param name="points">通过 RANSAC 距离筛选的共面三维点，单位毫米，至少有两个有限点。</param>
        /// <returns>经过内点质心的三维直线，包含毫米坐标的质心和单位方向。散布或主轴方向不足时为空。</returns>
        private static (Point3D Center, Vector3D Axis)? FitLeastSquares(Point3D[] points)
        {
            Point3D anchor = points[0];
            var axis = new Vector3D();
            var sum = new Vector3D();
            foreach (Point3D point in points)
            {
                Vector3D offset = point - anchor;
                sum += offset;
                if (offset.LengthSquared > axis.LengthSquared) axis = offset;
            }
            if (axis.Length <= CoordinateTolerance) return null;
            axis.Normalize();
            Point3D center = anchor + sum / points.Length;

            var planeNormal = new Vector3D();
            foreach (Point3D point in points)
            {
                Vector3D cross = Vector3D.CrossProduct(axis, point - anchor);
                if (cross.LengthSquared > planeNormal.LengthSquared) planeNormal = cross;
            }
            // 共线点无需确定光平面方向。非共线点用离初始轴最远的点建基，减少舍入误差。
            if (planeNormal.Length > CoordinateTolerance)
            {
                planeNormal.Normalize();
                Vector3D second = Vector3D.CrossProduct(planeNormal, axis);
                double xx = 0, xy = 0, yy = 0;
                foreach (Point3D point in points)
                {
                    Vector3D offset = point - center;
                    double x = Vector3D.DotProduct(offset, axis), y = Vector3D.DotProduct(offset, second);
                    xx += x * x;
                    xy += x * y;
                    yy += y * y;
                }
                // 两个主方差在浮点容差内相等时，拟合直线的朝向不唯一。
                if (Math.Abs(xx - yy) + 2 * Math.Abs(xy) <= 1e-12 * (xx + yy)) return null;
                double angle = 0.5 * Math.Atan2(2 * xy, xx - yy);
                axis = axis * Math.Cos(angle) + second * Math.Sin(angle);
            }

            return (center, axis);
        }

        /// <summary>
        /// 以参考相机的实际点定义采样位置，在同一切向坐标处找另一相机的法向交点，
        /// 再对两点的有符号法向坐标取等权均值，并保留未被最终匹配使用的原始点。
        /// </summary>
        /// <param name="section">按 Cam1、Cam2 排列的原始截面点，单位毫米，每路允许为空数组并保持采集顺序。</param>
        /// <param name="referenceCamera">提供参考切向采样的相机索引，0 为 Cam1，1 为 Cam2。</param>
        /// <param name="pixels">另一相机提取的亚像素坐标，与该路投影点一一对应，列坐标用于判断连续采样。</param>
        /// <param name="origin">拟合直线投影的一个端点，在 U、V 坐标中以毫米表示。</param>
        /// <param name="tangent">截面内拟合直线的单位切向量，用于计算法线位置。</param>
        /// <param name="unmatched">输出从未用于生成融合点的原始投影点，保持 Cam1、Cam2 和采集顺序。</param>
        /// <returns>有双路支持的融合点。缺列处跳过插值，投影分支重叠时选择法向距离最近的对应点。</returns>
        private static Point[] Fuse(ProjectedPoint[][] section, int referenceCamera, Point[] pixels, Point origin, Vector tangent,
            out ProjectedPoint[][] unmatched)
        {
            int otherCamera = 1 - referenceCamera;
            var reference = section[referenceCamera];
            var other = section[otherCamera];
            var normal = new Vector(-tangent.Y, tangent.X);
            // 在拟合直线的局部坐标中，横坐标相同的点位于同一条法线上，纵坐标是有符号的法向距离。
            var samples = reference.Select((point, index) => (Offset: point.Plane - origin, Index: index))
                .Select(sample => (Position: new Point(Vector.Multiply(sample.Offset, tangent), Vector.Multiply(sample.Offset, normal)), sample.Index))
                .Where(sample => IsFinite(sample.Position.X) && IsFinite(sample.Position.Y)).OrderBy(sample => sample.Position.X).ToArray();
            var matched = new (double Across, int First, int Second)?[samples.Length];
            var previous = (Position: new Point(double.NaN, double.NaN), Index: -1);
            for (int i = 0; i < other.Length; i++)
            {
                Vector offset = other[i].Plane - origin;
                var current = (Position: new Point(Vector.Multiply(offset, tangent), Vector.Multiply(offset, normal)), Index: i);
                if (IsFinite(current.Position.X) && IsFinite(current.Position.Y))
                {
                    MatchSegment(samples, matched, current, current);
                    // GB 每个采集列提取至多一个点。只在相邻列间插值，避免跨越缺失的激光段。
                    if (i > 0 && Math.Abs(pixels[i].X - pixels[i - 1].X) == 1 &&
                        IsFinite(previous.Position.X) && IsFinite(previous.Position.Y))
                        MatchSegment(samples, matched, previous, current);
                }
                previous = current;
            }

            var fused = new List<Point>(samples.Length);
            bool[][] used = { new bool[section[0].Length], new bool[section[1].Length] };
            for (int i = 0; i < samples.Length; i++)
            {
                if (!matched[i].HasValue) continue;
                var pair = matched[i].Value;
                var sample = samples[i];
                used[referenceCamera][sample.Index] = true;
                used[otherCamera][pair.First] = true;
                used[otherCamera][pair.Second] = true;
                fused.Add(origin + sample.Position.X * tangent + (sample.Position.Y / 2 + pair.Across / 2) * normal);
            }
            unmatched = section.Select((camera, index) => camera.Where((point, i) => !used[index][i]).ToArray()).ToArray();
            return fused.ToArray();
        }

        /// <summary>
        /// 用二分查找定位线段切向范围内的首个参考点，逐一计算其法向交点。
        /// 同一法线有多个交点时保留离参考点最近的一个，避免将不同轮廓分支直接平均。
        /// </summary>
        /// <param name="samples">按切向坐标升序排列的参考点，含毫米制切向、法向距离及原始投影索引。</param>
        /// <param name="matched">就地更新每个参考点的最近交点，含法向距离（毫米）及有非零贡献的采样索引。无交点时为空。</param>
        /// <param name="first">另一相机的线段首点，含同一切向及法向坐标（毫米）及原始投影索引。</param>
        /// <param name="second">另一相机的线段末点，同样含坐标及原始投影索引。与首点相同时，仅处理该实际采样点。</param>
        private static void MatchSegment((Point Position, int Index)[] samples, (double Across, int First, int Second)?[] matched,
            (Point Position, int Index) first, (Point Position, int Index) second)
        {
            double from = Math.Min(first.Position.X, second.Position.X) - CoordinateTolerance;
            double to = Math.Max(first.Position.X, second.Position.X) + CoordinateTolerance;
            int lower = 0, upper = samples.Length;
            while (lower < upper)
            {
                int middle = lower + (upper - lower) / 2;
                if (samples[middle].Position.X < from) lower = middle + 1;
                else upper = middle;
            }

            double span = second.Position.X - first.Position.X;
            double acrossChange = second.Position.Y - first.Position.Y;
            for (int i = lower; i < samples.Length && samples[i].Position.X <= to; i++)
            {
                Point sample = samples[i].Position;
                // 线段近似平行于法向时，选择线段上离参考点最近的位置，避免除以接近零的切向跨度。
                double fraction = Math.Abs(span) > CoordinateTolerance
                    ? (sample.X - first.Position.X) / span
                    : acrossChange == 0 ? 0 : (sample.Y - first.Position.Y) / acrossChange;
                fraction = Math.Max(0, Math.Min(1, fraction));
                double across = first.Position.Y + fraction * acrossChange;
                var currentMatch = matched[i];
                if (currentMatch.HasValue && Math.Abs(across - sample.Y) >= Math.Abs(currentMatch.Value.Across - sample.Y)) continue;
                // 正好命中端点时只使用该采样。线段内部的插值同时使用两端原始点。
                matched[i] = (across, fraction < 1 ? first.Index : second.Index, fraction > 0 ? second.Index : first.Index);
            }
        }

        /// <summary>检查坐标分量能否参与拟合或交点计算，避免无效值传播到截面图。</summary>
        /// <param name="value">需检查的坐标分量，单位毫米。</param>
        /// <returns>有限数值返回真，NaN 或正负无穷返回假。</returns>
        private static bool IsFinite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
