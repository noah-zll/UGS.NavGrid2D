using System.Collections.Generic;
using UnityEngine;

namespace UGS.NavGrid2D
{
    /// <summary>网格路径平滑：string pulling + 视线（LOS）校验，按层分段处理。</summary>
    /// <remarks>
    /// 跨层处（相邻格层号不同，即门户穿越）强制断开，不做跨层拉直。
    /// 视线只看几何可通行性，不查人群：人群在寻路里只是"贵"，把它当墙做视线校验
    /// 会让平滑结果随站位跳变（同一份格路径，每次平滑出来的拐点都不一样）。
    /// </remarks>
    public static class PathSmoother
    {
        /// <summary>主线程共用实例。后台寻路线程各自持有 <see cref="PathSmootherContext"/>，不会走这里。</summary>
        private static readonly PathSmootherContext Default = new PathSmootherContext();

        /// <summary>
        /// 把格序列平滑成路点（含起点）。
        /// </summary>
        /// <param name="startPoint">真实起点（不是起点格心）。</param>
        /// <param name="exactGoal">true 时用 <paramref name="goalPoint"/> 作为真实终点，否则用末尾格心。</param>
        public static void Smooth(NavGrid grid, List<int> cells, int areaMask, float radius,
            Vector2 startPoint, bool exactGoal, Vector2 goalPoint, List<NavPathPoint> result)
        {
            Default.Smooth(grid, cells, areaMask, radius, startPoint, exactGoal, goalPoint, result);
        }

        /// <summary>同一层内两点之间是否全程可通行（DDA 逐格）。</summary>
        public static bool HasLineOfSight(NavGrid grid, int layer, Vector2 from, Vector2 to, int areaMask,
            float radius)
        {
            return Default.HasLineOfSight(grid, layer, from, to, areaMask, radius);
        }
    }

    /// <summary>
    /// 平滑用的可复用缓冲。
    /// 原来这些列表是 static，后台线程并行寻路时会互相覆盖，所以抽成实例：
    /// 一个线程一个实例，静态 API 用主线程那一份。
    /// </summary>
    internal sealed class PathSmootherContext
    {
        private readonly List<Vector2> _rawPoints = new List<Vector2>(512);
        private readonly List<int> _rawLayers = new List<int>(512);

        public void Smooth(NavGrid grid, List<int> cells, int areaMask, float radius,
            Vector2 startPoint, bool exactGoal, Vector2 goalPoint, List<NavPathPoint> result)
        {
            result.Clear();

            int count = cells.Count;
            if (count == 0)
            {
                return;
            }

            _rawPoints.Clear();
            _rawLayers.Clear();
            for (int i = 0; i < count; i++)
            {
                int index = cells[i];
                _rawPoints.Add(grid.CellCenter(grid.CellOf(index)));
                _rawLayers.Add(grid.LayerOf(index));
            }

            // 首尾换成真实坐标：平滑结果会被单位原样照着走，而单位实际站在格内任意位置。
            // 用格心做校验等于"从格心出发能过"，贴着墙转角时格心能过的直线换个起点就切进墙里，
            // 表现就是"路径明明有、却从有墙的地方过去"。
            _rawPoints[0] = startPoint;
            if (exactGoal && count > 1)
            {
                _rawPoints[count - 1] = goalPoint;
            }

            if (count == 1)
            {
                result.Add(new NavPathPoint(exactGoal ? goalPoint : startPoint, _rawLayers[0]));
                return;
            }

            int runStart = 0;
            while (runStart < count)
            {
                int layer = _rawLayers[runStart];
                int runEnd = runStart;
                while (runEnd + 1 < count && _rawLayers[runEnd + 1] == layer)
                {
                    runEnd++;
                }

                // 每段起点都要保留：跨层段的第一个点就是门户落地格
                result.Add(new NavPathPoint(_rawPoints[runStart], layer));

                int anchor = runStart;
                while (anchor < runEnd)
                {
                    int farthest = anchor + 1;
                    for (int probe = runEnd; probe > anchor + 1; probe--)
                    {
                        if (HasLineOfSight(grid, layer, _rawPoints[anchor], _rawPoints[probe], areaMask, radius))
                        {
                            farthest = probe;
                            break;
                        }
                    }

                    result.Add(new NavPathPoint(_rawPoints[farthest], layer));
                    anchor = farthest;
                }

                runStart = runEnd + 1;
            }
        }

        /// <summary>
        /// 同一层内两点之间是否全程可通行。
        /// </summary>
        /// <remarks>
        /// 逐格穿过（DDA）而不是按固定步长采样：采样会漏掉"擦着建筑角"的情况
        /// ——两端采样点都落在可走格，但线段刚好切过挡块的一角，
        /// 单位走过去后当前格被判不可走，上层把它纠正回最近可走格，表现为原地抽搐。
        /// </remarks>
        public bool HasLineOfSight(NavGrid grid, int layer, Vector2 from, Vector2 to, int areaMask,
            float radius)
        {
            int layerOffset = layer * grid.LayerCellCount;
            int side = grid.Side;
            int clearanceNeed = NavGrid.ClearanceNeed(radius);

            bool CellPassable(int cx, int cy)
            {
                return grid.IsPassableWithClearance(layerOffset + cx * side + cy, areaMask, clearanceNeed);
            }

            // 通道格只能顺着轴穿：拉直线时也要遵守，否则平滑会把一条穿门的路径
            // 拉成斜线，斜着跨过并排的门口。
            bool CellStepAllowed(int fx, int fy, int tx, int ty)
            {
                if (tx < 0 || tx >= side || ty < 0 || ty >= side)
                {
                    return false;
                }

                return grid.AllowsStep(layerOffset + fx * side + fy, layerOffset + tx * side + ty, tx - fx, ty - fy);
            }

            float cellSize = grid.Settings.CellSize;
            float halfWorld = grid.Settings.WorldHalf;

            // 世界坐标 → 连续格坐标（格 i 覆盖 [i, i+1)）
            float fx0 = (from.x + halfWorld) / cellSize;
            float fy0 = (from.y + halfWorld) / cellSize;
            float fx1 = (to.x + halfWorld) / cellSize;
            float fy1 = (to.y + halfWorld) / cellSize;

            int x = Mathf.Clamp(Mathf.FloorToInt(fx0), 0, side - 1);
            int y = Mathf.Clamp(Mathf.FloorToInt(fy0), 0, side - 1);
            int endX = Mathf.Clamp(Mathf.FloorToInt(fx1), 0, side - 1);
            int endY = Mathf.Clamp(Mathf.FloorToInt(fy1), 0, side - 1);

            float dx = fx1 - fx0;
            float dy = fy1 - fy0;
            int stepX = dx >= 0f ? 1 : -1;
            int stepY = dy >= 0f ? 1 : -1;
            float tDeltaX = dx != 0f ? Mathf.Abs(1f / dx) : float.PositiveInfinity;
            float tDeltaY = dy != 0f ? Mathf.Abs(1f / dy) : float.PositiveInfinity;
            float tMaxX = dx != 0f
                ? (stepX > 0 ? x + 1 - fx0 : fx0 - x) / Mathf.Abs(dx)
                : float.PositiveInfinity;
            float tMaxY = dy != 0f
                ? (stepY > 0 ? y + 1 - fy0 : fy0 - y) / Mathf.Abs(dy)
                : float.PositiveInfinity;

            // 正常走过格数上限；多余几次留给浮点误差
            int guard = Mathf.Abs(endX - x) + Mathf.Abs(endY - y) + 4;

            // 起点所在格不参与判定：单位已经站在那里了（可能刚被新墙/建筑压住，
            // 也可能正卡在门口）。要求它"可站"会让所有从这种位置出发的路径都变成不可走，
            // 单位就永远出不来。真正要保证的是"从当前位置直线走出去的路上不再穿墙"。
            bool skipStartCell = true;

            while (true)
            {
                if (!skipStartCell && !CellPassable(x, y))
                {
                    return false;
                }

                skipStartCell = false;

                if (x == endX && y == endY)
                {
                    return true;
                }

                if (guard-- <= 0)
                {
                    // 正常不会走到这里（每步都朝终点推一格）；真到了说明判定已不可靠，
                    // 保守返回 false，宁可让上层换一条路，也不要放行一条可能穿墙的直线。
                    return false;
                }

                if (tMaxX < tMaxY - 1e-6f)
                {
                    if (!CellStepAllowed(x, y, x + stepX, y))
                    {
                        return false;
                    }

                    x += stepX;
                    tMaxX += tDeltaX;
                }
                else if (tMaxY < tMaxX - 1e-6f)
                {
                    if (!CellStepAllowed(x, y, x, y + stepY))
                    {
                        return false;
                    }

                    y += stepY;
                    tMaxY += tDeltaY;
                }
                else
                {
                    // 线段正好穿过四格交界的角点：另外两个正交格也要能站住，
                    // 否则这一步就是"贴着挡块角挤过去"，实际走不了
                    if (x + stepX < 0 || x + stepX >= side || y + stepY < 0 || y + stepY >= side ||
                        !CellPassable(x + stepX, y) || !CellPassable(x, y + stepY))
                    {
                        return false;
                    }

                    // 斜着跨格：通道格不允许被斜穿
                    if (!CellStepAllowed(x, y, x + stepX, y + stepY))
                    {
                        return false;
                    }

                    x += stepX;
                    y += stepY;
                    tMaxX += tDeltaX;
                    tMaxY += tDeltaY;
                }

                if (x < 0 || x >= side || y < 0 || y >= side)
                {
                    return false;
                }
            }
        }
    }
}