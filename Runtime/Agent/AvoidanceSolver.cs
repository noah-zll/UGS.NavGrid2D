using System.Collections.Generic;
using UnityEngine;

namespace UGS.NavGrid2D
{
    /// <summary>
    /// 局部避障：ORCA（互惠速度障碍）+ 硬性分离。
    /// </summary>
    /// <remarks>
    /// 原来的做法是"16 个候选方向逐个打分取最优"。拥挤时左右两个对称方向的得分几乎相等，
    /// 邻居稍微动一下排序就翻转，于是逐帧在 ±22.5° 之间翻边——表现就是原地抖、来回换向；
    /// 而且最优解还会让"速度倍率"逐帧变化（一帧走一帧停）。
    ///
    /// ORCA 把问题放到速度空间里求：每个邻居给出一条半平面约束，要求"在 timeHorizon 内不撞上它"，
    /// 然后取离期望速度最近、又满足全部约束的速度。约束是连续的，不存在候选翻转；
    /// 双方各让一半（互惠），所以也不会顶牛。
    /// 静态墙不在 ORCA 里，由 <see cref="SlideAlongObstacle"/> 退化成沿墙单轴滑动。
    /// </remarks>
    public static class AvoidanceSolver
    {
        /// <summary>预判时长（秒）：这段时间内不会撞上邻居。</summary>
        private const float TimeHorizon = 1.6f;

        /// <summary>数值精度。</summary>
        private const float Epsilon = 0.00001f;

        /// <summary>邻居查询余量（世界单位）。</summary>
        private const float NeighborMargin = 2.5f;

        /// <summary>
        /// 近似正面相遇的判定正弦值（sin）：相对位置与相对速度夹角小于该值时算平局，
        /// 左右两条切线腿几乎等价，固定选一边以免逐帧翻边。
        /// </summary>
        private const float TieBreakSine = 0.08f;

        /// <summary>
        /// 硬性分离的最大移动速度（世界单位/秒）。
        /// 不能按"一帧固定一小段"（+0.02）来限幅：帧率越高挪得越频繁，站立单位每秒会被挪一两个单位，
        /// 校正方向稍有变化就是高频抖动。按速度分摊到多帧，表现是慢慢挤开。
        /// </summary>
        private const float SeparationSpeed = 1.2f;

        /// <summary>分离的收敛速率（1/秒）：每帧只纠正重叠量的一部分，轻微贴合不会一下就全速弹开。</summary>
        private const float SeparationRate = 8f;

        /// <summary>约束无解时（密集堆叠）沿期望方向保留的速度比例。</summary>
        private const float InfeasibleSpeedFactor = 0.5f;

        /// <summary>
        /// 和邻居的重叠达到这个比例（重叠量 / 半径和）就算"深叠"。
        /// </summary>
        private const float DeepOverlapRatio = 0.35f;

        /// <summary>深叠时保留的期望速度比例：只留一点推力，主要靠硬性分离把人压开。</summary>
        private const float InPileSpeedFactor = 0.15f;

        /// <summary>速度空间的约束线：可行域在方向左侧，即 det(Direction, x - Point) >= 0。</summary>
        private struct Line
        {
            public Vector2 Point;
            public Vector2 Direction;
        }

        private static readonly List<GridAgent> Neighbors = new List<GridAgent>(32);
        private static readonly Line[] OrcaLines = new Line[256];

        /// <summary>在给定期望速度的基础上，解一个不会撞上邻居的速度。</summary>
        public static Vector2 Solve(NavGridSystem system, GridAgent agent, Vector2 desiredVelocity)
        {
            float speed = desiredVelocity.magnitude;
            if (system == null || speed < 0.01f)
            {
                return desiredVelocity;
            }

            // 预判范围内的邻居都要查：距离上限按时域和速度放大
            float queryRadius = Mathf.Max(agent.Radius + NeighborMargin, agent.Radius + speed * TimeHorizon);
            system.QueryNeighbors(agent, queryRadius, Neighbors);
            if (Neighbors.Count == 0)
            {
                return desiredVelocity;
            }

            // 深叠时先让位：和邻居已经重叠得比较厉害时，朝目标硬顶没有意义——
            // 前进的这点位移会被硬性分离原样推回来，每帧一进一退就是原地抖。
            // 降到很低的速度，让分离先把人压开；压开之后自然恢复。
            if (HasDeepOverlap(agent))
            {
                return SlideAlongObstacle(system, agent, desiredVelocity * InPileSpeedFactor);
            }

            int lineCount = BuildLines(agent);
            if (lineCount == 0)
            {
                return desiredVelocity;
            }

            int failedLine = LinearProgram2(OrcaLines, lineCount, speed, desiredVelocity, false,
                out Vector2 velocity);

            if (failedLine < lineCount)
            {
                // 约束互相矛盾（堆成一团时很常见）：不再求"最大违约量最小"的解——
                // 那一组约束本身在几个方向之间互相拉扯，最优解会随"最差的那条约束"逐帧换边，
                // 解出来的方向绕着圈转，表现就是原地打转、来回换向。
                // 直接沿期望方向降速前进，重叠交给硬性分离，方向是确定的。
                velocity = desiredVelocity * InfeasibleSpeedFactor;
            }

            return SlideAlongObstacle(system, agent, velocity);
        }

        /// <summary>是否和某个邻居叠得比较深（重叠量超过半径和的 <see cref="DeepOverlapRatio"/>）。</summary>
        private static bool HasDeepOverlap(GridAgent agent)
        {
            Vector2 position = agent.Position;

            for (int i = 0; i < Neighbors.Count; i++)
            {
                GridAgent other = Neighbors[i];

                if (agent.GroupId >= 0 && other.GroupId == agent.GroupId)
                {
                    continue;
                }

                float combinedRadius = agent.Radius + other.Radius;
                if (combinedRadius <= 0.0001f)
                {
                    continue;
                }

                float distance = (other.Position - position).magnitude;
                if (combinedRadius - distance >= combinedRadius * DeepOverlapRatio)
                {
                    return true;
                }
            }

            return false;
        }

        /// <summary>按 RVO2 的方式，为每个邻居构造一条 ORCA 半平面。</summary>
        private static int BuildLines(GridAgent agent)
        {
            int lineCount = 0;

            Vector2 position = agent.Position;
            Vector2 velocity = agent.Velocity;
            float invTimeHorizon = 1f / TimeHorizon;

            for (int i = 0; i < Neighbors.Count && lineCount < OrcaLines.Length; i++)
            {
                GridAgent other = Neighbors[i];

                // 同一阵型的成员不互相绕：前后排贴身并进时，
                // 前排队友永远在"前进方向 1 个单位"上，会被判成被堵，整队一停一顿。
                if (agent.GroupId >= 0 && other.GroupId == agent.GroupId)
                {
                    continue;
                }

                float combinedRadius = agent.Radius + other.Radius;
                if (combinedRadius <= 0.0001f)
                {
                    continue;
                }

                Vector2 relativePosition = other.Position - position;
                Vector2 relativeVelocity = velocity - other.Velocity;
                float distSqr = relativePosition.sqrMagnitude;
                float combinedRadiusSqr = combinedRadius * combinedRadius;

                Line line;
                Vector2 u;

                if (distSqr > combinedRadiusSqr)
                {
                    Vector2 w = relativeVelocity - invTimeHorizon * relativePosition;
                    float wLengthSqr = w.sqrMagnitude;
                    float dotProduct1 = Vector2.Dot(w, relativePosition);

                    if (dotProduct1 < 0f && dotProduct1 * dotProduct1 > combinedRadiusSqr * wLengthSqr)
                    {
                        // 投影在截断圆上（即将正面撞上）：沿圆周切线避让
                        float wLength = Mathf.Sqrt(wLengthSqr);
                        Vector2 unitW = wLength > Epsilon ? w / wLength : new Vector2(0f, -1f);
                        line.Direction = new Vector2(unitW.y, -unitW.x);
                        u = (combinedRadius * invTimeHorizon - wLength) * unitW;
                    }
                    else
                    {
                        // 投影在两条切线腿上（会擦着过去）：沿切线避让
                        float leg = Mathf.Sqrt(distSqr - combinedRadiusSqr);

                        // 正面相遇时 det 只剩噪声级大小，双方互相挤开的微小横向偏移会让它
                        // 逐帧翻符号，于是"从左绕"和"从右绕"来回切换（表现是左右甩头）。
                        // 在这个近似平局的窄带里固定选边：按双方 Id 取一个对称的符号，
                        // 两人算出来一致，不会各绕一边。
                        float det = Det(relativePosition, w);
                        if (Mathf.Abs(det) <= TieBreakSine * Mathf.Sqrt(distSqr * wLengthSqr))
                        {
                            det = ((agent.Id ^ other.Id) & 1) == 0 ? 1f : -1f;
                        }

                        if (det > 0f)
                        {
                            line.Direction = new Vector2(
                                relativePosition.x * leg - relativePosition.y * combinedRadius,
                                relativePosition.x * combinedRadius + relativePosition.y * leg) / distSqr;
                        }
                        else
                        {
                            line.Direction = -new Vector2(
                                relativePosition.x * leg + relativePosition.y * combinedRadius,
                                -relativePosition.x * combinedRadius + relativePosition.y * leg) / distSqr;
                        }

                        float dotProduct2 = Vector2.Dot(relativeVelocity, line.Direction);
                        u = dotProduct2 * line.Direction - relativeVelocity;
                    }
                }
                else
                {
                    // 已经叠在一起（大群堆叠时占绝大多数）：不参与速度规划，交给硬性分离慢慢压开。
                    // 这种邻居给出的约束要求"以好几倍自身速度分开"，几十条叠在一起必然无解，
                    // 解出来的方向逐帧乱跳——这正是原地抖、来回换向的来源。
                    continue;
                }

                // 责任分摊：优先级低的让得多、优先级高的让得少；同级各让一半（互惠）
                line.Point = velocity + GetResponsibilityShare(agent, other) * u;
                OrcaLines[lineCount++] = line;
            }

            return lineCount;
        }

        /// <summary>自己在这对冲突里承担的避让比例。</summary>
        private static float GetResponsibilityShare(GridAgent agent, GridAgent other)
        {
            if (other.AvoidancePriority < agent.AvoidancePriority)
            {
                return 0.65f;
            }

            if (other.AvoidancePriority > agent.AvoidancePriority)
            {
                return 0.35f;
            }

            return 0.5f;
        }

        #region 线性规划（RVO2 同款）

        /// <summary>
        /// 求满足 0..lineCount-1 条约束、且离 optVelocity 最近的速度。
        /// 返回第一条无法满足的约束下标；全部满足时返回 lineCount。
        /// </summary>
        private static int LinearProgram2(Line[] lines, int lineCount, float radius, Vector2 optVelocity,
            bool directionOpt, out Vector2 result)
        {
            if (directionOpt)
            {
                result = optVelocity * radius;
            }
            else if (optVelocity.sqrMagnitude > radius * radius)
            {
                result = optVelocity.normalized * radius;
            }
            else
            {
                result = optVelocity;
            }

            for (int i = 0; i < lineCount; i++)
            {
                if (Det(lines[i].Direction, lines[i].Point - result) > 0f)
                {
                    Vector2 tempResult = result;

                    if (!LinearProgram1(lines, i, radius, optVelocity, directionOpt, ref result))
                    {
                        result = tempResult;
                        return i;
                    }
                }
            }

            return lineCount;
        }

        /// <summary>在速度圆盘上、满足 0..lineNo-1 条约束的前提下，求离 optVelocity 最近的点。</summary>
        private static bool LinearProgram1(Line[] lines, int lineNo, float radius, Vector2 optVelocity,
            bool directionOpt, ref Vector2 result)
        {
            Line line = lines[lineNo];
            float dotProduct = Vector2.Dot(line.Point, line.Direction);
            float discriminant = dotProduct * dotProduct + radius * radius - line.Point.sqrMagnitude;
            if (discriminant < 0f)
            {
                return false;
            }

            float sqrtDiscriminant = Mathf.Sqrt(discriminant);
            float tLeft = -dotProduct - sqrtDiscriminant;
            float tRight = -dotProduct + sqrtDiscriminant;

            for (int i = 0; i < lineNo; i++)
            {
                Line other = lines[i];
                float denominator = Det(line.Direction, other.Direction);
                float numerator = Det(other.Direction, line.Point - other.Point);

                if (Mathf.Abs(denominator) <= Epsilon)
                {
                    // 平行：如果约束方向相反，说明无解
                    if (numerator < 0f)
                    {
                        return false;
                    }

                    continue;
                }

                float t = numerator / denominator;
                if (denominator >= 0f)
                {
                    tRight = Mathf.Min(tRight, t);
                }
                else
                {
                    tLeft = Mathf.Max(tLeft, t);
                }

                if (tLeft > tRight)
                {
                    return false;
                }
            }

            if (directionOpt)
            {
                result = tRight > 0f
                    ? line.Point + tRight * line.Direction
                    : line.Point + tLeft * line.Direction;
            }
            else
            {
                float t = Vector2.Dot(line.Direction, optVelocity - line.Point);

                if (t > tRight)
                {
                    result = line.Point + tRight * line.Direction;
                }
                else if (t < tLeft)
                {
                    result = line.Point + tLeft * line.Direction;
                }
                else
                {
                    result = line.Point + t * line.Direction;
                }
            }

            return true;
        }

        /// <summary>二维叉积。</summary>
        private static float Det(Vector2 a, Vector2 b)
        {
            return a.x * b.y - a.y * b.x;
        }

        #endregion

        /// <summary>
        /// ORCA 只处理单位之间的避碰，静态墙要自己躲：
        /// 解出来的速度如果会撞墙，就退化成沿墙的单轴滑动。
        /// </summary>
        private static Vector2 SlideAlongObstacle(NavGridSystem system, GridAgent agent, Vector2 velocity)
        {
            float speed = velocity.magnitude;
            if (speed < 0.01f)
            {
                return velocity;
            }

            Vector2 position = agent.Position;
            float lookAhead = Mathf.Max(agent.Radius * 2f, 1f);
            Vector2 direction = velocity / speed;

            if (system.IsPassable(position + direction * lookAhead, agent.AreaMask, agent.Radius))
            {
                return velocity;
            }

            Vector2 xSlide = new Vector2(velocity.x, 0f);
            if (Mathf.Abs(xSlide.x) > 0.01f &&
                system.IsPassable(position + new Vector2(Mathf.Sign(xSlide.x) * lookAhead, 0f),
                    agent.AreaMask, agent.Radius))
            {
                return xSlide;
            }

            Vector2 ySlide = new Vector2(0f, velocity.y);
            if (Mathf.Abs(ySlide.y) > 0.01f &&
                system.IsPassable(position + new Vector2(0f, Mathf.Sign(ySlide.y) * lookAhead),
                    agent.AreaMask, agent.Radius))
            {
                return ySlide;
            }

            // 三面都堵死：减速，交给 GridAgent 的落点拦截
            return velocity * 0.3f;
        }

        /// <summary>
        /// 硬性分离：已经和人叠在一起时按重叠量把位置推开。
        /// ORCA 只保证"不再往里撞"，深重叠还是要有位置层面的纠正。
        /// 这里只改位置、不动速度——速度是"逻辑上的移动方向"，分离时顺手改它会让朝向跟着乱跳。
        /// </summary>
        public static void ResolveOverlap(NavGridSystem system, GridAgent agent, float dt)
        {
            if (system == null)
            {
                return;
            }

            system.QueryNeighbors(agent, agent.Radius * 2f + 0.5f, Neighbors);
            if (Neighbors.Count == 0)
            {
                return;
            }

            float deadZone = system.Settings.OverlapDeadZone;
            Vector2 position = agent.Position;
            Vector2 correction = Vector2.zero;

            for (int i = 0; i < Neighbors.Count; i++)
            {
                GridAgent other = Neighbors[i];

                // 同一阵型的成员之间不做硬性分离：阵位本身按间距排好，不会真叠在一起；
                // 转向/换位瞬间靠得太近时如果互相推，推力会和"走向自己阵位"的寻路互相顶，
                // 表现就是整队一边走一边抖。
                if (agent.GroupId >= 0 && other.GroupId == agent.GroupId)
                {
                    continue;
                }

                float minDistance = agent.Radius + other.Radius;
                if (minDistance <= 0.0001f)
                {
                    continue;
                }

                Vector2 delta = position - other.Position;
                float distance = delta.magnitude;
                float overlap = minDistance - distance;

                // 留一点死区：轻微贴合不纠正，否则一大群单位挤在一起会持续互相推、看起来在抖
                if (overlap < deadZone)
                {
                    continue;
                }

                Vector2 direction;
                if (distance > 0.0001f)
                {
                    direction = delta / distance;
                }
                else
                {
                    // 完全重合：用 Id 生成一个确定性的分离方向
                    float angle = agent.Id * 1.7f;
                    direction = new Vector2(Mathf.Cos(angle), Mathf.Sin(angle));
                }

                // 自己在移动时：对方也动各让一半，对方站着则自己全让；
                // 自己站着（防守/阵型）时几乎不让位，避免被别人硬挤出一个缺口。
                float weight = agent.HasPath ? (other.HasPath ? 0.5f : 1f) : 0.15f;
                correction += direction * (overlap * weight);
            }

            if (correction.sqrMagnitude <= 0.000001f)
            {
                return;
            }

            correction *= Mathf.Clamp01(dt * SeparationRate);
            float maxStep = SeparationSpeed * dt;
            if (correction.magnitude > maxStep)
            {
                correction = correction.normalized * maxStep;
            }

            if (system.IsPassable(position + correction, agent.AreaMask, agent.Radius))
            {
                agent.Nudge(correction);
                return;
            }

            // 靠墙时退化成单轴修正
            Vector2 xOnly = new Vector2(correction.x, 0f);
            if (Mathf.Abs(correction.x) > 0.0001f &&
                system.IsPassable(position + xOnly, agent.AreaMask, agent.Radius))
            {
                agent.Nudge(xOnly);
                return;
            }

            Vector2 yOnly = new Vector2(0f, correction.y);
            if (Mathf.Abs(correction.y) > 0.0001f &&
                system.IsPassable(position + yOnly, agent.AreaMask, agent.Radius))
            {
                agent.Nudge(yOnly);
            }
        }
    }
}