using System.Collections.Generic;
using UnityEngine;

namespace UGS.NavGrid2D
{
    /// <summary>
    /// 网格代理：替代 <c>NavMeshAgent</c> 承担"按路径移动"这一层。
    /// </summary>
    /// <remarks>
    /// 由宿主每帧调用 <see cref="Tick"/> 推进位置；只负责沿路径走 + 局部避障，
    /// 寻路交给 <see cref="NavGridSystem.CalculatePath"/>。
    /// </remarks>
    public sealed class GridAgent
    {
        private readonly NavGridSystem _system;
        private readonly Transform _transform;
        private readonly List<NavPathPoint> _corners = new List<NavPathPoint>(32);
        private readonly List<NavPathPoint> _calculateBuffer = new List<NavPathPoint>(32);

        private readonly float _waypointReachSqr;
        private readonly float _finalReachSqr;

        /// <summary>终点判定半径（未按帧步长放大过的基准值）。</summary>
        private readonly float _finalReachRadius;
        private readonly float _repathInterval;
        private readonly float _repathJitter;
        private readonly float _targetToleranceSqr;

        private Vector3[] _cornerCache;
        private int _cornerIndex;
        private float _stuckTimer;
        private float _nextRepathTime;
        private bool _hasCompletePath;

        /// <summary>上一次真正参与寻路的目标（Partial 路径也要靠它判断"目标没变、可以复用"）。</summary>
        private Vector2 _requestTarget;

        /// <summary>上一次发起寻路时的位置：位置明显变了就说明情况变了，不能继续复用旧结果。</summary>
        private Vector2 _pathOrigin;

        /// <summary>
        /// 预算内搜不完时的重试启发权重：强启发会贴着障碍朝目标推进，展开量小得多，
        /// 代价是路径可能略长。只在正常搜索失败后才用。
        /// </summary>
        private const float FallbackHeuristicWeight = 2.5f;

        /// <summary>
        /// 强启发重试的预算（展开数/毫秒）：正常搜索失败才走这条，允许比常规大得多。
        /// 编辑器里每个节点约 0.8µs，20ms 大约 2 万节点，刚好够绕完一段长墙。
        /// </summary>
        private const int FallbackPathExpansions = 60000;
        private const float FallbackPathMilliseconds = 20f;

        /// <summary>路径被截断时最多再补几段（每段一次 A*）。</summary>
        private const int MaxStitchSegments = 1;

        /// <summary>停滞判定：0.5 秒内剩余路程缩短不到 0.12 世界单位就算"推不动"。</summary>
        private const float StallTime = 0.5f;
        private const float StallDistance = 0.12f;

        /// <summary>
        /// 推不动之后先停这么久再重试：比一直在原地挤、一直抖要自然。
        /// 停住期间速度为零，朝向也不再被推来推去。
        /// </summary>
        private const float StallHold = 0.4f;

        /// <summary>
        /// 跟随移动目标时"距离 → 速度"的比例系数（1/秒）。
        /// 稳态跟随距离 ≈ 目标速度 / 系数：目标以 2 单位/秒前进时约 0.33，
        /// 也就是稳定贴在目标后面一点点，不再每帧冲过目标再掉头。
        /// </summary>
        private const float FollowGain = 6f;

        /// <summary>
        /// 朝向最大角速度（度/秒）。避障解在对称局面（正面相遇、并肩挤过）里会在
        /// 左右两侧之间换边，解出的速度方向可能一帧内翻到对面；直接套用就是"左右甩头"。
        /// 按角速度追过去，表现成连贯地转弯。
        /// </summary>
        private const float MaxTurnDegreesPerSecond = 420f;

        /// <summary>
        /// 追踪到的"最小剩余路程"。停滞判定用它而不是用位移：
        /// 被大群挤住时位置会被推着来回动，但离目标一点没近，按位移判会永远不算卡住。
        /// </summary>
        private float _progressRemaining = float.MaxValue;
        private float _stallTimer;
        private float _blockedHold;

        /// <summary>
        /// 当前朝向（单位向量），独立于 <see cref="Velocity"/>：位置被挡住时速度会被清零，
        /// 但朝向要保留，否则下一帧重新起步又会朝反方向甩。
        /// </summary>
        private Vector2 _heading;

        private readonly List<NavPathPoint> _stitchBuffer = new List<NavPathPoint>(256);

        /// <summary>上一次寻路返回的状态，用于"目标没变、还没到重算时间"时直接复用。</summary>
        private NavPathStatus _lastStatus = NavPathStatus.Invalid;

        // 预算用尽时先记下目标，下一帧补算：直接返回失败会让上层以为"走不过去"
        private bool _hasPendingDestination;
        private Vector2 _pendingTarget;
        private int _pendingLayer;

        /// <summary>后台寻路开关（构造时从设置里缓存）。</summary>
        private readonly bool _asyncPathfinding;

        /// <summary>正在后台计算的任务；结果到了在 <see cref="ApplyFinishedPathJob"/> 里落地。</summary>
        private NavPathJob _asyncJob;
        private Vector2 _asyncTarget;

        public readonly int Id;

        public float Radius;
        public float Speed;
        public float Acceleration = 180f;
        public int AreaMask = 1;

        /// <summary>代理所在层（0 = 地面，1 = 墙顶…）。寻路起点用该层。</summary>
        public int Layer;

        public int AvoidancePriority = 99;
        public bool AvoidanceEnabled = true;
        public bool Enabled = true;
        public bool IsStopped;

        /// <summary>
        /// true 时寻路忽略人群代价（阵型整体推进用），避免把自己的队友当障碍绕。
        /// </summary>
        public bool IgnoreCrowd;

        /// <summary>
        /// 跟随移动目标（阵型阵位、跟随目标）：终点每帧都在动，不能按"到达终点就刹车停下"处理。
        /// 开启后平时一律直线追目标，只有连续卡住才真正寻路绕行——
        /// 周期性重算 A* 会让路线来回换，看起来就是一抖一抖。
        /// </summary>
        public bool FollowTarget
        {
            get => _followTarget;
            set
            {
                if (_followTarget == value)
                {
                    return;
                }

                _followTarget = value;
                _followDetourActive = false;
                _followBlockedTime = 0f;
                _followProgressPos = Position;
            }
        }

        private bool _followTarget;

        /// <summary>跟随模式：是否正在使用"卡住才绕行"算出来的路径。</summary>
        private bool _followDetourActive;

        /// <summary>跟随模式：绕行路径的有效期（到期回到直驱，避免一直绕远）。</summary>
        private float _followDetourUntil;

        /// <summary>跟随模式：连续"没有进展"的时间。</summary>
        private float _followBlockedTime;

        /// <summary>跟随模式：上一次判定"有进展"时的位置。</summary>
        private Vector2 _followProgressPos;

        /// <summary>跟随模式：连续这么久没有进展，才真正寻路绕行（秒）。</summary>
        private const float FollowBlockedThreshold = 0.5f;

        /// <summary>跟随模式：绕行路径沿用时长（秒）。</summary>
        private const float FollowDetourDuration = 2f;

        /// <summary>跟随模式：移动超过这个距离（世界单位）就算"有进展"。</summary>
        private const float FollowProgressDistance = 0.5f;

        /// <summary>跟随模式：目标比这个距离（平方）更近时说明是正常跟随，不算卡住。</summary>
        private const float FollowBlockedMinDistanceSqr = 0.36f;

        /// <summary>
        /// 编队分组（-1 = 无）。局部避障把同组单位当透明：
        /// 阵型前后排贴身并进时，否则会被自己人反复判成"被堵住"而一顿一顿。
        /// 硬性分离不受影响，仍然保证不重叠。
        /// </summary>
        public int GroupId = -1;

        /// <summary>
        /// 单次寻路的展开上限覆盖（0 = 用全局设置）。玩家手动指令可以给更大的预算。
        /// </summary>
        public int MaxPathExpansions;

        /// <summary>
        /// 单次寻路的耗时上限覆盖（毫秒，0 = 用全局设置）。长绕行靠它兜底。
        /// </summary>
        public float MaxPathMilliseconds;

        /// <summary>
        /// 后台寻路走高优先级队列（玩家手动指令）。
        /// 大量 AI 单位同帧重算时，普通请求会把工作线程排满，玩家点一下要等好几帧才有反应。
        /// </summary>
        public bool HighPriorityPath;

        /// <summary>
        /// 目标重发死区覆盖（小于 0 用全局设置）。全局值 2 单位意味着"目标挪了 2 单位以内都不重算"，
        /// 跟着一直在动的目标（阵型阵位、跟随目标）走时会走到旧点就停，表现成一走一停。
        /// </summary>
        public float RequestTolerance = -1f;

        /// <summary>
        /// 重算间隔覆盖（小于等于 0 用全局设置）。追移动目标时需要比全局的 2 秒短得多。
        /// </summary>
        public float RepathInterval = -1f;

        /// <summary>实际生效的目标重发死区（平方）。</summary>
        private float TargetToleranceSqr =>
            RequestTolerance >= 0f ? RequestTolerance * RequestTolerance : _targetToleranceSqr;

        /// <summary>实际生效的重算间隔。</summary>
        private float RepathIntervalValue => RepathInterval > 0f ? RepathInterval : _repathInterval;

        /// <summary>
        /// 实际生效的重算抖动。跟随移动目标时按比例缩小：
        /// 原来 0~0.9 秒的抖动是按全局 2 秒间隔设计的，会直接盖过 0.4 秒的跟随间隔。
        /// </summary>
        private float RepathJitterValue => FollowTarget ? _repathJitter * 0.25f : _repathJitter;

        /// <summary>最近一次寻路实际展开的节点数（诊断用）。</summary>
        public int LastPathExpansions { get; private set; }

        /// <summary>最近一次寻路耗时（毫秒，诊断用）。</summary>
        public float LastPathMilliseconds { get; private set; }

        /// <summary>最近一次寻路是否被展开/时间上限截断（false = 已经搜完整个可达区域，目标确实到不了）。</summary>
        public bool LastPathTruncated { get; private set; }

        public GridAgent(NavGridSystem system, int id, Transform transform, float radius)
        {
            _system = system;
            Id = id;
            _transform = transform;
            Radius = radius;
            PathEndPosition = transform != null ? (Vector2)transform.position : Vector2.zero;

            NavGridSettings settings = system != null ? system.Settings : new NavGridSettings();
            _waypointReachSqr = settings.WaypointReach * settings.WaypointReach;
            _finalReachSqr = settings.FinalReach * settings.FinalReach;
            _finalReachRadius = settings.FinalReach;
            _repathInterval = settings.RepathInterval;
            _repathJitter = (id % 10) * 0.1f;
            _targetToleranceSqr = settings.TargetTolerance * settings.TargetTolerance;
            _asyncPathfinding = settings.AsyncPathfinding;
        }

        public Vector2 Velocity { get; private set; }

        /// <summary>当前路径的终点（与 <c>NavMeshAgent.pathEndPosition</c> 语义一致）。</summary>
        public Vector2 PathEndPosition { get; private set; }

        /// <summary>当前框架不做门户穿越，恒为 false。</summary>
        public bool IsOnPortal => false;

        public bool HasPath => _cornerIndex < _corners.Count;

        /// <summary>有路径但持续走不动的时间（秒），供上层做纠偏。</summary>
        public float StuckTime => _stuckTimer;

        /// <summary>连续静止的时间（秒），超过阈值才被视为寻路墙。</summary>
        public float StaticTime { get; private set; }

        public Vector2 Position => _transform != null ? (Vector2)_transform.position : Vector2.zero;

        /// <summary>飞行等场景把 areaMask 设为 ~0，此时直线移动、不做寻路与避障。</summary>
        public bool FreeMove => AreaMask == ~0;

        public Vector3[] PathCorners
        {
            get
            {
                int count = _corners.Count - _cornerIndex;
                int total = count + 1;

                if (_cornerCache == null || _cornerCache.Length != total)
                {
                    _cornerCache = new Vector3[total];
                }

                Vector2 position = Position;
                float z = _transform != null ? _transform.position.z : 0f;
                _cornerCache[0] = new Vector3(position.x, position.y, z);

                for (int i = 0; i < count; i++)
                {
                    Vector2 corner = _corners[_cornerIndex + i].Position;
                    _cornerCache[i + 1] = new Vector3(corner.x, corner.y, z);
                }

                return _cornerCache;
            }
        }

        /// <summary>
        /// 请求移动到目标点。返回 false 表示网格算不出完整路径，调用方应回退到 NavMesh。
        /// </summary>
        public bool SetDestination(Vector2 target)
        {
            return SetDestinationWithStatus(target) == NavPathStatus.Complete;
        }

        /// <summary>
        /// 请求移动到目标点，并返回路径状态。
        /// Partial 时路径终点会被改成"离目标最近的可达点"。
        /// </summary>
        public NavPathStatus SetDestinationWithStatus(Vector2 target)
        {
            return SetDestinationWithStatus(target, ResolveGoalLayer(target));
        }

        /// <summary>
        /// 目标点落在哪一层：优先当前层，否则取第一个能站住该点的层（墙顶 ↔ 地面）。
        /// </summary>
        private int ResolveGoalLayer(Vector2 target)
        {
            NavGrid grid = _system != null ? _system.Grid : null;
            if (grid == null)
            {
                return Layer;
            }

            if (grid.IsPassable(Layer, target, AreaMask, Radius))
            {
                return Layer;
            }

            for (int layer = 0; layer < grid.LayerCount; layer++)
            {
                if (layer != Layer && grid.IsPassable(layer, target, AreaMask, Radius))
                {
                    return layer;
                }
            }

            return Layer;
        }

        /// <summary>
        /// 跟随移动目标的请求处理。
        /// 目标每帧都在动，按固定间隔重算 A* 会让路线周期性来回换（表现就是一抖一抖），
        /// 所以平时直接按直线追目标；只有连续卡住才真正算一条绕行路径，绕完再回到直驱。
        /// 返回 false 表示这条请求需要走真正的寻路（绕行）。
        /// </summary>
        private bool TryResolveFollowRequest(Vector2 target, out NavPathStatus status)
        {
            // 目标没动、人已经站在上面：待着（不寻路）
            if ((target - _requestTarget).sqrMagnitude <= 0.0001f &&
                (target - Position).sqrMagnitude <= _finalReachSqr)
            {
                if (HasPath)
                {
                    ResetPath();
                }

                _lastStatus = NavPathStatus.Complete;
                status = _lastStatus;
                return true;
            }

            _requestTarget = target;

            // 绕行路径还在有效期：沿用它
            if (_followDetourActive)
            {
                if (HasPath && Time.time < _followDetourUntil)
                {
                    status = _hasCompletePath ? NavPathStatus.Complete : NavPathStatus.Partial;
                    return true;
                }

                _followDetourActive = false;
            }

            // 一直有进展：直驱（末点每帧追最新目标，见 Tick）
            if (_followBlockedTime < FollowBlockedThreshold)
            {
                SetPathDirect(target);
                status = NavPathStatus.Complete;
                return true;
            }

            // 真推不动了：交给真正的寻路绕行，绕行路径保留一小段时间
            _followDetourActive = true;
            _followDetourUntil = Time.time + FollowDetourDuration;
            _followBlockedTime = 0f;
            status = NavPathStatus.Invalid;
            return false;
        }

        /// <summary>指定目标层（爬梯上墙等）；起点层始终是 <see cref="Layer"/>。</summary>
        public NavPathStatus SetDestinationWithStatus(Vector2 target, int targetLayer)
        {
            if (!Enabled)
            {
                return NavPathStatus.Invalid;
            }

            // 后台结果到了就先落地：上层是按"设置目标"的频率调用的，路径晚一帧回来不影响
            ApplyFinishedPathJob();

            // 跟随移动目标：平时直驱，只有卡住才寻路绕行（见 TryResolveFollowRequest）。
            // 这条分支把"周期性重算 A*"整个拿掉了——那正是阵型行军一抖一抖的来源：
            // 每隔几百毫秒换一条路线，路径拐点、终点、Partial 状态都在变，人也就跟着顿。
            if (FollowTarget && TryResolveFollowRequest(target, out NavPathStatus followStatus))
            {
                return followStatus;
            }

            // 已有路径且目标没怎么动时，不再重算：
            // 否则频繁重算会让"绕行/直穿"来回翻转，走到一半就拐回去挤。
            // Partial 路径同样复用（否则每帧重算，路径显示会不停跳动）；到达 Partial 终点后
            // Tick 会 ResetPath，下次调用重新算下一段。
            if (!FollowTarget && HasPath && Time.time < _nextRepathTime &&
                (target - _requestTarget).sqrMagnitude <= TargetToleranceSqr)
            {
                return _hasCompletePath ? NavPathStatus.Complete : NavPathStatus.Partial;
            }

            // 没有路径（已走到断点或被清空）且目标没变：在重算间隔内直接返回上次结果。
            // 目标不可达时上层每 0.3 秒重发一次请求，不挡的话会不停跑长搜索，表现为持续掉帧。
            // 但如果这期间单位自己挪动了（被人群挤开、蹭着散开），情况已经变了，得重算。
            if (!FollowTarget && !HasPath && Time.time < _nextRepathTime &&
                (target - _requestTarget).sqrMagnitude <= TargetToleranceSqr &&
                (Position - _pathOrigin).sqrMagnitude <= 0.25f)
            {
                return _lastStatus;
            }

            if (FreeMove)
            {
                SetPathDirect(target);
                _lastStatus = NavPathStatus.Complete;
                return NavPathStatus.Complete;
            }

            if (_system == null || !_system.IsReady)
            {
                return NavPathStatus.Invalid;
            }

            if (_asyncPathfinding)
            {
                return SubmitAsyncPath(target, targetLayer);
            }

            // 每帧 A* 有全局预算：用尽时把目标挂起，下一帧补算，避免上层误判"不可达"而停住
            if (!_system.TryConsumePathBudget())
            {
                if (!HasPath)
                {
                    _hasPendingDestination = true;
                    _pendingTarget = target;
                    _pendingLayer = targetLayer;
                    return NavPathStatus.Partial;
                }

                return NavPathStatus.Complete;
            }

            _requestTarget = target;
            _nextRepathTime = Time.time + RepathIntervalValue + RepathJitterValue;
            _pathOrigin = Position;

            NavPathStatus status = _system.CalculatePath(Position, Layer, target, targetLayer, AreaMask, Radius,
                _calculateBuffer, IgnoreCrowd, MaxPathExpansions, MaxPathMilliseconds);

            // 站着的单位只在起点/终点附近豁免：目标被人群围住时正常寻路会"到不了"，
            // 于是路径停在中途、上层反复重算。这种情况退一步忽略人群再算一次。
            if (status != NavPathStatus.Complete && !IgnoreCrowd)
            {
                NavPathStatus relaxed = _system.CalculatePath(Position, Layer, target, targetLayer, AreaMask, Radius,
                    _calculateBuffer, true, MaxPathExpansions, MaxPathMilliseconds);
                if (relaxed == NavPathStatus.Complete)
                {
                    status = relaxed;
                }
            }

            // 预算内没搜完（长绕行）：换成强启发再搜一次。强启发会贴着障碍朝目标推进，
            // 展开量小得多；它的"最近已展开点"通常也比普通搜索更靠近目标，所以即使仍是 Partial 也采用。
            if (status != NavPathStatus.Complete && _system.LastPathTruncated)
            {
                NavPathStatus greedy = _system.CalculatePath(Position, Layer, target, targetLayer, AreaMask, Radius,
                    _calculateBuffer, true, FallbackPathExpansions, FallbackPathMilliseconds,
                    FallbackHeuristicWeight);
                if (greedy != NavPathStatus.Invalid)
                {
                    status = greedy;
                }
            }

            // 只有"被展开上限截断"才值得补段继续算；
            // 整片区域都搜完还没到目标，说明目标真的不可达，补多少段都是同一个结果
            if (status == NavPathStatus.Partial && _system.LastPathTruncated)
            {
                status = StitchPartialPath(target, targetLayer, status);
            }

            LastPathExpansions = _system.LastPathExpansions;
            LastPathMilliseconds = _system.LastPathMilliseconds;
            LastPathTruncated = _system.LastPathTruncated;

            _hasCompletePath = status == NavPathStatus.Complete;

            if (status == NavPathStatus.Complete)
            {
                SetPath(_calculateBuffer, target);
                _lastStatus = status;
                return status;
            }

            if (status == NavPathStatus.Partial && _calculateBuffer.Count > 0)
            {
                Vector2 nearest = _calculateBuffer[_calculateBuffer.Count - 1].Position;
                SetPath(_calculateBuffer, nearest);
            }

            _lastStatus = status;
            return status;
        }

        /// <summary>
        /// 路径被展开上限/时间上限截断时，从已算出的终点继续算下一段并拼接。
        /// 只补有限段（<see cref="MaxStitchSegments"/>），避免一次请求拖太久；
        /// 上层仍会按 <c>RepathInterval</c> 正常重算，这里只是让这一条路径尽量连到终点。
        /// </summary>
        private NavPathStatus StitchPartialPath(Vector2 target, int targetLayer, NavPathStatus status)
        {
            for (int i = 0; i < MaxStitchSegments && status == NavPathStatus.Partial; i++)
            {
                if (_calculateBuffer.Count == 0)
                {
                    return status;
                }

                NavPathPoint tail = _calculateBuffer[_calculateBuffer.Count - 1];
                if ((tail.Position - target).sqrMagnitude <= _finalReachSqr)
                {
                    return status;
                }

                _stitchBuffer.Clear();
                NavPathStatus next = _system.CalculatePath(tail.Position, tail.Layer, target, targetLayer,
                    AreaMask, Radius, _stitchBuffer, IgnoreCrowd);

                if (_stitchBuffer.Count == 0)
                {
                    return status;
                }

                _calculateBuffer.AddRange(_stitchBuffer);
                status = next;
            }

            return status;
        }

        /// <summary>
        /// 后台寻路：提交一次请求立即返回，结果到了由 <see cref="ApplyFinishedPathJob"/> 落地。
        /// </summary>
        private NavPathStatus SubmitAsyncPath(Vector2 target, int targetLayer)
        {
            // 同一个目标还在算：等它回来，别重复提交（推翻等于白算一次）
            if (_asyncJob != null && !_asyncJob.IsDone &&
                (target - _asyncTarget).sqrMagnitude <= TargetToleranceSqr)
            {
                return _lastStatus;
            }

            // 队列满时普通请求挂起到下一帧；玩家指令不能等，直接排进高优先级队列
            if (!HighPriorityPath && _system.PendingPathJobs >= _system.Settings.MaxConcurrentPathJobs)
            {
                // 和主线程版"预算用尽"一致：挂起到下一帧，不要让上层误判成不可达
                _hasPendingDestination = true;
                _pendingTarget = target;
                _pendingLayer = targetLayer;
                return _lastStatus;
            }

            _asyncJob?.Cancel();
            _asyncJob = _system.RequestPath(Position, Layer, target, targetLayer, AreaMask, Radius, IgnoreCrowd,
                MaxPathExpansions, MaxPathMilliseconds, true, true,
                FallbackPathExpansions, FallbackPathMilliseconds, FallbackHeuristicWeight, MaxStitchSegments,
                HighPriorityPath);

            if (_asyncJob == null)
            {
                return NavPathStatus.Invalid;
            }

            _asyncTarget = target;
            _requestTarget = target;
            _nextRepathTime = Time.time + RepathIntervalValue + RepathJitterValue;
            _pathOrigin = Position;

            // 结果还没回来：先按"已接受"回给上层（返回 Invalid 会让上层当作走不过去而停住）
            return _lastStatus != NavPathStatus.Invalid ? _lastStatus : NavPathStatus.Partial;
        }

        /// <summary>把已完成的后台路径落到代理上（主线程调用）。</summary>
        private void ApplyFinishedPathJob()
        {
            NavPathJob job = _asyncJob;
            if (job == null || !job.IsDone)
            {
                return;
            }

            _asyncJob = null;

            LastPathExpansions = job.Expansions;
            LastPathMilliseconds = job.Milliseconds;
            LastPathTruncated = job.Truncated;

            NavPathStatus status = job.Status;
            _lastStatus = status;
            _hasCompletePath = status == NavPathStatus.Complete;

            if (status == NavPathStatus.Complete)
            {
                SetPath(job.Corners, _asyncTarget);
                return;
            }

            // Partial：走"离目标最近的可达点"，与同步版一致
            if (status == NavPathStatus.Partial && job.Corners.Count > 0)
            {
                SetPath(job.Corners, job.Corners[job.Corners.Count - 1].Position);
            }
        }

        /// <summary>直接给定路径点（不含当前位置，含终点）。</summary>
        public void SetPath(List<NavPathPoint> corners, Vector2 target)
        {
            _corners.Clear();
            for (int i = 0; i < corners.Count; i++)
            {
                _corners.Add(corners[i]);
            }

            _cornerIndex = 0;
            _stuckTimer = 0f;
            _stallTimer = 0f;
            _blockedHold = 0f;
            _progressRemaining = float.MaxValue;
            PathEndPosition = target;

            if (_corners.Count == 0)
            {
                PathEndPosition = Position;
            }
        }

        private void SetPathDirect(Vector2 target)
        {
            _corners.Clear();
            _corners.Add(new NavPathPoint(target, Layer));
            _cornerIndex = 0;
            _stuckTimer = 0f;
            _hasCompletePath = true;
            PathEndPosition = target;
        }

        /// <summary>是否能通过网格到达目标（不改变当前路径）。</summary>
        public bool CanReach(Vector2 target)
        {
            if (_system == null || !_system.IsReady)
            {
                return false;
            }

            if (FreeMove)
            {
                return true;
            }

            NavPathStatus status = _system.CalculatePath(Position, Layer, target, ResolveGoalLayer(target), AreaMask,
                Radius, _calculateBuffer, IgnoreCrowd);
            return status == NavPathStatus.Complete;
        }

        public void Teleport(Vector2 position)
        {
            if (_transform != null)
            {
                _transform.position = new Vector3(position.x, position.y, _transform.position.z);
            }

            ResetPath();
        }

        public void ResetPath()
        {
            // 丢弃还在算的后台任务，否则它落地后会把刚清掉的路径又装回来
            _asyncJob?.Cancel();
            _asyncJob = null;

            _corners.Clear();
            _cornerIndex = 0;
            _stuckTimer = 0f;
            _nextRepathTime = 0f;
            _hasCompletePath = false;
            _hasPendingDestination = false;
            _stallTimer = 0f;
            _blockedHold = 0f;
            _progressRemaining = float.MaxValue;
            Velocity = Vector2.zero;
            _heading = Vector2.zero;
            PathEndPosition = Position;

            // 跟随模式的卡住判定一起复位：否则站住一段时间后重新出发会立刻误判成"卡住"
            _followBlockedTime = 0f;
            _followProgressPos = Position;
            _followDetourActive = false;
        }

        /// <summary>外部直接改写速度（冲锋刹车、转向等旧逻辑沿用）。</summary>
        public void SetVelocity(Vector2 velocity)
        {
            Velocity = velocity;
        }

        /// <summary>只平移位置、不动路径（局部避障的硬性分离用）。</summary>
        public void Nudge(Vector2 delta)
        {
            if (_transform == null)
            {
                return;
            }

            Vector3 position = _transform.position;
            _transform.position = new Vector3(position.x + delta.x, position.y + delta.y, position.z);
        }

        /// <summary>每帧推进（由宿主调用）。</summary>
        public void Tick(float dt)
        {
            // 掉帧时限幅，避免一帧位移过大直接穿过别人
            dt = Mathf.Min(dt, 0.05f);

            // 后台寻路的结果在这里落地：走到一半停下等路径的单位下一帧就能继续走
            ApplyFinishedPathJob();

            if (!Enabled || IsStopped || dt <= 0f)
            {
                Velocity = Vector2.zero;
                return;
            }

            // 上一帧被预算挡下的目标在这里补算
            if (_hasPendingDestination)
            {
                _hasPendingDestination = false;
                SetDestinationWithStatus(_pendingTarget, _pendingLayer);
            }

            // 静止计时：供上层判断"这算不算一堵墙"
            if (!HasPath || Speed <= 0.01f)
            {
                StaticTime += dt;
            }
            else
            {
                StaticTime = 0f;
            }

            if (!HasPath)
            {
                Velocity = Vector2.zero;
                _heading = Vector2.zero;

                // 站住的单位也要参与分离，否则会被别人直接穿过
                if (AvoidanceEnabled)
                {
                    AvoidanceSolver.ResolveOverlap(_system, this, dt);
                }

                return;
            }

            // 跟随移动目标：末点每帧换成最新目标。否则走到旧点就判"到达"并复位路径，
            // 接着等下一次重算，表现就是走两步停一下。
            // Partial 路径也替换：Partial 的终点是"算不出完整路径时最近的可达点"，它不会跟着目标走，
            // 成员走到那里就停住等下一次重算（表现就是"隔一会儿停一下"）。
            // 顶墙的风险由 CanStand 兜住，真正到不了的地方会在下一次重算里改道。
            if (FollowTarget && _corners.Count > 0)
            {
                _corners[_corners.Count - 1] = new NavPathPoint(_requestTarget, _corners[_corners.Count - 1].Layer);
            }

            Vector2 position = Position;
            Vector2 final = _corners[_corners.Count - 1].Position;

            // 本帧最多能走多远。高倍速下 dt 很大，一步就可能跨过终点判定圈，
            // 于是反复"冲过终点 → 掉头 → 再冲过"，表现成绕着目标点打转。
            float maxStep = Mathf.Max(Mathf.Max(0f, Speed), Velocity.magnitude) * dt;
            float reach = Mathf.Max(_finalReachRadius, maxStep * 1.5f);

            // 跟随移动目标时终点一直往前跑，不存在"到达终点"；正好站上去也不复位，
            // 下一帧目标继续前进就接着走（复位会把速度清零，表现成顿一下）
            if (!FollowTarget && _cornerIndex >= _corners.Count - 1 &&
                (final - position).sqrMagnitude <= reach * reach)
            {
                ResetPath();
                return;
            }

            // 推进已走过的路点
            while (_cornerIndex < _corners.Count - 1)
            {
                Vector2 corner = _corners[_cornerIndex].Position;

                // 已经走到（或越过）该路点就推进。
                // 只按"距离 < WaypointReach"判定会在贴着建筑角时卡死：路点被墙角挤住，
                // 单位永远进不了那个半径，于是一直朝它拐、被推回来，表现为原地抽搐。
                bool passed = (corner - position).sqrMagnitude <= _waypointReachSqr;
                if (!passed)
                {
                    Vector2 ahead = _corners[_cornerIndex + 1].Position - corner;
                    if (ahead.sqrMagnitude > 1e-6f &&
                        Vector2.Dot(position - corner, ahead) > 0.25f * ahead.magnitude)
                    {
                        passed = true;
                    }
                }

                if (!passed)
                {
                    break;
                }

                // 跨层：到达门户起点就切到目标层，后续寻路从这里出发
                Layer = _corners[_cornerIndex + 1].Layer;
                _cornerIndex++;
            }

            // 挤不动就原地抖：位置几乎不前进却一直在推。检测到停滞先停一小会儿再试，
            // 比持续抖动自然；停住期间照常做分离，不会被别人推穿。
            // 跟随移动目标时不启用：阵位一直在动，这里停 0.25 秒再重试，看起来就是走两步顿一下。
            if (FollowTarget)
            {
                _blockedHold = 0f;
                _stallTimer = 0f;
            }
            else
            {
                UpdateStall(position, dt);
            }

            if (_blockedHold > 0f)
            {
                Velocity = Vector2.zero;
                _stuckTimer += dt;

                if (AvoidanceEnabled)
                {
                    AvoidanceSolver.ResolveOverlap(_system, this, dt);
                }

                return;
            }

            Vector2 steer = _corners[_cornerIndex].Position;
            Vector2 toSteer = steer - position;
            float distance = toSteer.magnitude;
            if (distance < 0.0001f)
            {
                Velocity = Vector2.zero;
                return;
            }

            Vector2 desiredDir = toSteer / distance;
            float speed = Mathf.Max(0f, Speed);

            // 接近终点时线性刹车。刹车距离要随速度放大：固定 1 单位的话，
            // 高倍速下速度更快、转弯半径更大，来不及收住就会绕着终点转圈。
            if (!FollowTarget && _cornerIndex >= _corners.Count - 1)
            {
                float brakeDistance = Mathf.Max(1f, speed * 0.5f);
                if (distance < brakeDistance)
                {
                    speed = Mathf.Min(speed, Mathf.Max(0.15f, speed * distance / brakeDistance));
                }
            }
            else if (FollowTarget && _cornerIndex >= _corners.Count - 1)
            {
                // 跟随移动目标：速度按"与目标的距离"成比例，而不是冲过去再掉头。
                // 成员速度略高于阵型速度，用固定速度直冲会每帧冲过目标再往回走，
                // 表现就是原地高频抖；按距离减速时会稳定在一个固定的跟随距离上。
                speed = Mathf.Min(speed, distance * FollowGain);
            }

            Vector2 desiredVelocity = desiredDir * speed;
            Vector2 nextVelocity = Vector2.MoveTowards(Velocity, desiredVelocity,
                Mathf.Max(0.01f, Acceleration) * dt);

            if (AvoidanceEnabled && nextVelocity.sqrMagnitude > 0.0001f)
            {
                nextVelocity = AvoidanceSolver.Solve(_system, this, nextVelocity);

                // 转向限速：避障解在对称局面下会换到另一侧（擦肩时左右腿的选择），
                // 直接套用就是"左右甩头"。限速后表现为连贯地转过去。
                // 不用线性插值：两个方向相反时插值会经过零向量，朝向会突然翻面。
                nextVelocity = LimitTurn(nextVelocity, MaxTurnDegreesPerSecond * dt);
            }

            Velocity = nextVelocity;

            Vector2 nextPosition = position + Velocity * dt;
            if (!CanStand(nextPosition))
            {
                // 这一步会走进非通行格：先试单轴滑动，实在不行就停下等下一帧
                Vector2 slideX = new Vector2(nextPosition.x, position.y);
                Vector2 slideY = new Vector2(position.x, nextPosition.y);
                if (CanStand(slideX))
                {
                    nextPosition = slideX;
                }
                else if (CanStand(slideY))
                {
                    nextPosition = slideY;
                }
                else
                {
                    nextPosition = position;
                    Velocity = Vector2.zero;
                }
            }

            // 这一帧的步长够得着终点就直接落上去：避免冲过头再掉头，来回横跳
            bool snappedToFinal = false;
            if (_cornerIndex >= _corners.Count - 1 &&
                (final - nextPosition).sqrMagnitude <= maxStep * maxStep &&
                CanStand(final))
            {
                nextPosition = final;
                snappedToFinal = true;
            }

            if (_transform != null)
            {
                _transform.position = new Vector3(nextPosition.x, nextPosition.y, _transform.position.z);
            }

            if (snappedToFinal)
            {
                ResetPath();
                return;
            }

            // 已经贴到别人身上的部分用位置修正推开
            if (AvoidanceEnabled)
            {
                AvoidanceSolver.ResolveOverlap(_system, this, dt);
            }

            // 跟随模式：追踪"有没有进展"。连续卡住超过阈值，上层才会真正寻路绕行。
            // 目标就贴在身上（正常跟随的稳态）时不算卡住，否则会被误判成走不动
            if (FollowTarget)
            {
                if ((_requestTarget - nextPosition).sqrMagnitude <= FollowBlockedMinDistanceSqr)
                {
                    _followBlockedTime = 0f;
                    _followProgressPos = nextPosition;
                }
                else if ((nextPosition - _followProgressPos).sqrMagnitude >
                         FollowProgressDistance * FollowProgressDistance)
                {
                    _followProgressPos = nextPosition;
                    _followBlockedTime = 0f;
                }
                else if (!_followDetourActive)
                {
                    _followBlockedTime += dt;
                }
            }

            if (Velocity.sqrMagnitude < 0.0025f)
            {
                _stuckTimer += dt;
            }
            else
            {
                _stuckTimer = 0f;
            }
        }

        /// <summary>
        /// 把目标速度的方向限制在"当前朝向 ±maxDegrees"内，速度大小不变。
        /// 朝向存在 <see cref="_heading"/> 里而不是从 <see cref="Velocity"/> 反推：
        /// 位置被挡住时速度会被清零，从零向量反推等于没有平滑，下一帧照样翻面。
        /// </summary>
        private Vector2 LimitTurn(Vector2 target, float maxDegrees)
        {
            float speed = target.magnitude;
            if (speed < 0.0001f)
            {
                return target;
            }

            Vector2 targetDir = target / speed;
            if (_heading.sqrMagnitude < 0.0001f)
            {
                _heading = targetDir;
                return target;
            }

            float current = Mathf.Atan2(_heading.y, _heading.x) * Mathf.Rad2Deg;
            float wanted = Mathf.Atan2(targetDir.y, targetDir.x) * Mathf.Rad2Deg;
            float delta = Mathf.DeltaAngle(current, wanted);
            if (Mathf.Abs(delta) <= maxDegrees)
            {
                _heading = targetDir;
                return target;
            }

            float angle = (current + Mathf.Sign(delta) * maxDegrees) * Mathf.Deg2Rad;
            _heading = new Vector2(Mathf.Cos(angle), Mathf.Sin(angle));
            return _heading * speed;
        }

        /// <summary>
        /// 停滞检测：有路径但推不动时，先原地停一小会儿再重试。
        /// 判据是"剩余路程"而不是位移：被人墙挤住时位置会被推着来回动，
        /// 按位移算永远算"有进展"，于是一直原地挤、一直抖；按路程算就能识别出"根本没靠近目标"。
        /// </summary>
        private void UpdateStall(Vector2 position, float dt)
        {
            if (_blockedHold > 0f)
            {
                _blockedHold -= dt;
                return;
            }

            float remaining = MeasureRemainingPathLength(position);
            if (remaining < _progressRemaining - StallDistance)
            {
                _progressRemaining = remaining;
                _stallTimer = 0f;
                return;
            }

            _stallTimer += dt;
            if (_stallTimer < StallTime)
            {
                return;
            }

            _stallTimer = 0f;
            _progressRemaining = remaining;
            _blockedHold = StallHold;
        }

        /// <summary>
        /// 剩余路程 = 到当前路点的距离 + 之后各段之和。
        /// 折线总长固定，所以被挤得左右乱动时这个值基本不变，只有真正沿路径前进才会减小。
        /// </summary>
        private float MeasureRemainingPathLength(Vector2 position)
        {
            float remaining = (_corners[_cornerIndex].Position - position).magnitude;
            for (int i = _cornerIndex; i < _corners.Count - 1; i++)
            {
                remaining += (_corners[i + 1].Position - _corners[i].Position).magnitude;
            }

            return remaining;
        }

        /// <summary>
        /// 该点在本层是否站得住（按自身半径查 clearance）。
        /// </summary>
        /// <remarks>
        /// 当前位置本来就不可站（正在爬梯子/门户穿越、或刚被挤进墙边）时直接放行，
        /// 否则门户那一段会被自己拦下来。
        /// 加这层拦挡是为了不让单位走进非通行格：一旦走进去，上层会把它"纠正"回最近可走格，
        /// 下一帧路径又指向同一个墙角，就成了原地抽搐。
        /// </remarks>
        private bool CanStand(Vector2 point)
        {
            NavGrid grid = _system != null ? _system.Grid : null;
            if (grid == null)
            {
                return true;
            }

            if (grid.IsPassable(Layer, point, AreaMask, Radius))
            {
                return true;
            }

            return !grid.IsPassable(Layer, Position, AreaMask, Radius);
        }
    }
}
