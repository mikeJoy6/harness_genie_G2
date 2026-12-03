"""robot_harness · G2 单文件交接 | 2026-11-25

给接手项目的 AI：从 main → Session.run → run_agent → Gateway.execute 往下读。
一条语言指令可以产生多次工具调用。模型的输入是文本和结构化的工具结果；
图像分割、三维定位、碰撞检查、轨迹规划与执行由本地程序和外部 ROS 服务承担。
G1 的点云 MoveIt 移植在另一个工作区 G1_harness，本文件描述 G2。

当前进度（证据有不同口径）
· 真机：experience/pick_up_object.md 记录 11-14 成功抓起桌上鼠标一次。
  11-19 在闭合状态读到了夹爪反馈，张开行程仍待实测；默认按发令结果报告开合。
  手腕相机已确认有 RGB，缺深度和内参。holding 是根据动作推测的状态。
· 仿真：左吸盘、右夹爪的 MuJoCo 场景跑通过吸起并抬高红积木 12 cm。
  sim/physics.py（Python 3.12）和 sim/ros_bridge.py（3.10）经 Unix socket 连接。
  仿真可用真值掩码；掩码之后的深度定位、MoveIt 与执行走正式链路。
· 假机器人：scripts/run_scenarios.py 跑六个场景，每个三次。11-18 的记录中
  DeepSeek 达成所有必测项 18/18，GPT Astra 15/18。它衡量选工具和任务行为。
· 仍待核对：最近开发日志的全量测试记录为 179/180，遗留项是工作空间配置。
  腕部 RGB 不能直接提供物体深度；普通手臂轨迹执行中没有新障碍在线改道。
· 移植优先项：保留 via_then_rrt、每段连贯的 IK、path_sane 和整机碰撞检查。
  ai_assistant/src/g2_detour_planning 和 g2_arm_ik 已归档这些核心；
  robot_harness 里的接触闭环、舒适姿态和腰辅助比该资产库的后端更新。

使用方式：把本文件源码交给另一个 AI。直接运行只打印本说明。下面标出原始路径；
主流程保留代码，外部依赖及省略的实现用简写调用或 ... 表示。正式启动入口为
scripts/run_task.py。此阅读快照不读取凭据、不联网，也不启动 ROS。
"""
import json

# scripts/run_task.py · 配置与会话（构造参数压缩）
def main():
    # argparse 接收可选 task，以及 --real / --sim / --llm 名字 / --plan-only / --confirm。
    # 默认 FakeBackend；真机和仿真互斥。仿真检查 ROS 域，常用 77，拒绝真机域 4。
    args = parse_run_task_args()  # 简写：参数解析和域检查
    load_env(ROOT / ".env")
    cfg = load_config(sim=args.sim)  # harness.yaml + end_effectors.yaml，再叠加 sim.yaml
    llm = make_llm(cfg, args.llm)
    backend = make_ros_backend(cfg) if args.real or args.sim else FakeBackend()
    try:
        session = Session(llm, backend, cfg, args)
        if args.task:
            session.run(args.task)
        else:
            for task in terminal_commands():  # 正式入口逐行 input；空行跳过，q/quit/exit/EOF 退出
                session.run(task)
    finally:
        backend.close()


class Session:
    def __init__(self, llm, backend, cfg, args):
        self.llm, self.cfg, self.history = llm, cfg, []
        self.book = ExperienceBook(ROOT / "experience")
        # 简写：真机/仿真默认打印计划并执行；--confirm 或配置可改为询问，--plan-only 拦执行。
        self.gateway = make_session_gateway(backend, cfg, args, self.book)

    def run(self, task):
        poses = load_poses()
        self.gateway.poses = poses
        self.gateway.moves = 0
        ee = self.gateway.backend.end_effectors()
        notes = {name: pose.get("note", "") for name, pose in poses.items()}
        tools = make_tools(list(poses), notes, ee) + make_experience_tools(self.book.names())
        system = build_system(self.book.catalog_text(), ee)
        with open_task_trace() as trace:  # traces/<时间>.jsonl；第一行记录模型配置
            answer = run_agent(task, self.llm, self.gateway, tools,
                               max_steps=self.cfg["agent"]["max_steps"], trace=trace,
                               system=system, history=self.history[-10:])
        self.history.extend([{"role": "user", "content": task},
                             {"role": "assistant", "content": answer}])
        print(answer)


# harness/llm.py · 两个协议都返回 assistant 消息，工具调用格式在适配器内统一。
# default_llm=deepseek（Chat Completions）；--llm gpt 使用 Responses，保留下一轮所需推理条目。
# harness/loop.py · 系统提示含实际末端、经验目录和动作确认规则；跨指令只带最近五条问答。
SYSTEM = "通过工具操作 G2；报告动作前核对 executed，抓取结果以实际反馈为准。"  # 原提示压缩

def run_agent(task, llm, gateway, tools, max_steps=20, trace=None, system=None, history=None):
    """system:系统提示,默认 SYSTEM(没有经验目录);history:前几条指令的对话 [{"role", "content"}, ...],
    放在这条指令前面,模型才知道刚才做过什么。"""
    def log(kind, data):
        if trace:
            trace.write(json.dumps({"kind": kind, "data": data}, ensure_ascii=False) + "\n")
            trace.flush()

    messages = [{"role": "system", "content": system or SYSTEM}]
    for turn in history or []:
        messages.append(turn)
    messages.append({"role": "user", "content": task})
    log("user", task)

    for _ in range(max_steps):
        reply = llm.chat(messages, tools)
        messages.append(reply)
        log("assistant", reply)

        calls = reply.get("tool_calls") or []
        if not calls:
            return reply.get("content", "")

        for call in calls:
            name = call["function"]["name"]
            print(f"  → 模型调用 {name} {call['function']['arguments']}", flush=True)
            result = _execute(call, gateway)
            print(f"  ← {json.dumps(result, ensure_ascii=False)}", flush=True)
            log("tool", {"name": name, "result": result})
            messages.append({"role": "tool", "tool_call_id": call["id"],
                             "content": json.dumps(result, ensure_ascii=False)})

    return f"超过最大步数 {max_steps},已停止。"

def _execute(call, gateway):
    fn = call["function"]
    try:
        args = json.loads(fn["arguments"] or "{}")
    except json.JSONDecodeError as e:
        return {"ok": False, "error": f"参数不是合法 JSON:{e}"}
    if not isinstance(args, dict):
        return {"ok": False, "error": "参数必须是 JSON 对象"}
    return gateway.execute(fn["name"], args)

# harness/experience.py · 正式经验按“一项一个 Markdown”保存。工具按需读全文。
# propose_experience 只写 experience/pending/；scripts/experience.py approve 后才进入目录。
# harness/tools/ · 工具 schema 限制形参及单位；按 URDF 实际装配给每只手开放夹爪或吸盘。
# harness/gateway.py · 保存 object_id → base_link 米制坐标、时间、last_touch、holding 和动作计数。
# 默认编号有效期 120 秒；每条指令至多 12 次运动、20 轮模型调用，详见 configs/harness.yaml。
class Gateway:

    def execute(self, name, args):
        handlers = {"get_robot_state": self._robot_state,
                    "approach_object": self._approach,
                    "move_arm_end": self._move_arm_end,
                    "move_joints": self._move_joints,
                    "go_to_pose": self._go_to_pose,
                    "find_objects": self._find_objects,
                    "look_at_object": self._look_at_object,
                    "point_at_object": self._point_at_object,
                    "touch_object": self._touch_object,
                    "take_photo": self._take_photo,
                    "gripper": self._gripper,
                    "suction": self._suction,
                    "wait": self._wait,
                    "read_experience": self._read_experience,
                    "propose_experience": self._propose_experience}
        if name not in handlers:
            return {"ok": False, "error": f"没有工具 '{name}'"}
        try:
            return handlers[name](args)
        except Exception as e:
            return {"ok": False, "error": f"{type(e).__name__}: {e}"}

    def _find_objects(self, args):
        # 英文名词 → 后端分割和深度反投影；同类重查时替换旧编号，xyz_m 和时间存入 self.objects。
        # 返回按相机距离排序的对象及各臂的 reachable_by；后续工具拿 object_id 查缓存并校验时效。
        ...

    def _touch_object(self, args):
        # 检查 arm、object_id、gap_cm、工作空间和剩余次数 → backend.plan_touch → _confirm_and_run。
        # 将实测末端位置、距目标的距离和 contact.felt 回写结果；执行过才更新 last_touch。
        ...

    # _approach 规划到物体上方；_move_arm_end 将相对位移从厘米转为米，再调 plan_arm_to。
    # _move_joints / _go_to_pose 调 plan_joints；_gripper / _suction 各自检查装配和执行权限。

    def _confirm_and_run(self, plan, prompt, info):
        """规划和检查都通过之后:只规划模式到此为止;否则问人,按 y 才执行。"""
        if self.plan_only:
            return {"ok": True, "executed": False, "note": "只规划模式,机器人没有动", **info}
        if self.confirm and not self.confirm(prompt):
            return {"ok": False, "executed": False, "error": "用户拒绝了这次运动", **info}
        self.moves += 1
        done = self.backend.execute(plan)
        result = {"ok": done["ok"], "executed": done["ok"], "msg": done["msg"], **info}
        if "contact" in done:                    # touch_object 最后一段的六维力结果
            result["contact"] = done["contact"]
        return result

# harness/backends/ros.py · FakeBackend 也实现同一组上层调用，便于离线验证。
class RosBackend:
    def find_objects(self, query, suffix=""):
        # RGBD + 头部 TF → SAM 3 英文分割（仿真可换真值掩码）→ 掩码中有效深度 → base_link。
        # 每个实例返回编号、可见表面位置和画面偏差；图像、掩码在本地留档。
        ...

    def end_effectors(self):
        # kin.end_effector 从 URDF 识别每臂 none / omnipicker / suction；有工具时用其 TCP。
        # configs/end_effectors.yaml 定义驱动、可达距离、碰撞胶囊及接触后退量。
        ...

    def plan_arm_to(self, arm, target, rpy_deg=None, orientation=("keep",), wrist_roll_deg=0.0, tool_axis=None,
                    retreat=None, allow_body=True):
        """末端到 target(base_link,米),全程查碰撞(含点云)。按顺序试下面几步,第一个成功的就用:
          1. _step_orientations   终点姿态:rpy_deg 给了就按它;tool_axis 给了就工具轴朝它(roll 锁住);
                                  否则按 orientation 的顺序试 keep / comfort / free。每种都先直线、再 via_then_rrt 绕障
          2. _step_tilt_here      (给了 tool_axis)同一位置,工具轴在容差内最接近要求的方向
          3. _step_tilt_retreat   (给了 tool_axis 和 retreat)往身体方向后撤着转
          4. _step_body_assist    (allow_body 且配置打开)手臂够不着:先前倾 / 转腰,到位后再规划手臂
        要碰到物体(目标本身在点云里)不走这里,走 plan_touch。"""
        goal = ArmGoal(arm, target, rpy_deg, orientation, wrist_roll_deg, tool_axis, retreat)
        steps = [self._step_orientations]
        if tool_axis is not None:
            steps.append(self._step_tilt_here)
            if retreat:
                steps.append(self._step_tilt_retreat)
        if allow_body and self.body_assist and self.body_assist.get("enabled"):
            steps.append(self._step_body_assist)
        failures = []
        for step in steps:
            plan = step(goal, failures)
            if plan is not None:
                return plan
        return {"ok": False, "error": " | ".join(failures)}

    def _line_or_detour(self, arm, p, R):
        """直线(积分笛卡尔)→ 不行再末端绕障(via_then_rrt)。返回 (Plan, None) 或 (None, 两次失败的原因)。"""
        plan = self.arm.plan_cartesian(arm, p, R)
        if isinstance(plan, str):
            detour = self.arm.plan_detour(arm, p, R)
            if isinstance(detour, str):
                return None, f"直线 {plan};绕障 {detour}"
            plan = detour
        slow_down(plan, self.speed)
        return plan, None

    def plan_touch(self, arm, object_xyz, gap_m, direction, allow_body=True):
        # 从接触点反向积分到预接触点；第一段正常避障，末段慢速直线，用胶囊检查目标附近以外的点云。
        # 末段单独处理 OctoMap 接触，仍查自碰撞/显式碰撞体；构型不合适时可动腰后重规划。
        ...

    def _execute_touch(self, plan):
        # 到预接触点后取力零点。反馈中断则取消；开始就没有力反馈时只走到接触点，不额外下探。
        # 力变化过阈值则停，夹爪通常退 2 cm，吸盘保持贴合；返回 felt、移动量等可核验结果。
        ...

    def plan_joints(self, target, speed):
        # WholeBody.plan 检查腰/头/双臂关节路径；JointDetour 先试录好的中转姿态，再试关节空间 RRT。
        # WholeBody.run 发给各组控制器前复核起点漂移，执行后比较关节反馈。
        ...

    def execute(self, plan):
        kind = plan["kind"]
        if kind == "arm":
            ok, msg = self.arm.execute(plan["plan"])
        elif kind == "joints":
            ok, msg = self.body.run(plan["plan"])
        elif kind == "touch":
            return self._execute_touch(plan)
        elif kind == "body_then":
            return self._execute_body_then(plan)
        else:
            return {"ok": False, "msg": f"不认识的计划类型 {kind}"}
        return {"ok": ok, "msg": msg}

# harness/motion/ · 项目重点：点云规划和抑制手臂大回环。
# ArmMotion.plan_detour 读 MoveIt 当前 OctoMap 和显式碰撞体，将障碍点转到臂根坐标系，
# 用实测起始关节角、目标、整机碰撞回调构造 PlanRequest，默认选择下面的规划器。
class ViaThenRRT:

    def plan(self, req):
        E = EdgeChecker(req)
        why = E.goal_check()
        if why:
            return PlanResult(None, None, why, E.stats)
        direct = E.direct()
        if direct is not None:
            return PlanResult(direct, [E.p_start, E.p_goal], f"直线可达（{E.ms()}）", E.stats)
        jp, wps, name = try_templates(E, req)
        if jp is not None:
            return PlanResult(jp, wps, E.done_text(f"{name} 型绕行", wps), E.stats)
        return rrt(E, kind="模板不通→末端RRT")

# planners/_edges.py：每一段从上一段实际结束的关节角接着走。先用障碍点粗筛，
# 再积分笛卡尔求解、检查 path_sane、采样查整机碰撞。中途可放松朝向或尝试局部插值。
# algorithms.py：下面保留实际的防回环判定；单独试算时才需要 NumPy。
STEP_JOINT_MAX, TRAVEL_RATIO, BRANCH_TOL = 0.1, 30.0, 0.1

def path_sane(path, cart_dist, label, q_end=None):
    """约束 C：笛卡尔路径不许出现大回环(末端走一点点、关节却抡一大圈)。
    单步任一关节变化 ≤ STEP_JOINT_MAX；各关节累计转角和 ≤ TRAVEL_RATIO×末端直线距离；
    给了 q_end 时终点须与它同分支(任一关节差 ≤ BRANCH_TOL)。通过返回空串，否则返回原因。"""
    import numpy as np
    P = np.asarray(path)
    steps = np.abs(np.diff(P, axis=0)) if len(P) > 1 else np.zeros((1, P.shape[1]))
    jump = float(steps.max())
    if jump > STEP_JOINT_MAX:
        return f"{label}单步关节跳变 {jump:.3f}rad(>{STEP_JOINT_MAX})"
    travel, limit = float(steps.sum()), TRAVEL_RATIO * max(cart_dist, 0.01)
    if travel > limit:
        return f"{label}关节总行程 {travel:.2f}rad 超过 {limit:.2f}rad(末端只走 {cart_dist*100:.0f}cm)"
    if q_end is not None:
        diff = float(np.max(np.abs(P[-1] - q_end)))
        if diff > BRANCH_TOL:
            return f"{label}终点与 IK 解不在同一分支(关节差 {diff:.3f}rad>{BRANCH_TOL})"
    return ""

# arm_motion.py：cart_profile 按关节速度/加速度沿路径变速，平滑后复查碰撞；
# execute 把完整轨迹交给 FollowJointTrajectory，再用关节反馈确认停稳。
# 已知边界：ArmMotion.valid 在 MoveIt 校验服务不可用时告警并放行，超时按碰撞处理。
# OctoMap 随深度更新；普通执行循环只等控制器结果，新出现的障碍不会触发自动改道。
#
# 继续核验时按问题找原件：
# · 模型选错工具或错误宣称完成 → traces/*.jsonl、harness/loop.py、tests/test_session.py。
# · 虚拟立柱绕行、短移大回环 → tests/test_motion.py；姿态与腰辅助 → tests/test_goal_pose.py。
# · 桌面接触、力中断、起点脱离 → tests/test_ros_backend_logic.py、tests/test_tcp_and_escape.py。
# · 真机 / 假机器人 / 仿真各自做过什么 → devlog.md、experience/*.md、scenarios/、sim/README.md。

if __name__ == "__main__":
    print(__doc__)
