"""读物理回执里的限幅环节（control.commit；ADR-0133，能力 actuation-receipt.v1）。只用标准库。

    import linkfw, actuation_receipt
    with linkfw.connect(name="my-controller", point="control-runtime-v1", capabilities=[actuation_receipt.CAPABILITY]) as link:
        ...
        receipt = actuation_receipt.parse(commit, requested=sent_force)   # commit：control.commit 的内容；requested：这一步自己发出的六轴量
        if receipt.limited:
            print("已限幅", receipt.limited_axes_names(), receipt.limited_wrench)
        for t in receipt.thrusters:                                        # 有逐台推进器的模型才有
            print(t.id, t.command_fraction, t.force_n, t.max_thrust_n, t.saturated)

每个物理步四栏：请求（你这一步发出的 ControlOutput.force）→ 限幅后（按艇的执行器能力截过的六轴量）→ 实际（actuatorActual，执行器响应之后）
→ 艇体响应（physicalState）。超出能力的请求不报错，截到上限并标“已限幅”；只有格式错误才拒绝。
只给六轴合力的模型：granularity = "six-axis"，thrusters 为空；限幅后 = 每轴截到 ±commandLimits。
有推进器的模型：granularity = "per-thruster"；限幅后 = 推力分配给各台的指令推力合起来的六轴量（伺服响应之前）。
没声明 actuation-receipt.v1（或旧平台）：回执里没有这些字段，parse() 返回 recorded = False，其余为空。
"""
import json

__all__ = ["CAPABILITY", "AXES", "Thruster", "Receipt", "parse"]

CAPABILITY = "actuation-receipt.v1"
AXES = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")


class Thruster:
    """一台推进器（或螺旋桨、舵面）这一步的指令（归一）、出力、上限、饱和、卡住。"""

    __slots__ = ("id", "command_fraction", "force_n", "max_thrust_n", "efficiency", "saturated", "stuck")

    def __init__(self, item):
        self.id = item["id"]
        self.command_fraction = float(item["commandFraction"])
        self.force_n = float(item["forceN"])
        self.max_thrust_n = None if item.get("maxThrustN") is None else float(item["maxThrustN"])
        self.efficiency = None if item.get("efficiency") is None else float(item["efficiency"])
        self.saturated = bool(item["saturated"])
        self.stuck = bool(item.get("stuck", False))


class Receipt:
    """一步的物理回执。recorded：回执里有限幅环节的字段（声明了能力且平台支持）。"""

    __slots__ = ("recorded", "committed_step", "requested", "limited_wrench", "actual", "limited_axes", "limited", "granularity", "model",
                 "thrusters", "normalized_residual")

    def limited_axes_names(self):
        return [AXES[i] for i in range(6) if self.limited_axes & (1 << i)]


def parse(commit, requested=None):
    """commit：control.commit 的内容（dict）。requested：这一步自己发出的六轴量（可省）。"""
    r = Receipt()
    r.committed_step = commit.get("committedStep")
    r.requested = list(requested) if requested is not None else None
    r.actual = list(commit.get("actuatorActual") or [])
    detail = commit.get("actuationJson")
    r.recorded = "limited" in commit and detail is not None
    r.limited_wrench = list((commit.get("limitedWrench") or {}).get("values") or []) or None
    r.limited_axes = int(commit.get("limitedAxes") or 0)
    r.limited = bool(commit.get("limited", False))
    r.granularity, r.model, r.thrusters, r.normalized_residual = None, None, [], None
    if detail:
        d = json.loads(detail)
        if d.get("schemaVersion") != 1:
            raise ValueError("actuationJson 不是 oceansim-actuation-detail/1")
        r.granularity, r.model = d["granularity"], d["model"]
        r.thrusters = [Thruster(t) for t in d.get("thrusters") or []]
        r.normalized_residual = d.get("normalizedResidual")
        if r.granularity == "six-axis" and r.thrusters:
            raise ValueError("六轴粒度的回执不应带逐台数据")
    return r
