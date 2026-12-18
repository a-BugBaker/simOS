"""逐周期执行受限 AST。只解释白名单节点，网络消息只能提供数据。"""

import ast
import operator
from math import ceil
from pathlib import Path

from .control import Inbox
from .kinematics import fk, ik
from .motion import movej, movel
from .simulation import DT

CONTROLLER = Path(__file__).with_name("controller.script").read_text(encoding="utf-8")
_WAITING = object()
_END_STATEMENT = object()
_OPS = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.Div: operator.truediv,
    ast.FloorDiv: operator.floordiv,
    ast.Mod: operator.mod,
}
_CMP = {
    ast.Eq: operator.eq,
    ast.NotEq: operator.ne,
    ast.Lt: operator.lt,
    ast.LtE: operator.le,
    ast.Gt: operator.gt,
    ast.GtE: operator.ge,
}


def _binary(op, left, right):
    if type(op) not in _OPS:
        raise ValueError("不支持的算术运算")
    if isinstance(op, ast.Add) and isinstance(left, str) and isinstance(right, str):
        return left + right
    if type(left) not in (int, float) or type(right) not in (int, float):
        raise ValueError("算术运算需要数字")
    return _OPS[type(op)](left, right)


class Script:
    def __init__(self, cell, source=CONTROLLER, inbox=None):
        self.cell = cell
        self.source = source
        self.inbox = inbox if inbox is not None else Inbox()
        self.running = False
        self.paused = False
        self.error = None
        self.line = 0

    def start(self, *, single=False):
        if self.running:
            raise ValueError("脚本已运行")
        tree = ast.parse(self.source)
        self.variables = {}
        self.message = None
        self.error = None
        self.line = 0
        self.running = True
        self.resume(single=single)
        self.inbox.open()
        self._program = self._block(tree.body)

    def resume(self, *, single=False):
        self.single = single
        self.paused = False

    def stop(self, reason="脚本已停止"):
        self.running = False
        self.paused = False
        self.error = reason
        self.cell.devices.do_set(0, 0)
        if not self.cell.devices.di_get(1):
            self.cell.devices.do_set(1, 0)
        self.inbox.finish(reason)

    def tick(self):
        if not self.running or self.paused:
            return
        try:
            # 每次只执行有限条不耗时语句，保证空循环期间也能响应停止。
            for _ in range(32):
                action = next(self._program)
                if action is _END_STATEMENT:
                    if self.single:
                        self.paused = True
                        return
                    continue
                if action is not _WAITING:
                    self.cell.tick(action)
                return
        except StopIteration:
            if self.running and self.message is not None:
                self.stop("脚本结束前未回复")
            elif self.running:
                self.running = False
                self.inbox.finish()
        except (ValueError, TypeError, KeyError, IndexError, ArithmeticError) as exc:
            self.stop(f"脚本第 {self.line} 行，{exc}")

    def _value(self, node):
        if isinstance(node, ast.Constant):
            return node.value
        if isinstance(node, ast.Name):
            return self.variables[node.id]
        if isinstance(node, ast.List):
            return [self._value(item) for item in node.elts]
        if isinstance(node, ast.Dict):
            return {
                self._value(k): self._value(v) for k, v in zip(node.keys, node.values)
            }
        if isinstance(node, ast.BinOp):
            return _binary(node.op, self._value(node.left), self._value(node.right))
        if isinstance(node, ast.UnaryOp):
            unary = {
                ast.USub: operator.neg,
                ast.UAdd: operator.pos,
                ast.Not: operator.not_,
            }
            return unary[type(node.op)](self._value(node.operand))
        if isinstance(node, ast.BoolOp):
            items = (bool(self._value(x)) for x in node.values)
            return all(items) if isinstance(node.op, ast.And) else any(items)
        if isinstance(node, ast.Subscript):
            return self._value(node.value)[self._value(node.slice)]
        if isinstance(node, ast.Compare):
            left = self._value(node.left)
            for op, expr in zip(node.ops, node.comparators):
                right = self._value(expr)
                if not _CMP[type(op)](left, right):
                    return False
                left = right
            return True
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and not node.keywords
        ):
            name = node.func.id
            args = [self._value(x) for x in node.args]
            io = self.cell.devices
            if name == "ik":
                q = ik(*args, seed=self.cell.q)
                if q is None:
                    raise ValueError(f"工具目标不可达 {args[0]['p']}")
                return q
            calls = {
                "di_get": io.di_get,
                "do_get": io.do_get,
                "fk": fk,
                "range": range,
                "len": len,
                "str": str,
            }
            if name in calls:
                return calls[name](*args)
        raise ValueError("不支持的表达式")

    def _block(self, statements):
        for node in statements:
            self.line = node.lineno
            if (
                isinstance(node, ast.Assign)
                and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name)
            ):
                expr = node.value
                if (
                    isinstance(expr, ast.Call)
                    and isinstance(expr.func, ast.Name)
                    and expr.func.id == "recv"
                    and not expr.args
                    and not expr.keywords
                ):
                    while not self.inbox.arrived.is_set():
                        yield _WAITING
                    self.message = self.inbox.recv()
                    value = self.message
                else:
                    value = self._value(expr)
                self.variables[node.targets[0].id] = value
            elif isinstance(node, ast.AugAssign) and isinstance(node.target, ast.Name):
                key = node.target.id
                self.variables[key] = _binary(
                    node.op, self.variables[key], self._value(node.value)
                )
            elif isinstance(node, ast.If):
                branch = node.body if self._value(node.test) else node.orelse
                yield _END_STATEMENT
                yield from self._block(branch)
                continue
            elif isinstance(node, ast.While) and not node.orelse:
                while True:
                    self.line = node.lineno
                    condition = self._value(node.test)
                    yield _END_STATEMENT
                    if not condition:
                        break
                    yield from self._block(node.body)
                continue
            elif isinstance(node, ast.For) and isinstance(node.target, ast.Name):
                items = self._value(node.iter)
                if not isinstance(items, (list, range, str)) or node.orelse:
                    raise ValueError("for 需要列表、字符串或 range，且不支持循环 else")
                for item in items:
                    self.line = node.lineno
                    self.variables[node.target.id] = item
                    yield _END_STATEMENT
                    yield from self._block(node.body)
                continue
            elif isinstance(node, ast.Expr) and isinstance(node.value, ast.Call):
                yield from self._command(node.value)
                if not self.running:
                    return
            else:
                raise ValueError("不支持的语句")
            yield _END_STATEMENT

    def _command(self, call):
        if not isinstance(call.func, ast.Name) or call.keywords:
            raise ValueError("只允许调用内置 API")
        name = call.func.id
        arity = {
            "wait": (1, 2),
            "sleep": (1,),
            "do_set": (2,),
            "movej": (1,),
            "movel": (1,),
            "reply": (0,),
            "fail": (1,),
        }
        if name not in arity or len(call.args) not in arity[name]:
            raise ValueError(f"不支持的 API 或参数数量错误 {name}")
        if name == "wait":
            deadline = max(self.cell.time, self.cell.case.planes[-1].t) + 30
            if len(call.args) == 2:
                deadline = self.cell.time + self._value(call.args[1]) / 1000
            while not self._value(call.args[0]):
                if self.cell.time >= deadline:
                    raise ValueError("等待设备反馈超时")
                yield None
            return
        args = [self._value(n) for n in call.args]
        speed = self.cell.case.speed
        if name == "do_set":
            self.cell.devices.do_set(*args)
            yield None
        elif name == "movej":
            yield from movej(self.cell.q, *args, joint=speed["joint"])
        elif name == "movel":
            yield from movel(self.cell.q, *args, **speed)
        elif name == "sleep":
            if args[0] < 0:
                raise ValueError("sleep 时间不能为负")
            for _ in range(ceil(args[0] / (1000 * DT))):
                yield None
        elif name == "reply":
            if self.message is None:
                raise ValueError("reply 前需要 recv")
            if self.message["cmd"] == "pick_place" and not self.cell.success:
                raise ValueError("工件尚未全部通过验收")
            self.running = False
            self.inbox.finish()
        elif name == "fail":
            raise ValueError(args[0])
        else:
            raise ValueError(f"不支持的 API {name}")
