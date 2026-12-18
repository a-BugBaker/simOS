"""从仓库根目录运行 python -m simos。"""

import argparse
import sys


def main():
    parser = argparse.ArgumentParser(description="simOS 六轴机械臂仿真与 FK/IK 评测")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--headless", action="store_true", help="无窗校验一轮并退出")
    mode.add_argument("--once", action="store_true", help="三维窗口播放一轮并退出")
    mode.add_argument("--serve", action="store_true", help="仅启动 FK/IK TCP 评测服务")
    parser.add_argument(
        "--motion", action="store_true", help="播放 M2 关节与直线运动演示"
    )
    parser.add_argument("--port", type=int, help="评测端口，默认 9000")
    parser.add_argument("case", nargs="?", help="抓放用例 JSON，例 examples/demo.json")
    parser.add_argument(
        "--control-port", type=int, default=9001, help="脚本 TCP 端口，默认 9001"
    )
    parser.add_argument(
        "--listen", action="store_true", help="在用例场景等待外部控制消息"
    )
    args = parser.parse_args()
    if args.listen and not args.case:
        parser.error("--listen 需要指定用例")
    if args.case:
        if (
            args.serve
            or args.motion
            or args.port is not None
            or not 0 <= args.control_port <= 65535
        ):
            parser.error(
                "用例不能与 --serve、--port 或 --motion 合用，控制端口范围 0 到 65535"
            )
        from .cases import load_case
        from .job import run_case

        try:
            case = load_case(args.case)
            if not run_case(case, args.headless, args.control_port, args.listen):
                raise SystemExit(1)
        except (ValueError, OSError, OverflowError) as exc:
            parser.error(str(exc))
        return
    if args.port is not None and (not args.serve or not 0 <= args.port <= 65535):
        parser.error("--port 只适用于 --serve，端口范围 0 到 65535")
    if args.serve:
        if args.motion:
            parser.error("--serve 不运行运动演示")
        from .protocol import serve

        try:
            serve(9000 if args.port is None else args.port)
        except OSError as exc:
            parser.error(f"评测服务无法启动，{exc}")
        return

    if not (args.headless or args.once or args.motion):
        from .gui import launch

        launch(args.control_port)
        return

    from .demo import run

    run(headless=args.headless, once=args.once, motion=args.motion)


if __name__ == "__main__":
    if not sys.stdout.isatty():
        sys.stdout.reconfigure(encoding="utf-8")
    main()
