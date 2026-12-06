"""Run read-only inventory or private planning on an already staged guarded station."""

import argparse
from contextlib import ExitStack
from dataclasses import replace
import json
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
WORLD = "/world/empty"


def inventory():
    from gz.msgs.empty_pb2 import Empty
    from gz.msgs.scene_pb2 import Scene
    from gz.msgs.serialized_map_pb2 import SerializedStepMap
    from gz.msgs.stringmsg_pb2 import StringMsg
    from gz.transport import Node

    node = Node()
    topics = {f"{WORLD}/{name}" for name in (
        "pose/info", "dynamic_pose/info", "state", "scene/info", "scene/deletion"
    )}
    services = {f"{WORLD}/{name}" for name in ("scene/info", "scene/graph", "state", "state_async")}
    seen_topics, seen_services = set(node.topic_list()), set(node.service_list())
    missing = (topics - seen_topics) | (services - seen_services)
    if missing:
        raise RuntimeError(f"Missing SceneBroadcaster endpoints: {sorted(missing)}")

    results = {}
    for name, kind in (("scene/info", Scene), ("scene/graph", StringMsg), ("state", SerializedStepMap)):
        before = time.monotonic_ns()
        ok, message = node.request(f"{WORLD}/{name}", Empty(), Empty, kind, 4000)
        results[name] = dict(ok=ok, start_ns=before, stop_ns=time.monotonic_ns(),
                             response_bytes=message.ByteSize() if ok else 0)
    print(json.dumps(dict(topics=sorted(seen_topics), services=sorted(seen_services),
                          requests=results), indent=2))
    if not all(result["ok"] and result["response_bytes"] for result in results.values()):
        raise RuntimeError("A SceneBroadcaster inventory request was unsuccessful")


def planning(staged, output, persistent=False, repeats=1, spacing=0, start_gate=None,
             monitor_every=0, status_only=False, persistent_poses=False):
    sys.path.insert(0, str(HERE.with_name("2026-12-06_workstation")))
    import station
    from scene_readback import PersistentSceneReader
    from world_pose_reader import PersistentWorldPoses

    status = json.loads((staged / "status.json").read_text())
    saved = json.loads((staged / "layout.json").read_text())
    if status["state"] != "PLAN_ONLY_PASSED" or status["count"] != 3:
        raise RuntimeError("The integrated three-object stationary stage did not pass")
    _, expected, samples, slots = station.build(3)
    specs = [station.Object(**dict(item, xyz=tuple(item["xyz"]), sizes=tuple(item["sizes"])))
             for item in saved["objects"]]
    if specs[:-3] != expected[:-3] or any(
        replace(actual, name=reference.name) != reference
        for actual, reference in zip(specs[-3:], expected[-3:], strict=True)
    ):
        raise RuntimeError("Staged geometry differs from the accepted layout")
    station.validate(specs, slots)
    output.mkdir()
    watch = station.pilot.MemoryWatch(output / "memory.jsonl", lambda: "private planning",
                                     rss_ceiling_mib=512)
    watch.start()
    node = None
    try:
        station.init_ros()
        node = station.w.PlanNode()
        node.memory_watch = watch
        guard = station.verify_runtime(node)
        if guard.path.name != status["guard_session"]:
            raise RuntimeError("Planning stage belongs to a different managed session")
        gz = station.w.GazeboNode()
        with ExitStack() as connections:
            reader = connections.enter_context(PersistentSceneReader()) if persistent else None
            pose_reader = connections.enter_context(PersistentWorldPoses(gz)) if persistent_poses else None
            read_poses = pose_reader.read if pose_reader is not None else None
            def read_names():
                start = time.monotonic_ns()
                names = reader.models()
                print(json.dumps(dict(scene_readback_start_ns=start, scene_readback_stop_ns=time.monotonic_ns(),
                                      models=len(names))), flush=True)
                return names

            readback = read_names if reader is not None else None
            poses = station.check_staged_scene(node, gz, specs, read_gazebo_names=readback,
                                           read_gazebo_poses=read_poses)
            if status_only:
                print(json.dumps(dict(guard=guard.path.name, verified_models=sorted(poses),
                                      monotonic_ns=time.monotonic_ns())), flush=True)
                return
            if start_gate is not None:
                start_gate.with_suffix(".ready").touch(exist_ok=False)
                deadline = time.monotonic() + 40
                while not start_gate.is_file():
                    node.actuator_guard.check()
                    watch.check()
                    if time.monotonic() >= deadline:
                        raise TimeoutError("Timed capture did not start")
                    time.sleep(.1)

            for index in range(repeats):
                target = output if repeats == 1 else output / f"repeat-{index + 1}"
                if repeats > 1:
                    target.mkdir()
                started = time.monotonic()
                print(json.dumps(dict(plan=index + 1, start_ns=time.monotonic_ns())), flush=True)
                station.plan(node, gz, specs, samples, slots, target, read_gazebo_names=readback,
                                           read_gazebo_poses=read_poses)
                print(json.dumps(dict(plan=index + 1, stop_ns=time.monotonic_ns())), flush=True)
                node.actuator_guard.check()
                if index < repeats - 1:
                    next_monitor = time.monotonic() + monitor_every
                    while time.monotonic() < started + spacing:
                        node.actuator_guard.check()
                        watch.check()
                        if monitor_every and time.monotonic() >= next_monitor:
                            station.check_staged_scene(node, gz, specs, read_gazebo_names=readback,
                                           read_gazebo_poses=read_poses)
                            next_monitor = time.monotonic() + monitor_every
                        time.sleep(.5)
    finally:
        if node is not None:
            node.destroy_node()
        if station.w.rclpy.ok():
            station.w.rclpy.shutdown()
        watch.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("inventory")
    status = commands.add_parser("status")
    status.add_argument("stage", type=Path)
    status.add_argument("output", type=Path)
    plan = commands.add_parser("plan")
    plan.add_argument("stage", type=Path)
    plan.add_argument("output", type=Path)
    plan.add_argument("--persistent-scene-reader", action="store_true")
    plan.add_argument("--persistent-pose-reader", action="store_true")
    plan.add_argument("--repeats", type=int, choices=range(1, 5), default=1)
    plan.add_argument("--spacing", type=int, default=0)
    plan.add_argument("--start-gate", type=Path)
    plan.add_argument("--monitor-every", type=int, default=0)
    args = parser.parse_args()
    if args.command == "inventory":
        inventory()
    elif args.command == "status":
        planning(args.stage, args.output, status_only=True)
    else:
        if not 0 <= args.spacing <= 180:
            parser.error("--spacing must be between 0 and 180 seconds")
        if not 0 <= args.monitor_every <= 180:
            parser.error("--monitor-every must be between 0 and 180 seconds")
        planning(args.stage, args.output, args.persistent_scene_reader,
                 args.repeats, args.spacing, args.start_gate, args.monitor_every,
                 persistent_poses=args.persistent_pose_reader)


if __name__ == "__main__":
    main()
