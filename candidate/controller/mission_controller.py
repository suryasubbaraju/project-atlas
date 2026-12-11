"""Level 1 controller: look -> pick (with retry) -> plan a safe path -> place."""
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "sdk" / "python"))
from atlas_client import AtlasClient  # noqa: E402

HOVER = 0.14     # height above pick/place point before going straight down
MARGINS = (0.015, 0.008, 0.003)  # obstacle clearance (m): try safest first
LIMITS = [(-2.967, 2.967), (-1.745, 2.094), (-2.269, 2.094),
          (-3.142, 3.142), (-2.094, 2.094), (-3.142, 3.142)]
STEP = 0.35      # RRT step size (rad)


def need(result, what):
    if not result["ok"]:
        raise RuntimeError(f"{what} failed: {result['code']} {result.get('message', '')}")
    return result.get("data")


def free(bot, a, b, margin):
    """True if the straight joint-space move a -> b hits nothing."""
    r = bot.check_collision({"fromJoints": a, "toJoints": b}, {"safetyMargin": margin})
    return r["ok"] and not r["data"]["colliding"]


def dist(a, b):
    return math.dist(a, b)


def steer(a, b):
    d = dist(a, b)
    if d <= STEP:
        return list(b)
    return [x + (y - x) * STEP / d for x, y in zip(a, b)]


def extend(bot, tree, target, margin):
    """Grow the tree one step towards target. Returns the new node index or None."""
    near = min(range(len(tree)), key=lambda i: dist(tree[i][0], target))
    new = steer(tree[near][0], target)
    if not free(bot, tree[near][0], new, margin):
        return None
    tree.append((new, near))
    return len(tree) - 1


def branch(tree, i):
    path = []
    while i is not None:
        path.append(tree[i][0])
        i = tree[i][1]
    return path


def plan(bot, start, goal, margin, iterations=1500):
    """Direct move if safe, otherwise RRT-Connect in joint space, then shortcut."""
    if free(bot, start, goal, margin):
        return [start, goal]
    rng = random.Random(1)  # fixed seed = same path every run
    a, b = [(start, None)], [(goal, None)]
    a_is_start = True
    for _ in range(iterations):
        sample = [rng.uniform(lo, hi) for lo, hi in LIMITS]
        i = extend(bot, a, sample, margin)
        if i is not None:
            target = a[i][0]
            while True:
                j = extend(bot, b, target, margin)
                if j is None:
                    break
                if dist(b[j][0], target) < 1e-9:
                    first, second = branch(a, i)[::-1], branch(b, j)[1:]
                    path = first + second
                    if not a_is_start:
                        path.reverse()
                    return shortcut(bot, path, margin)
        a, b = b, a
        a_is_start = not a_is_start
    raise RuntimeError("No collision-free path found")


def shortcut(bot, path, margin):
    """Remove unnecessary waypoints."""
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not free(bot, path[i], path[j], margin):
            j -= 1
        out.append(path[j])
        i = j
    return out


def go_to(bot, position, yaw):
    """Plan to a gripper pose, trying every IK solution, and move there."""
    ik = need(bot.solve_ik({"position": position, "yaw": yaw}), f"IK {position}")
    start = need(bot.get_joint_positions(), "joints")
    start = start["joints"] if isinstance(start, dict) else start
    solutions = ik.get("allSolutions") or [ik["joints"]]
    for margin in MARGINS:
        for sol in solutions:
            goal = sol["joints"] if isinstance(sol, dict) else sol
            if bot.check_collision(goal, {"safetyMargin": margin})["data"]["colliding"]:
                continue
            try:
                path = plan(bot, start, goal, margin)
            except RuntimeError:
                continue
            for q in path[1:]:
                need(bot.move_joints(q, {"speedScale": 0.8}), "move")
            return
    raise RuntimeError(f"Cannot reach {position} safely")


def straight(bot, position, yaw):
    need(bot.move_to_pose({"position": position, "yaw": yaw},
                          {"mode": "linear", "speedScale": 0.5}), "linear move")


def pick(bot, object_id, attempts=4):
    for n in range(1, attempts + 1):
        # Average a few readings to reduce sensor noise.
        reads = [need(bot.get_object_pose(object_id), "pose") for _ in range(5)]
        pos = [sum(r["position"][k] for r in reads) / len(reads) for k in range(3)]
        yaw = reads[-1]["yaw"]
        above = [pos[0], pos[1], pos[2] + HOVER]
        go_to(bot, above, yaw)
        straight(bot, pos, yaw)
        result = bot.close_gripper()
        grip = need(bot.inspect_gripper(), "inspect")
        if result["ok"] and grip["holdingObjectId"] == object_id:
            straight(bot, above, yaw)
            return pos, yaw
        print(f"Grasp attempt {n} failed ({result['code']}), retrying")
        need(bot.open_gripper(), "open")
        straight(bot, above, yaw)
    raise RuntimeError("Could not grasp the object")


def run_mission(bot):
    env = need(bot.scan_environment(), "scan")
    dest = env["destination"]
    _, yaw = pick(bot, dest["targetObjectId"])

    target = list(dest["position"])
    above = [target[0], target[1], target[2] + HOVER]
    go_to(bot, above, yaw)
    straight(bot, [target[0], target[1], target[2] + 0.003], yaw)
    need(bot.open_gripper(), "release")
    straight(bot, above, yaw)

    status = need(bot.get_mission_status(), "status")
    print("SUCCESS" if status["success"] else f"FAILED: {status['reason']}")


if __name__ == "__main__":
    run_mission(AtlasClient())