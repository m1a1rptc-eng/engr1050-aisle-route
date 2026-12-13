"""Run and document a warehouse robot routing simulation."""

import argparse
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
from pathlib import Path

Cell = tuple[int, int]
COLUMNS, ROWS = 16, 11
START, GOAL = (0, 5), (15, 5)
CLOSURE = (8, 5)
REVEAL_STEP = 5
SHELVES = frozenset(
    (x, y)
    for x in (3, 4, 7, 8, 11, 12)
    for y in (*range(1, 5), *range(6, 10))
)


@dataclass(frozen=True)
class Search:
    path: tuple[Cell, ...] | None
    expanded: tuple[Cell, ...]


def neighbors(cell: Cell, blocked: frozenset[Cell]):
    x, y = cell
    for nx, ny in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)):
        if 0 <= nx < COLUMNS and 0 <= ny < ROWS and (nx, ny) not in blocked:
            yield nx, ny


def search(start: Cell, goal: Cell, blocked: frozenset[Cell], *, use_heuristic=True):
    """Find a shortest path with A*, or with Dijkstra for comparison."""
    if start in blocked or goal in blocked:
        return Search(None, ())

    def estimate(cell: Cell):
        if not use_heuristic:
            return 0
        return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])

    order = count()
    queue = [(estimate(start), next(order), 0, start)]
    distances = {start: 0}
    parents = {}
    expanded = []
    while queue:
        _, _, distance, cell = heappop(queue)
        if distance != distances[cell]:
            continue
        expanded.append(cell)
        if cell == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parents[path[-1]])
            return Search(tuple(reversed(path)), tuple(expanded))
        for candidate in neighbors(cell, blocked):
            cost = distance + 1
            if cost >= distances.get(candidate, float("inf")):
                continue
            distances[candidate] = cost
            parents[candidate] = cell
            heappush(queue, (cost + estimate(candidate), next(order), cost, candidate))
    return Search(None, tuple(expanded))


def run_demo():
    original = search(START, GOAL, SHELVES)
    assert original.path is not None and CLOSURE in original.path
    traveled = original.path[: REVEAL_STEP + 1]
    blocked = SHELVES | {CLOSURE}
    reroute = search(traveled[-1], GOAL, blocked)
    reference = search(traveled[-1], GOAL, blocked, use_heuristic=False)
    assert reroute.path is not None and reference.path is not None
    assert len(reroute.path) == len(reference.path)
    trip = traveled[:-1] + reroute.path
    assert CLOSURE not in trip
    assert all(next_cell in neighbors(cell, blocked) for cell, next_cell in zip(trip, trip[1:]))
    return original, traveled, reroute, reference, trip


def render(output: Path, demo, *, video: bool):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter, FuncAnimation
    from matplotlib.patches import Rectangle

    original, traveled, reroute, _, trip = demo
    output.mkdir(parents=True, exist_ok=True)
    background, shelf, route_blue, navy = "#f7fbff", "#254565", "#1456a0", "#102a43"
    figure, axis = plt.subplots(figsize=(10.3, 7.1), layout="constrained")
    figure.set_facecolor(background)

    def draw(title, *, closed=False, expanded=(), route=(), before=(), robot=None):
        axis.clear()
        axis.set_facecolor(background)
        axis.set(xlim=(-0.5, COLUMNS - 0.5), ylim=(-0.5, ROWS - 0.5), aspect="equal")
        axis.set_xticks(range(COLUMNS))
        axis.set_yticks(range(ROWS))
        axis.tick_params(axis="both", length=0, colors="#425b76", labelsize=10)
        axis.set_xticks([x - 0.5 for x in range(COLUMNS + 1)], minor=True)
        axis.set_yticks([y - 0.5 for y in range(ROWS + 1)], minor=True)
        axis.tick_params(which="minor", length=0)
        axis.grid(which="minor", color="#d3e1f0", linewidth=0.7)
        axis.set_axisbelow(True)
        for spine in axis.spines.values():
            spine.set_color("#b6cde4")
        axis.set_title(title, loc="left", color=navy, fontsize=17, pad=16, weight="bold")
        for x, y in expanded:
            axis.add_patch(Rectangle((x - 0.48, y - 0.48), 0.96, 0.96, facecolor="#dcecff", linewidth=0))
        for x, y in SHELVES:
            axis.add_patch(Rectangle((x - 0.46, y - 0.46), 0.92, 0.92, facecolor=shelf, linewidth=0))
        if closed:
            x, y = CLOSURE
            axis.add_patch(Rectangle((x - 0.45, y - 0.45), 0.90, 0.90, facecolor="#bcd9fa", linewidth=0))
            axis.scatter(x, y, marker="x", s=100, color=navy, linewidths=2.6, zorder=5)
        if route:
            axis.plot(*zip(*route), color=route_blue, linewidth=3, solid_capstyle="round", zorder=3)
        if before:
            axis.plot(*zip(*before), color="#567da8", linewidth=3, linestyle="--", zorder=4)
        axis.scatter(*START, color="#567da8", s=120, zorder=5)
        axis.scatter(*GOAL, marker="D", color=route_blue, s=100, zorder=5)
        if robot is not None:
            axis.scatter(*robot, s=170, facecolors="#ffffff", edgecolors=navy, linewidths=2.2, zorder=6)

    def save(name):
        figure.savefig(output / name, dpi=145, facecolor=background)

    draw("Warehouse occupancy grid")
    save("warehouse-grid.png")
    draw("A* search with the center aisle open", expanded=original.expanded, route=original.path)
    save("initial-route.png")
    draw("Detour after the aisle closes", closed=True, expanded=reroute.expanded,
         route=reroute.path, before=traveled, robot=traveled[-1])
    save("detour.png")
    draw("Completed run · robot at the loading bay", closed=True, route=trip, robot=trip[-1])
    save("completed-run.png")

    if video:
        def frame(number):
            step = min(number, len(trip) - 1)
            if step < REVEAL_STEP:
                draw(f"Move {step:02d} · center aisle open", route=original.path, robot=trip[step])
            elif step < len(trip) - 1:
                draw(f"Move {step:02d} · following the detour", closed=True,
                     route=reroute.path, before=traveled, robot=trip[step])
            else:
                draw(f"Move {step:02d} · delivery complete", closed=True, route=trip, robot=trip[step])

        animation = FuncAnimation(figure, frame, frames=len(trip) + 5, cache_frame_data=False)
        animation.save(output / "delivery.mp4", writer=FFMpegWriter(
            fps=4, codec="libx264", extra_args=["-pix_fmt", "yuv420p", "-movflags", "+faststart"]
        ), dpi=100)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--media", type=Path, help="directory for generated plots")
    parser.add_argument("--video", action="store_true", help="also render MP4 with FFmpeg")
    args = parser.parse_args()
    if args.video and args.media is None:
        parser.error("--video requires --media")

    demo = run_demo()
    original, traveled, reroute, reference, trip = demo
    print(f"Original route: {len(original.path) - 1} moves")
    print(f"Obstacle revealed at {traveled[-1]} after {len(traveled) - 1} moves")
    print(f"New route from reveal point: {len(reroute.path) - 1} moves")
    print(f"Completed trip: {len(trip) - 1} moves")
    print(f"Expanded cells for the detour: A* {len(reroute.expanded)}, Dijkstra {len(reference.expanded)}")
    if args.media is not None:
        render(args.media, demo, video=args.video)


if __name__ == "__main__":
    main()
