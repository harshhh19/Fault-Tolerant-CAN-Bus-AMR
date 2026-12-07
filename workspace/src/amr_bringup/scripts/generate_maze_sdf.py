#!/usr/bin/env python3
"""Generate the exact 8x8 orthogonal maze SDF and verify 64/64 BFS connectivity."""

from collections import deque
from pathlib import Path

CELL_SIZE = 1.6
WALL_THICKNESS = 0.15
WALL_HEIGHT = 1.0

# Horizontal internal walls between row r and r+1 (0=South .. 7=North)
H_WALLS = {
    0: {1, 2, 4, 5, 6},
    1: {0, 3, 4},
    2: {5, 6},
    3: {1, 2, 3, 4},
    4: {2, 4, 5},
    5: {1, 3, 4, 6},
    6: {0, 3, 4},
}

# Vertical internal walls between col c and c+1 (0=West .. 7=East)
V_WALLS = {
    0: {1, 3, 4, 5, 6},
    1: {2, 3, 7},
    2: {2, 4, 5},
    3: {0, 2, 7},
    4: {2},
    5: {2, 4, 5},
    6: {1, 3, 4, 5, 6},
}


def neighbors(r: int, c: int):
    res = []
    if r < 7 and c not in H_WALLS.get(r, set()):
        res.append((r + 1, c))
    if r > 0 and c not in H_WALLS.get(r - 1, set()):
        res.append((r - 1, c))
    if c < 7 and r not in V_WALLS.get(c, set()):
        res.append((r, c + 1))
    if c > 0 and r not in V_WALLS.get(c - 1, set()):
        res.append((r, c - 1))
    return res


def verify_connectivity() -> list[tuple[int, int]]:
    start = (0, 3)
    goal = (7, 3)
    queue = deque([(start, [start])])
    visited = {start}
    solution = []
    while queue:
        cur, path = queue.popleft()
        if cur == goal:
            solution = path
        for nxt in neighbors(*cur):
            if nxt not in visited:
                visited.add(nxt)
                queue.append((nxt, path + [nxt]))

    assert len(visited) == 64, f"Expected 64 reachable cells, got {len(visited)}"
    assert solution, "No path found from (0,3) to (7,3)"

    for r in range(7, -1, -1):
        top = "+" + "".join(
            ("   +" if c == 3 else "---+") if r == 7 else ("---+" if c in H_WALLS[r] else "   +")
            for c in range(8)
        )
        print(top)
        mid = "|" + "".join(
            (" * " if (r, c) in solution else "   ") + (("|" if r in V_WALLS[c] else " ") if c < 7 else "|")
            for c in range(8)
        )
        print(mid)
    print("+" + "".join("   +" if c == 3 else "---+" for c in range(8)))
    print(f"BFS verified: {len(visited)}/64 cells reachable, solution length={len(solution)} cells.")
    print("Path:", " -> ".join(f"({r},{c})" for r, c in solution))
    return solution


def build_sdf() -> str:
    models = []

    def add_wall(name, cx, cy, sx, sy, color="0.15 0.35 0.65 1", diff="0.2 0.45 0.8 1"):
        models.append(
            f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {WALL_HEIGHT / 2.0:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><box><size>{sx:.4f} {sy:.4f} {WALL_HEIGHT:.4f}</size></box></geometry></collision>
        <visual name="vis"><geometry><box><size>{sx:.4f} {sy:.4f} {WALL_HEIGHT:.4f}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{diff}</diffuse></material>
        </visual>
      </link>
    </model>"""
        )

    s = CELL_SIZE
    t = WALL_THICKNESS

    # Outer perimeter (12.8m x 12.8m) with col 3 (x=-1.6..0.0) open on South & North
    add_wall("maze_outer_west", -6.4, 0.0, t, 12.8 + t, "0.35 0.4 0.45 1", "0.55 0.6 0.65 1")
    add_wall("maze_outer_east", 6.4, 0.0, t, 12.8 + t, "0.35 0.4 0.45 1", "0.55 0.6 0.65 1")
    add_wall("maze_outer_south_w", -4.0, -6.4, 4.8 + t, t, "0.35 0.4 0.45 1", "0.55 0.6 0.65 1")
    add_wall("maze_outer_south_e", 3.2, -6.4, 6.4 + t, t, "0.35 0.4 0.45 1", "0.55 0.6 0.65 1")
    add_wall("maze_outer_north_w", -4.0, 6.4, 4.8 + t, t, "0.35 0.4 0.45 1", "0.55 0.6 0.65 1")
    add_wall("maze_outer_north_e", 3.2, 6.4, 6.4 + t, t, "0.35 0.4 0.45 1", "0.55 0.6 0.65 1")

    # South entrance bay (3.2m x 2.4m, x=-2.4..+0.8, y=-8.8..-6.4)
    add_wall("south_bay_w", -2.4, -7.6, t, 2.4 + t, "0.75 0.45 0.1 1", "0.85 0.55 0.15 1")
    add_wall("south_bay_e", 0.8, -7.6, t, 2.4 + t, "0.75 0.45 0.1 1", "0.85 0.55 0.15 1")
    add_wall("south_bay_s", -0.8, -8.8, 3.2 + t, t, "0.75 0.45 0.1 1", "0.85 0.55 0.15 1")

    # North exit bay (3.2m x 2.4m, x=-2.4..+0.8, y=+6.4..+8.8)
    add_wall("north_bay_w", -2.4, 7.6, t, 2.4 + t, "0.1 0.65 0.35 1", "0.15 0.8 0.45 1")
    add_wall("north_bay_e", 0.8, 7.6, t, 2.4 + t, "0.1 0.65 0.35 1", "0.15 0.8 0.45 1")
    add_wall("north_bay_n", -0.8, 8.8, 3.2 + t, t, "0.1 0.65 0.35 1", "0.15 0.8 0.45 1")

    for r, cols in sorted(H_WALLS.items()):
        cy = -6.4 + (r + 1) * s
        for c in sorted(cols):
            cx = -6.4 + (c + 0.5) * s
            add_wall(f"h_r{r}_c{c}", cx, cy, s + t, t)

    for c, rows in sorted(V_WALLS.items()):
        cx = -6.4 + (c + 1) * s
        for r in sorted(rows):
            cy = -6.4 + (r + 0.5) * s
            add_wall(f"v_c{c}_r{r}", cx, cy, t, s + t)

    return f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="amr_maze">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 15 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.35 0.35 0.35 1</ambient><diffuse>0.55 0.55 0.55 1</diffuse></material>
        </visual>
      </link>
    </model>

{chr(10).join(models)}
  </world>
</sdf>
"""


def main() -> None:
    verify_connectivity()
    out_path = Path(__file__).resolve().parent.parent / "worlds" / "amr_maze.sdf"
    out_path.write_text(build_sdf())
    print(f"Wrote {out_path}")


if __name__ == "__main__":
    main()
