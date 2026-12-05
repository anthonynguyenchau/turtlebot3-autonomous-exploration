from pathlib import Path
from math import pi
from copy import deepcopy
import xml.etree.ElementTree as ET

OUT = Path.home() / "tb3_auto_mapping_ws/src/factory_sim/worlds/factory.world"

parts = []


def box(name, x, y, z, sx, sy, sz, color, collision=True, yaw=0.0):
    c = f"{color[0]} {color[1]} {color[2]} {color[3]}"

    col = ""
    if collision:
        col = f"""
        <collision name="collision">
          <geometry>
            <box>
              <size>{sx} {sy} {sz}</size>
            </box>
          </geometry>
        </collision>
        """

    parts.append(f"""
    <model name="{name}">
      <static>true</static>

      <pose>{x} {y} {z} 0 0 {yaw}</pose>

      <link name="link">

        {col}

        <visual name="visual">

          <geometry>
            <box>
              <size>{sx} {sy} {sz}</size>
            </box>
          </geometry>

          <material>
            <ambient>{c}</ambient>
            <diffuse>{c}</diffuse>
          </material>

        </visual>

      </link>

    </model>
    """)


def cylinder(
    name,
    x,
    y,
    z,
    radius,
    length,
    color,
    roll=0.0,
    pitch=0.0,
    yaw=0.0,
    collision=False
):

    c = f"{color[0]} {color[1]} {color[2]} {color[3]}"

    col = ""

    if collision:
        col = f"""
        <collision name="collision">
          <geometry>
            <cylinder>
              <radius>{radius}</radius>
              <length>{length}</length>
            </cylinder>
          </geometry>
        </collision>
        """

    parts.append(f"""
    <model name="{name}">
      <static>true</static>

      <pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>

      <link name="link">

        {col}

        <visual name="visual">

          <geometry>
            <cylinder>
              <radius>{radius}</radius>
              <length>{length}</length>
            </cylinder>
          </geometry>

          <material>
            <ambient>{c}</ambient>
            <diffuse>{c}</diffuse>
          </material>

        </visual>

      </link>

    </model>
    """)



# ==========================================================
# COLORS
# ==========================================================

WHITE = (0.82, 0.84, 0.86, 1)       # light industrial gray
LIGHT_GREY = (0.58, 0.62, 0.66, 1)  # floor
MID_GREY = (0.32, 0.36, 0.40, 1)    # conveyor / frames
DARK_GREY = (0.12, 0.14, 0.16, 1)

BLUE = (0.05, 0.22, 0.55, 1)        # racks / robot arms
LIGHT_BLUE = (0.12, 0.45, 0.80, 1)  # delivery bays / panels

GREEN = (0.12, 0.60, 0.22, 1)       # pickup bay
BROWN = (0.48, 0.28, 0.10, 1)       # boxes / pallets

BLACK = (0.03, 0.03, 0.03, 1)
# ==========================================================
# WORLD
# ==========================================================

parts.append("""
<?xml version="1.0"?>

<sdf version="1.6">

  <world name="smart_factory">

    <include>
      <uri>model://sun</uri>
    </include>

    <scene>
      <ambient>0.85 0.85 0.85 1</ambient>
      <background>0.96 0.96 0.96 1</background>
    </scene>
""")


# ==========================================================
# FLOOR
# ==========================================================

box(
    "floor",
    0, 0, -0.05,
    28, 18, 0.1,
    LIGHT_GREY
)


# ==========================================================
# OUTER WALLS
# ==========================================================

box(
    "wall_back",
    0, 9, 1.3,
    28, 0.15, 2.6,
    WHITE
)

box(
    "wall_left",
    -14, 0, 1.3,
    0.15, 18, 2.6,
    WHITE
)

box(
    "wall_right",
    14, 0, 1.3,
    0.15, 18, 2.6,
    WHITE
)

# leave opening in front

box(
    "wall_front_left",
    -9, -9, 1.3,
    10, 0.15, 2.6,
    WHITE
)

box(
    "wall_front_right",
    9, -9, 1.3,
    10, 0.15, 2.6,
    WHITE
)


# ==========================================================
# WINDOWS
# ==========================================================

for i, x in enumerate([-10, -5, 0, 5, 10]):

    box(
        f"back_window_{i}",
        x, 8.91, 1.55,
        1.8, 0.03, 0.75,
        LIGHT_BLUE,
        False
    )


# ==========================================================
# WAREHOUSE RACK FUNCTION
# ==========================================================

def rack(prefix, cx, cy):

    # shelves

    for k, z in enumerate([0.25, 1.05, 1.85]):

        box(
            f"{prefix}_shelf_{k}",
            cx, cy, z,
            3.6, 1.1, 0.08,
            BLUE
        )

    # vertical posts

    for ix, dx in enumerate([-1.75, 1.75]):

        for iy, dy in enumerate([-0.5, 0.5]):

            box(
                f"{prefix}_post_{ix}_{iy}",
                cx + dx,
                cy + dy,
                1.15,
                0.09, 0.09, 2.3,
                BLUE
            )

    # material boxes

    n = 0

    for z in [0.58, 1.38, 2.18]:

        for dx in [-1.15, -0.35, 0.45, 1.25]:

            box(
                f"{prefix}_box_{n}",
                cx + dx,
                cy,
                z,
                0.55, 0.72, 0.48,
                BROWN,
                False
            )

            n += 1


# ==========================================================
# THREE WAREHOUSE RACKS
# ==========================================================

rack("rack_1", -10.5, 5.6)
rack("rack_2", -10.5, 3.4)
rack("rack_3", -10.5, 1.2)


# ==========================================================
# WAREHOUSE PICKUP BAY
# ==========================================================

box(
    "pickup_bay",
    -9.5, -3.9, 0.02,
    2.5, 2.2, 0.03,
    GREEN,
    False
)

box(
    "pickup_pallet",
    -9.5, -3.9, 0.18,
    1.3, 1.0, 0.22,
    BROWN
)

for i, dx in enumerate([-0.45, 0, 0.45]):

    box(
        f"pickup_box_{i}",
        -9.5 + dx,
        -3.9,
        0.52,
        0.35, 0.55, 0.45,
        BROWN,
        False
    )


# ==========================================================
# MAIN AMR AISLE
# ==========================================================

box(
    "amr_aisle",
    1, -0.65, 0.01,
    24.5, 3.1, 0.02,
    (0.69, 0.71, 0.74, 1),
    False
)

# white boundaries

box(
    "aisle_top_line",
    1, 0.9, 0.025,
    24.5, 0.07, 0.02,
    WHITE,
    False
)

box(
    "aisle_bottom_line",
    1, -2.2, 0.025,
    24.5, 0.07, 0.02,
    WHITE,
    False
)

# dashed center line

dash_positions = [
    -10.5, -9, -7.5, -6,
    -4.5, -3, -1.5, 0,
    1.5, 3, 4.5, 6,
    7.5, 9, 10.5, 12
]

for i, x in enumerate(dash_positions):

    box(
        f"center_dash_{i}",
        x, -0.65, 0.03,
        0.75, 0.08, 0.025,
        WHITE,
        False
    )


# ==========================================================
# CONVEYOR
# ==========================================================

conveyor_y = 3.7

box(
    "conveyor_left_rail",
    2,
    conveyor_y - 0.44,
    0.82,
    20,
    0.10,
    0.18,
    MID_GREY
)

box(
    "conveyor_right_rail",
    2,
    conveyor_y + 0.44,
    0.82,
    20,
    0.10,
    0.18,
    MID_GREY
)


# ==========================================================
# CONVEYOR ROLLERS
# ==========================================================

for i in range(44):

    x = -7.5 + 0.45 * i

    cylinder(
        f"roller_{i}",
        x,
        conveyor_y,
        0.85,
        0.055,
        0.80,
        LIGHT_GREY,
        roll=pi / 2
    )


# conveyor legs

for i, x in enumerate([
    -7.2, -5.4, -3.6, -1.8,
    0, 1.8, 3.6, 5.4,
    7.2, 9.0, 10.8
]):

    box(
        f"conveyor_leg_left_{i}",
        x,
        conveyor_y - 0.35,
        0.4,
        0.08,
        0.08,
        0.8,
        MID_GREY
    )

    box(
        f"conveyor_leg_right_{i}",
        x,
        conveyor_y + 0.35,
        0.4,
        0.08,
        0.08,
        0.8,
        MID_GREY
    )


# ==========================================================
# FIVE PRODUCTION CELLS
# ==========================================================

station_xs = [-6, -2, 2, 6, 10]


for station_number, x in enumerate(station_xs, start=1):

    y = 6.3

    # platform

    box(
        f"s{station_number}_platform",
        x, y, 0.04,
        2.8, 2.3, 0.08,
        WHITE,
        False
    )

    # workbench

    box(
        f"s{station_number}_bench",
        x, y, 0.48,
        1.5, 0.9, 0.85,
        WHITE
    )

    # workbench top

    box(
        f"s{station_number}_bench_top",
        x, y, 0.93,
        1.65, 1.05, 0.08,
        MID_GREY,
        False
    )


    # ======================================================
    # CELL FRAME
    # ======================================================

    for dx in [-1.25, 1.25]:

        for dy in [-0.95, 0.95]:

            box(
                f"s{station_number}_post_{dx}_{dy}",
                x + dx,
                y + dy,
                1.4,
                0.07, 0.07, 2.8,
                WHITE
            )


    box(
        f"s{station_number}_beam_back",
        x,
        y + 0.95,
        2.75,
        2.6,
        0.07,
        0.07,
        WHITE,
        False
    )

    box(
        f"s{station_number}_beam_front",
        x,
        y - 0.95,
        2.75,
        2.6,
        0.07,
        0.07,
        WHITE,
        False
    )

    box(
        f"s{station_number}_beam_left",
        x - 1.25,
        y,
        2.75,
        0.07,
        2,
        0.07,
        WHITE,
        False
    )

    box(
        f"s{station_number}_beam_right",
        x + 1.25,
        y,
        2.75,
        0.07,
        2,
        0.07,
        WHITE,
        False
    )


    # ======================================================
    # BLUE STATION SIGN
    # ======================================================

    box(
        f"s{station_number}_sign",
        x,
        y + 0.98,
        2.30,
        1,
        0.04,
        0.40,
        BLUE,
        False
    )


    # ======================================================
    # SAFETY FENCE
    # ======================================================

    box(
        f"s{station_number}_fence_left",
        x - 0.95,
        y - 1.02,
        1,
        0.07,
        0.05,
        1.8,
        DARK_GREY
    )

    box(
        f"s{station_number}_fence_right",
        x + 0.95,
        y - 1.02,
        1,
        0.07,
        0.05,
        1.8,
        DARK_GREY
    )

    box(
        f"s{station_number}_fence_bar",
        x,
        y - 1.02,
        1.65,
        1.9,
        0.05,
        0.05,
        DARK_GREY,
        False
    )


    # ======================================================
    # SIMPLE INDUSTRIAL ROBOT ARM
    # ======================================================

    cylinder(
        f"s{station_number}_arm_base",
        x - 0.25,
        y - 0.05,
        1.08,
        0.30,
        0.18,
        BLUE
    )

    cylinder(
        f"s{station_number}_arm_1",
        x - 0.38,
        y - 0.05,
        1.52,
        0.12,
        0.95,
        BLUE,
        pitch=0.55
    )

    cylinder(
        f"s{station_number}_arm_2",
        x - 0.05,
        y - 0.05,
        1.93,
        0.10,
        0.78,
        BLUE,
        pitch=-0.70
    )

    cylinder(
        f"s{station_number}_tool",
        x + 0.22,
        y - 0.05,
        2.12,
        0.07,
        0.28,
        DARK_GREY,
        pitch=0.15
    )


    # ======================================================
    # CONTROL CABINET
    # ======================================================

    box(
        f"s{station_number}_cabinet",
        x + 0.85,
        y + 0.30,
        0.65,
        0.42,
        0.55,
        1.30,
        (0.70, 0.73, 0.76, 1)
    )

    box(
        f"s{station_number}_cabinet_panel",
        x + 0.85,
        y + 0.01,
        0.85,
        0.25,
        0.03,
        0.20,
        LIGHT_BLUE,
        False
    )


# ==========================================================
# DELIVERY BAYS D1-D5
# ==========================================================

for station_number, x in enumerate(station_xs, start=1):

    bay_y = 1.25

    # blue delivery floor area

    box(
        f"d{station_number}_bay",
        x,
        bay_y,
        0.02,
        1.7,
        1.35,
        0.03,
        LIGHT_BLUE,
        False
    )

    # cart base

    box(
        f"d{station_number}_cart_base",
        x,
        bay_y,
        0.18,
        0.95,
        0.72,
        0.18,
        MID_GREY
    )

    # blue material bin

    box(
        f"d{station_number}_cart_bin",
        x,
        bay_y,
        0.52,
        0.72,
        0.55,
        0.42,
        LIGHT_BLUE,
        False
    )

    # wheels

    for dx in [-0.38, 0.38]:

        for dy in [-0.28, 0.28]:

            cylinder(
                f"d{station_number}_wheel_{dx}_{dy}",
                x + dx,
                bay_y + dy,
                0.07,
                0.06,
                0.08,
                BLACK,
                roll=pi / 2
            )


# ==========================================================
# SECOND CONVEYOR AND FIVE MATCHING STATIONS
# Mirror the existing line into the former office area. Offset keeps the
# central travel aisle between both rows of delivery carts.
# ==========================================================

for fragment in list(parts):
    if not fragment.lstrip().startswith('<model '):
        continue
    model = ET.fromstring(fragment)
    name = model.attrib['name']
    prefix = name.split('_')[0]
    is_station = prefix in ['s1', 's2', 's3', 's4', 's5']
    is_delivery = prefix in ['d1', 'd2', 'd3', 'd4', 'd5']
    if not (name.startswith(('conveyor_', 'roller_')) or is_station or is_delivery):
        continue
    model = deepcopy(model)
    if is_station or is_delivery:
        model.attrib['name'] = prefix[0] + str(int(prefix[1:]) + 5) + name[len(prefix):]
    else:
        model.attrib['name'] = 'line2_' + name
    pose = model.find('pose')
    values = [float(v) for v in pose.text.split()]
    values[1] = -values[1] - 1.3
    # All station parts have zero yaw; mirror cylinder tilt about Y.
    values[3] = -values[3]
    values[5] = -values[5]
    pose.text = ' '.join(str(v) for v in values)
    parts.append(ET.tostring(model, encoding='unicode'))


# ==========================================================
# END WORLD
# ==========================================================

parts.append("""
  </world>

</sdf>
""")


# ==========================================================
# WRITE FILE
# ==========================================================

OUT.parent.mkdir(
    parents=True,
    exist_ok=True
)

world_text = "".join(parts).lstrip()
OUT.write_text(world_text, encoding="utf-8")
# The ROS package launch reads this copy; keep both existing files in sync.
launch_world = OUT.parents[2] / "tb3_auto_mapping/worlds/factory.world"
launch_world.write_text(world_text, encoding="utf-8")

print()
print("Factory created successfully:")
print(OUT)
print()