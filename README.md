# JoyDrive
JoyDrive attempts to provide a physically faithful driving experience. 


Rust physics core (`core/`), Blender car (`assets/`), Godot 4 front end
(`godot/`). The core streams body poses over TCP; Godot only renders.

## Run

    cd core && cargo build --release
    ./target/release/serve 7878 0      # 0 car, 1 jenga, 2 balls, 3 dice
    # then open godot/ in Godot 4.4 and press F5

## Keys

- 1 Auto (driver drives the lap), 2 Assist (driver shifts and works the
  clutch, you steer and use pedals), 3 Manual (E/Q gears, C clutch)
- W/S throttle and brake, A/D steer, L racing line
- F1 car, F2 jenga, F3 balls, F4 dice, R reset, Space wrecking ball or
  shake the cup (toy scenes); arrows orbit the camera

## Rebuild the car mesh

    pip install bpy
    python assets/make_car.py godot/car.glb

## Bins

`lap <secs> hinge|balls`, `launch`, `cartest`, `bear`, `springs`, `toys`.

## Track

The car runs the Nordschleife: layout from OpenStreetMap, heights from
SRTM sampled along the road and smoothed. Data scripts are in `data/`
(`loop.py`, `heights.py`, `export.py`), the result is
`core/src/nordschleife.csv`. The server needs about 8 s to build the
track when a client connects.
