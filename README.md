# digital-twins

> **This repository has moved to [DREAMS-lab/digital-twins](https://github.com/DREAMS-lab/digital-twins).** This copy is archived and read-only; all branches and history are there.

PX4 Gazebo SITL vehicle packs for the Earth Innovation Hub / DREAMS Lab digital twins.

Each vehicle folder is what must be installed into a twin container so an image
rebuild does not lose the lab's setup. Ops scripts that know private addressing
(watchdogs, zenoh configs, pose tokens) stay in the private lab infra repo, not here.

## Worlds

Each world runs as a browser desktop (OpenUAV-style noVNC) with stock PX4 autopilots
in the loop, and can be driven from the DeepGIS chat panel on its port.

### Lunar south pole: rover + moonfall hopper at the DeepGIS moonbase

<img src="lunar_south_pole/media/moonbase_reel.gif" width="100%" alt="Lunar south pole moonbase mission">

An Earth Rover carries the moonfall hopper across the Shackleton - de Gerlache ridge
(LOLA terrain, 1.62 m/s², sun 1.5° above the horizon) to the DeepGIS lunar base; the
hopper surveys the base from a 65 m ring and lands back on the parked rover. Started
from the chat with "execute south pole moonbase mission"; 3-12x speed, Gazebo beside the
AR HUD. [MP4](lunar_south_pole/media/moonbase_reel.mp4) ·
[`lunar_south_pole/`](lunar_south_pole/)

### Cis-lunar orbit: Interstellar-themed docking

<img src="moonfall/media/moonfall_reel.gif" width="100%" alt="moonfall docking with a spinning station">

A small spacecraft in 100 km lunar orbit finds a station spinning at up to 15 deg/s,
matches its spin and docks using only its cameras.
[MP4](moonfall/media/moonfall_reel.mp4) · [`moonfall/`](moonfall/) ·
[tech report](papers/moonfall-techreport/moonfall_techreport.pdf)

The same mission in real time (2 min 54 s), as an operator sees it: asked for in the
DeepGIS chat panel, flown in Gazebo, with the camera HUD in rqt. Captions mark each stage
(approach, handover, hold, match, close, docked).

<a href="moonfall/media/moonfall_realtime.mp4"><img src="moonfall/media/moonfall_realtime_poster.jpg" width="100%" alt="moonfall real-time run: chat panel, Gazebo and camera HUD"></a>

[Real-time MP4](moonfall/media/moonfall_realtime.mp4) (no audio; annotated by
`moonfall/media/make_reel/annotate_realtime.py`)

### Kiwanis Lake: CoRAL boat + AUV

<img src="papers/coral-preprint/full_loop_synced.gif" width="100%" alt="CoRAL full loop at Kiwanis Lake">

The Heron boat **otter_k** carries the **xudrone** AUV docked under its hull; the AUV
undocks to search, then rendezvous with the boat and re-docks (one full-loop run: top-down
and 3D tracks above, Gazebo and the AUV HUD below).
[Demo reel MP4](papers/coral-preprint/demo_reel.mp4) ·
[`udrone/`](udrone/) · [preprint](papers/coral-preprint/coral_kiwanis.pdf)

https://github.com/user-attachments/assets/46dff431-1314-43bf-a0ac-9f17cd3ea11b

### Bishop fault scarp (Locutus): kestrel drone + badger rover

<img src="kestrel/media/locutus_flyaround.gif" width="100%" alt="Locutus world fly-around">

The Bishop fault-scarp terrain with the **kestrel** x500 gimbal drone and the **badger**
Earth Rover parked on it (camera fly-around, GIF at 2x speed).
[MP4](kestrel/media/locutus_flyaround.mp4) · [`kestrel/`](kestrel/) · [`badger/`](badger/)

### On-demand worlds: twin builder

<img src="twin_builder/docs/img/gazebo_buildings.png" width="100%" alt="twin builder world with OSM buildings">

A superuser confirm in the DeepGIS AI Pilot builds a session twin at a Cesium look-at
point: a north-up satellite ground patch with OpenStreetMap building footprints as
boxes, and one x500_gimbal session drone.
[AI Pilot confirmation](twin_builder/docs/img/pilot_confirm.png) · [`twin_builder/`](twin_builder/)

## Packs

| folder | callsign(s) | vehicle | container | panel | ROS / Gazebo | world |
|---|---|---|---|---|---|---|
| [`lunar_south_pole/`](lunar_south_pole/) | **southpole** | Earth Rover + moonfall hopper | `digital-twin-lunar-south-pole` | :40033 | domain 32 / `GZ_PARTITION=lunar_south_pole` | Lunar south pole (moonbase) |
| [`moonfall/`](moonfall/) | **moonfall** | moonfall spacecraft + spinning station | `digital-twin-moonfall` | :40044 | domain 63 / `GZ_PARTITION=moonfall` | 100 km lunar orbit |
| [`udrone/`](udrone/) | **otter_k** + **xudrone** | Heron ASV + uDrone AUV (CoRAL pair) | `digital-twin-aquatic` | :40077 | domain 84 / `GZ_PARTITION=aquatic` | Kiwanis Lake |
| [`kestrel/`](kestrel/) | **kestrel** | PX4 `x500_gimbal` (stock) | `digital-twin-locutus` | :40088 | domain 53 | Bishop scarp |
| [`badger/`](badger/) | **badger** | Earth Rover trike | `digital-twin-locutus` | (with kestrel) | domain 53 | Bishop scarp |
| [`twin_builder/`](twin_builder/) | `ktwin-*` (on demand) | x500_gimbal session | `digital-twin-session-*` | (ephemeral) | (per session) | Cesium look-at patch |
| [`otter/`](otter/) | **otter** | Clearpath Heron ASV | `digital-twin-water-tempe-lake` (stopped) | (none) | domain 27 | Tempe Town Lake |

**Pinned PX4 for otter / aquatic:** `v1.16.0-alpha2-441` (`9ac03f03eb`). The
rover_differential guidance patch under `otter/px4/` applies to that tree.

## How the packs relate

- **lunar_south_pole** and **moonfall** are the two lunar worlds; the south pole
  reuses the moonfall hopper on an Earth Rover's pad.
- **otter** is the surface-boat pack for Tempe Town Lake; its container is stopped.
- **udrone** is the aquatic *sandbox*. It installs a CoRAL two-robot mode into
  `:40077` (boat callsign **otter_k**, AUV callsign **xudrone**) and never
  touches the otter pack. The Heron model/physics come from the same
  lineage as `otter/`; the AUV, Kiwanis world, latch plugin, and tests live here.
- **kestrel** + **badger** share Locutus (same two-robot PX4-instance pattern the
  aquatic pack copies).
- **twin_builder** is the AI Pilot on-demand twin worker; it never replaces
  Locutus, otter, or aquatic.

## Aquatic sandbox (quick start)

```bash
# on dreamslab, from a checkout of this repo
C=digital-twin-aquatic bash udrone/install.sh   # sim must be stopped / disarmed
docker exec digital-twin-aquatic simctl start    # otter_k + docked xudrone
docker exec digital-twin-aquatic simctl status
docker exec digital-twin-aquatic /root/udrone_boat/src/run_test.sh latch
docker exec digital-twin-aquatic simctl stop
```

Full start/stop, demos, and design notes: [`udrone/README.md`](udrone/README.md).
Boat pack install/tests: [`otter/README.md`](otter/README.md).
Lunar south pole install, run and mission: [`lunar_south_pole/README.md`](lunar_south_pole/README.md).

## Related

- Twin image recipe (Locutus / kestrel): [`Open-UAV/openuav-turbovnc`](https://github.com/Open-UAV/openuav-turbovnc) `Dockerfile.twin` and `terrain/bishop_scarp/`
- On-robot ROS (executors, relays): [`DREAMS-lab/dreams_llm_ros2`](https://github.com/DREAMS-lab/dreams_llm_ros2)
- Globe / AI pilot: [`DREAMS-lab/deepgis`](https://github.com/DREAMS-lab/deepgis)
- CoRAL concept (field): [`Earth-Innovation-Hub/coral`](https://github.com/Earth-Innovation-Hub/coral)
- ICRA-style draft of the Kiwanis twin's joint mission: [`papers/coral-preprint/coral_kiwanis.pdf`](papers/coral-preprint/coral_kiwanis.pdf)
- moonfall tech report: [`papers/moonfall-techreport/moonfall_techreport.pdf`](papers/moonfall-techreport/moonfall_techreport.pdf)
