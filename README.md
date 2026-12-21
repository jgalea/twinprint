<h1 align="center">twinprint</h1>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/LICENSE-MIT-5C9E31?style=for-the-badge" alt="License"></a>
  <a href="https://rebelcode.com"><img src="https://img.shields.io/badge/BUILT%20BY-REBELCODE-8A2BE2?style=for-the-badge" alt="Built by"></a>
</p>

<p align="center"><b>Scan an object or a place from a phone, gimbal or drone video, look at it in 3D, and print a copy at real size.</b></p>

## What it does

- `scan` builds a textured 3D model of an object with Apple's Object Capture, from a video or a set of photos. It works with any camera, indoors and out.
- `map` builds a top-down map and a 3D model of an area with OpenDroneMap. It reads the GPS that DJI drones write into every video frame (or the `.SRT` file next to the clip) and stamps it onto the frames.
- `print` turns either result into a closed, flat-based STL and 3MF at the size you ask for, resting on a stable side with the scan's up direction preferred, and checks it fits a 256 mm bed.
- `view` opens a local page with the model, the map, a preview of the print and every file to download. AirDrop the `.usdz` to an iPhone to place the object in a room in AR.

## Install

macOS on Apple Silicon, with [uv](https://docs.astral.sh/uv/), `ffmpeg` and `exiftool` (`brew install ffmpeg exiftool`). `scan` compiles its small Swift helper on first use, which needs the Xcode command line tools. The viewer downloads Google's model-viewer library once and checks it against a pinned hash. `map` also needs Docker and pulls `opendronemap/odm`.

```
git clone https://github.com/jgalea/twinprint
ln -s "$PWD/twinprint/twinprint.py" ~/.local/bin/twinprint
```

## Scan an object and print it

```
twinprint scan mug.MOV -o ~/scans/mug
twinprint print ~/scans/mug --size 95
```

`--size` is the longest side of the print in millimetres. Measure the real object for a life-size copy, or pick any size for a scaled one. If the preview shows it lying the wrong way, rerun `print` with `--up`.

Filming tips: walk slowly all the way round the object twice, once from about level and once from above, keeping it filling most of the frame. Matte, textured objects scan best. Put plain, shiny or see-through objects on a patterned surface such as a newspaper.

`scan ... --size 95` does both steps in one go.

## Map an area from a drone

```
twinprint info DJI_0001.MP4
twinprint map DJI_0001.MP4 DJI_0002.MP4 -o ~/scans/garden --profile default
twinprint print ~/scans/garden --size 180
```

For a single building, fly two slow circles round it, one low with the camera tilted down about 30° and one higher at about 60°. For a flat area, fly parallel lines with the camera pointing straight down, overlapping each line by 70 to 80%, at 10 to 30 m. `info` shows how far each clip travelled, how much it turned and how much the height changed, before you spend time processing it. Georeferenced maps are in metres, so `--scale 1:500` prints them at a true scale.

## Hand prints to your slicer or print queue

`print --send` runs the command in `TWINPRINT_HANDOFF`, with `{}` replaced by the 3MF path. Without it, the 3MF opens in its default app.

```
export TWINPRINT_HANDOFF='open -a "Bambu Studio" {}'
```

## Options

| Command | Option | Default | |
|---|---|---|---|
| `scan` | `--detail preview\|reduced\|medium\|full` | `medium` | Model detail |
| `scan` | `--step` | `0.25` | Seconds between frames taken from video |
| `scan` | `--no-mask` | off | Keep the surroundings instead of isolating the object |
| `map` | `--profile fast\|default\|high` | `default` | OpenDroneMap quality |
| `map` | `--min-move`, `--min-turn` | `0.4` m, `3`° | Skip near-identical frames while hovering |
| `map` | `--odm-args ...` | | Any other OpenDroneMap flag, last on the line |
| `print` | `--up auto\|x\|y\|z\|-x\|-y\|-z` | `auto` | Which way is up |
| `print` | `--base` | `1.0` | Millimetres cut off the bottom for a flat base |
| `scan`, `map` | `--resume` | | Reuse the frames already in the job folder |

## Job folder

```
job.json, index.html       summary and viewer
frames/                    frames used by scan
scan/model.usdz, scan/obj  Object Capture output
project/                   OpenDroneMap project (orthophoto GeoTIFF, textured model, point cloud, report)
print/NAME.stl|3mf|glb     printable model and its preview
```

## License

MIT
