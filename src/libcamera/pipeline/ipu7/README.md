# IPU7 pipeline handler

The `ipu7` pipeline handler supports MIPI CSI-2 cameras connected to the Intel
IPU7 family of image processing units. It is built on the Intel IPU7 camera
HAL ([ipu7-camera-hal](https://github.com/intel/ipu7-camera-hal)), which is
included as a git submodule and compiled into libcamera, and on the `ipu7` IPA
module, which runs the Intel 3A (CCA) algorithms in a separate process.

See [DESIGN.md](DESIGN.md) for the architecture and software design.

## Supported IPU versions

The IPU generation is selected at build time with the `ipu7-version` option.
One build supports a single IPU generation.

| `ipu7-version` | IPU      | Platform    | HAL configuration    |
| -------------- | -------- | ----------- | -------------------- |
| `ipu7x`        | IPU7     | Lunar Lake  | `config/linux/ipu7x`   |
| `ipu75xa`      | IPU7.5   | Panther Lake| `config/linux/ipu75xa` |
| `ipu8`         | IPU8     | Nova Lake   | `config/linux/ipu8`    |

The default is `ipu75xa`. The kernel side is the `intel-ipu7` ISYS/PSYS
driver; the pipeline handler matches the `intel-ipu7` media device.

Supported streams:

- Up to three video streams (`Viewfinder`, `VideoRecording`) and two still
  streams (`StillCapture`) in `NV12`, and one `Raw` stream in `SGRBG10`.
- Sizes are those listed in the HAL sensor configuration.
- Only HAL cameras whose sensor is present and that offer an NV12 or SGRBG10
  configuration are registered.

## Media topology

The HAL sensor configuration file (`sensors/<sensor>.json`) normally describes
the media controller topology of the camera in its `MediaCtlConfig` section:
the links, formats, routes and video nodes from the sensor to the ISYS capture
node. When a sensor file has no `MediaCtlConfig`, the pipeline handler
generates it from the media graph with the libcamera `MediaGraphWalker`:

- The path is found by walking the graph upstream from the ISYS capture video
  nodes to the sensor entity, through the CSI-2 receiver of the port given in
  `availableSensors` (e.g. `ov13b10-wf-0`) if any. A path that the current
  routing of the subdevices already feeds is preferred; otherwise the first
  path is used, and its routes are set when the camera starts.
- The sensor runs at its largest Bayer format, which is also the ISYS output.
- The configuration enables the links of the path, sets the format on the
  sensor source pad and on every subdevice sink pad, sets the routes of the
  subdevices that support streams, and names the capture
  node (`VIDEO_GENERIC`), receiver (`VIDEO_ISYS_RECEIVER`) and sensor
  (`VIDEO_PIXEL_ARRAY`). One configuration is generated per `mcId` used by the
  `supportedStreamConfig` entries.

The generated topology is logged in the `IPU7Topology` category at the `INFO`
level. A `MediaCtlConfig` in the sensor file always takes precedence.

Supported controls follow the upstream libcamera semantics (AE, AWB, AF,
FrameDurationLimits, ScalerCrop, ...); the `ipu7` vendor controls add
EdgeMode, Tonemap and JPEG application segment controls.

## Source layout

| Path                         | Contents                                              |
| ---------------------------- | ----------------------------------------------------- |
| `ipu7.cpp`                   | Pipeline handler, camera data and configuration       |
| `*StateMachine.*`, `Camera3AMetadata.*`, `ParameterConverter.*` | 3A state machines and control/metadata conversion |
| `Frames.*`, `ZslCapture.*`   | Request and buffer tracking, ZSL                      |
| `PrivacyControl.*`, `HwPrivacyControl.*`, `MakerNoteBuilder.*` | Privacy mode, maker note |
| `hal/`                       | libcamera variants of HAL files (take precedence over the submodule) |
| `MediaCtlConfGenerator.cpp`  | MediaCtlConfig generated from the media graph for sensor files without one |
| `ipa/`                       | IPA client: CcaClient (IntelCca over IPC), IPA client threads, shared memory |
| `ipu7-camera-hal/`           | Submodule: Intel IPU7 camera HAL, used unmodified     |
| `../../../ipa/ipu7/`         | IPA modules `ipa_ipu7` and `ipa_ipu7_igpu`            |

## Dependencies

- The Intel IPU7 imaging libraries (`ia_imaging-<ver>`, `ia_cca-<ver>`,
  `ia_log-<ver>`, from
  [ipu7-camera-bins](https://github.com/intel/ipu7-camera-bins)), found with
  pkg-config as `ia_imaging-<ver>`.
- `expat`, `jsoncpp` (HAL configuration parsing).
- The HAL configuration files for the IPU version, installed in
  `<sysconfdir>/camera/<ver>/`.

## Build

Fetch the submodule, then configure libcamera with the pipeline handler and
the IPA:

```sh
git submodule update --init src/libcamera/pipeline/ipu7/ipu7-camera-hal

meson setup build \
    -Dpipelines=ipu7 \
    -Dipas=ipu7 \
    -Dipu7-version=ipu8 \
    -Dsysconfdir=/etc
ninja -C build
sudo ninja -C build install
```

Options:

| Option         | Default   | Description                                              |
| -------------- | --------- | -------------------------------------------------------- |
| `ipu7-version` | `ipu75xa` | IPU generation: `ipu7x`, `ipu75xa` or `ipu8`              |
| `ipu7-igpu`    | `false`   | Build the `ipa_ipu7_igpu` module and connect to it (not used yet) |

If the imaging libraries are not installed in a standard location, point
`-Dpkg_config_path` at their `.pc` files and make sure the `prefix` in those
files is correct. The libraries depend on each other, so
`-Dcpp_link_args=-Wl,-rpath-link,<libdir>` may be needed as well.

The HAL reads its configuration from `<sysconfdir>/camera/<ver>/`
(`CAMERA_DEFAULT_CFG_PATH`). libcamera does not install these files. Install
them from the submodule if the system does not provide them:

```sh
sudo mkdir -p /etc/camera
sudo cp -r src/libcamera/pipeline/ipu7/ipu7-camera-hal/config/linux/ipu8 /etc/camera/
```

The build produces:

- `libcamera.so` with the pipeline handler and the HAL core linked in.
- `ipa_ipu7.so`, the 3A IPA module, linked to the imaging libraries.
- `ipa_ipu7_igpu.so` only with `-Dipu7-igpu=true`.

## Usage

The PSYS device node (`/dev/ipu7-psys0`) is usually only accessible to root,
so run applications with sufficient privileges.

```sh
# List cameras
cam -l

# Capture 100 NV12 frames from the first camera
cam -c1 -C100 -s width=1280,height=960

# Print metadata, save frames
cam -c1 -C10 --metadata -F/tmp/frame-#.bin

# Two cameras at the same time
cam -c1 -C100 -c2 -C100

# GStreamer
gst-launch-1.0 libcamerasrc camera-name=camera0 ! video/x-raw,format=NV12,width=1280,height=960 ! videoconvert ! autovideosink
```

Cameras are named `cameraN` after the HAL camera id.

Logging:

| Variable               | Effect                                                    |
| ---------------------- | --------------------------------------------------------- |
| `LIBCAMERA_LOG_LEVELS` | libcamera categories, e.g. `IPU7:DEBUG,IPAIPU:DEBUG`        |
| `cameraDebug`          | HAL log level bitmask (`CamHAL[...]` lines)                |
| `logSink=terminal`     | Send HAL logs to the terminal                             |
| `CAMERA_CFG_PATH`      | HAL configuration directory, with a trailing `/` (default `<sysconfdir>/camera/<ver>/`) |
