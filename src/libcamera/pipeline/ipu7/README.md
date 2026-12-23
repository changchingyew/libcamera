# IPU7 pipeline handler

The `ipu7` pipeline handler supports MIPI CSI-2 and GMSL cameras connected to
the Intel IPU7 family of image processing units. Raw sensors that the Intel
IPU7 camera HAL ([ipu7-camera-hal](https://github.com/intel/ipu7-camera-hal))
has a configuration for are processed by the IPU processing system (PSYS) with
the Intel 3A (CCA) algorithms. The HAL is included as a git submodule and
compiled into libcamera, and the 3A algorithms run in the `ipu7` IPA module,
in a separate process.

The other sources of the media device are cameras of the `multistream`
pipeline handler, which the `ipu7` pipeline handler uses for them:

| Source                                    | Camera              | Processing                       |
| ----------------------------------------- | ------------------- | -------------------------------- |
| Raw sensor with a HAL configuration       | HAL camera          | PSYS, Intel 3A (`ipa_ipu7`)      |
| Other raw sensor                          | Software ISP camera | Software ISP (`ipa_softisp`)     |
| YUV or RGB source (GMSL module with ISP, depth camera, HDMI bridge) | Direct capture camera | None, captured by the ISYS |

All cameras share one `MediaPathAllocator`, so the cameras behind one GMSL
deserializer, such as an ar0234 processed by the HAL and isx031 modules with
an on-board ISP, can be configured and run together.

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
driver; the pipeline handler matches the `intel-ipu7` media device, or the
`intel-ipu6` one of mainline kernels that drive the IPU7.x ISYS (model
`ipu7*`).

## Which pipeline handler takes the device

The `ipu7` pipeline handler tries to match before the `multistream` and
`simple` pipeline handlers (it is linked first, whatever the order of the
`pipelines` option). It claims the ISYS only when it registers at least one
HAL camera. Otherwise, for instance on a board with YUV GMSL cameras only, it
releases the HAL and leaves the device to the `multistream` pipeline handler
(multiplexed sources) or the `simple` pipeline handler. The
`pipelines_match_list` configuration option overrides the order.

## HAL cameras

- Up to three video streams (`Viewfinder`, `VideoRecording`) and two still
  streams (`StillCapture`) in `NV12`, and one `Raw` stream in `SGRBG10`.
- Sizes are those listed in the HAL sensor configuration.
- A HAL camera is registered for each HAL sensor configuration whose sensor is
  present and that offers an NV12 or SGRBG10 configuration, with at most one
  HAL camera per sensor.

The media controller topology of a HAL camera (the `MediaCtlConfig` of its
sensor configuration file) is generated from the media graph, from the path
that the `MediaPathAllocator` selected for its sensor:

- The sensor is the first raw source free of other HAL cameras whose entity is
  named after the sensor model (`ar0234` for `ar0234-a`, `ar0234_acpi-1`...),
  through the CSI-2 receiver of the port given in `availableSensors` (e.g. `0`
  in `ar0234-a-0`) if any. Configurations with a port get their sensor before
  those without.
- The sensor format and the controls of the `MediaCtlConfig` of the sensor
  file are kept if the sensor supports the format; otherwise, and for sensor
  files without `MediaCtlConfig`, the sensor runs at its largest Bayer format.
- The capture node, links and formats are those of the allocated path. The
  routes are set by the allocator, with those of the other cameras that share
  the media pipeline.

The generated topology is logged in the `IPU7Topology` category at the `INFO`
level.

Supported controls follow the upstream libcamera semantics (AE, AWB, AF,
FrameDurationLimits, ScalerCrop, ...); the `ipu7` vendor controls add
EdgeMode, Tonemap and JPEG application segment controls.

## Other cameras

The cameras of the other sources behave as with the `multistream` pipeline
handler:

- One stream. YUV and RGB sources are captured in their formats and frame
  sizes; raw sources are debayered by the software ISP (GPU or CPU, see
  `LIBCAMERA_SOFTISP_MODE`), with its AE and AWB.
- When a camera is configured, the links, routes and formats of its path are
  set, and the paths of the other cameras that share its media pipeline are
  prepared: once one stream of a GMSL deserializer runs, the kernel refuses
  link, routing and format changes on its entities.

## Camera IDs

Cameras are named after the firmware node of their source, for instance
`\_SB_.PC00.DES0.CH00.SER0.CAM0`. Sources of one device, such as the depth and
colour sensors of a RealSense D4xx module, get the second word of their entity
name appended: `\_SB_.PC00.DES1.CH00.SER0.CAM0/depth`. Each camera reports its
capture node as system device, for the V4L2 compatibility layer.

## Ignored sources

Sources that must not be used are left out with `ignored_sources`, or
`LIBCAMERA_IPU7_IGNORED_SOURCES` (comma separated), matched by the leading
words of their entity names. No routes or links are set for them. For
instance, on a RealSense D457 the IMU stream, which wedges the module when
streamed with the image streams, and the IR stream:

```yaml
version: 1
configuration:
  pipelines:
    ipu7:
      ignored_sources:
        - D4XX ir
        - D4XX imu
```

## Source layout

| Path                         | Contents                                              |
| ---------------------------- | ----------------------------------------------------- |
| `ipu7.cpp`                   | Pipeline handler, HAL camera data and configuration   |
| `*StateMachine.*`, `Camera3AMetadata.*`, `ParameterConverter.*` | 3A state machines and control/metadata conversion |
| `Frames.*`, `ZslCapture.*`   | Request and buffer tracking, ZSL                      |
| `PrivacyControl.*`, `HwPrivacyControl.*`, `MakerNoteBuilder.*` | Privacy mode, maker note |
| `MediaCtlConfGenerator.cpp`  | MediaCtlConfig of the HAL cameras, from the allocated paths |
| `hal/`                       | libcamera variants of HAL files (take precedence over the submodule) |
| `ipa/`                       | IPA client: CcaClient (IntelCca over IPC), IPA client threads, shared memory |
| `ipu7-camera-hal/`           | Submodule: Intel IPU7 camera HAL, used unmodified     |
| `../multistream/multistream_camera.*` | Direct capture and software ISP cameras    |
| `../../media_path_allocator.cpp` | Sources of the media graph and their paths     |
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
the IPAs. The `softisp` IPA is needed for raw sensors without a HAL
configuration; `multistream` and `simple` take the devices without HAL
cameras.

```sh
git submodule update --init src/libcamera/pipeline/ipu7/ipu7-camera-hal

meson setup build \
    -Dpipelines=ipu7,multistream,simple \
    -Dipas=ipu7,softisp \
    -Dipu7-version=ipu75xa \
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

- `libcamera.so` with the pipeline handlers and the HAL core linked in.
- `ipa_ipu7.so`, the 3A IPA module, linked to the imaging libraries.
- `ipa_softisp.so`, the software ISP IPA module.
- `ipa_ipu7_igpu.so` only with `-Dipu7-igpu=true`.

## Usage

The PSYS device node (`/dev/ipu7-psys0`) is usually only accessible to root,
so run applications that use HAL cameras with sufficient privileges.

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
gst-launch-1.0 libcamerasrc camera-name='<camera ID listed by cam -l>' ! \
    video/x-raw,format=NV12,width=1280,height=960 ! videoconvert ! autovideosink
```

When cameras share a deserializer, configure them all before starting any of
them to use formats other than the current ones: once one streams, the kernel
refuses format changes on the paths of the others. `cam` configures and starts
its cameras one after the other, so with several cameras it only works when
the formats of the cameras started later don't change the shared pads.

Logging:

| Variable               | Effect                                                    |
| ---------------------- | --------------------------------------------------------- |
| `LIBCAMERA_LOG_LEVELS` | libcamera categories, e.g. `IPU7:DEBUG,IPAIPU:DEBUG`; `IPU7Topology`, `MediaPath` and `MultiStream` for the topology, paths and other cameras |
| `cameraDebug`          | HAL log level bitmask (`CamHAL[...]` lines)                |
| `logSink=terminal`     | Send HAL logs to the terminal                             |
| `CAMERA_CFG_PATH`      | HAL configuration directory, with a trailing `/` (default `<sysconfdir>/camera/<ver>/`) |
