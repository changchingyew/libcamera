# IPU7 pipeline handler design

This document describes the architecture and software design of the `ipu7`
pipeline handler and IPA. See [README.md](README.md) for the overview, build
and usage.

## Architecture

The pipeline handler is a thin libcamera front end on top of the Intel IPU7
camera HAL. The HAL owns the hardware pipeline: sensor and lens control,
capture through the ISYS (V4L2), processing through the PSYS, and the 3A
control loop. The pipeline handler translates between the libcamera API
(configurations, requests, controls, metadata, buffers) and the HAL API
(`stream_config_t`, `camera_buffer_t`, `Parameters`).

The Intel 3A algorithms (CCA) are proprietary libraries. They run in the
`ipa_ipu7` IPA module, which libcamera may isolate in a separate process. The
HAL reaches them through `IntelCca`, which the pipeline handler implements as
an IPC client.

```mermaid
flowchart TB
    app["Application<br/>(cam, libcamerasrc, Python, ...)"]

    subgraph lc["libcamera.so"]
        core["libcamera core<br/>CameraManager, Camera, Request"]
        ph["PipelineHandlerIPU7<br/>IPU7CameraData"]
        conv["Control and metadata conversion<br/>ParameterConverter, Camera3AMetadata,<br/>AE/AWB/AF state machines"]
        subgraph hal["ipu7-hal-core (static library)"]
            pd["PlatformData<br/>HAL configuration"]
            aiq["AiqUnit<br/>3A control loop"]
            cap["CaptureUnit<br/>ISYS"]
            pu["ProcessingUnit<br/>PSYS pipeline"]
            sensor["SensorHwCtrl, LensHw"]
        end
        overlay["libcamera variants<br/>Thread, MediaControl"]
        ccac["CcaClient (IntelCca)<br/>IPAClient"]
    end

    subgraph ipa["ipa_ipu7.so (IPA, possibly isolated)"]
        srv["IPAIPU, IPAServer"]
        worker["CcaWorker"]
        cca["libia_cca<br/>Intel CCA 3A"]
    end

    subgraph kernel["Linux kernel"]
        isys["intel-ipu7 ISYS<br/>media controller, V4L2"]
        psys["intel-ipu7 PSYS<br/>/dev/ipu7-psys0"]
        subdev["Sensor and lens<br/>V4L2 subdevices"]
    end

    app --> core --> ph
    ph <--> conv
    ph --> hal
    hal --> overlay
    aiq --> ccac
    pu --> ccac
    ccac <-->|"IPC (mojom)<br/>+ shared memory"| srv
    srv --> worker --> cca
    cap --> isys
    pu --> psys
    sensor --> subdev
    overlay --> isys
```

### Main components

| Component | Location | Role |
| --- | --- | --- |
| `PipelineHandlerIPU7` | `ipu7.cpp` | Matches the ISYS media device (`intel-ipu7`, or `intel-ipu6` with an `ipu7*` model), initialises the HAL, connects to the IPA, registers cameras, implements the libcamera pipeline handler API |
| `SensorEnumerator` | `SensorEnumerator.cpp` | Finds the sources of the media graph, classifies them as Bayer, YUV or RGB, and selects a path to a capture node for each (see [Source enumeration](#source-enumeration)) |
| `IPU7CameraData` | `ipu7.cpp` | Per-camera state of HAL cameras: HAL objects, streams, request queue, active controls, result handling |
| `NativeCameraData` | `NativeCamera.cpp` | Cameras with a YUV or RGB source, captured by the ISYS directly without the HAL (see [Native cameras](#native-cameras)) |
| `IPU7CameraConfiguration` | `ipu7.cpp` | Validates stream configurations against the HAL static metadata and keeps the stream roles |
| `ParameterConverter`, `Camera3AMetadata`, `AE/AWB/AFStateMachine` | `*.cpp` | Convert libcamera controls to HAL parameters, and HAL results to libcamera metadata and 3A states |
| `IPUFrames` | `Frames.cpp` | Tracks requests in flight and maps libcamera `FrameBuffer`s to HAL buffers |
| HAL core | `ipu7-camera-hal/src`, `modules` | PlatformData, CaptureUnit, ProcessingUnit, AiqUnit, sensor/lens control, scheduler |
| libcamera variants | `hal/`, `ipu7-camera-hal/libcamera/src` | `Thread` on `libcamera::Thread`, `MediaControl` on the libcamera `MediaDevice`, `IntelCcaWorker.h` |
| IPA client | `ipa/` | `CcaClient` (the HAL `IntelCca`), `IPAClient`, `IPAClientWorker`, `IPAMemory`, `IGPUIPAClient` |
| IPA modules | `src/ipa/ipu7` | `ipa_ipu7` (CCA server), `ipa_ipu7_igpu` (optional, not used yet) |

## Build composition

The HAL is used from the `ipu7-camera-hal` submodule without modification.
It is compiled with meson into the `ipu7-hal-core` static library, which is
linked whole into `libcamera.so`. The HAL's own build system is not used.

Where libcamera needs a different implementation of a HAL file, the libcamera
variant takes precedence through the include path order, so that the HAL
sources pick it up by name:

```mermaid
flowchart LR
    subgraph inc["Include search order"]
        direction TB
        i1["1. hal/<br/>IntelCcaWorker.h"]
        i2["2. hal/v4l2/<br/>MediaControl.h"]
        i3["3. ipu7-camera-hal/libcamera/src/<br/>iutils/Thread.h"]
        i4["4. ipa/, ipa/client/<br/>CcaClient.h, IPCCca.h"]
        i5["5. ipu7-camera-hal/include, src/*, modules/*<br/>HAL headers"]
        i1 --> i2 --> i3 --> i4 --> i5
    end

    halsrc["HAL sources<br/>#include #quot;IntelCcaWorker.h#quot;<br/>#include #quot;MediaControl.h#quot;<br/>#include #quot;iutils/Thread.h#quot;"]
    halsrc --> inc
```

| HAL file | Replaced by | Reason |
| --- | --- | --- |
| `src/iutils/Thread.{h,cpp}` | `libcamera/src/iutils/Thread.h` (HAL libcamera overlay) | HAL threads must be `libcamera::Thread`s; libcamera treats foreign threads as its main thread |
| `src/v4l2/MediaControl.{h,cpp}` | `hal/v4l2/MediaControl.{h,cpp}` | Uses the `MediaDevice` acquired by the pipeline handler instead of opening the media device itself; applies routes like the HAL (see [Routing](#routing)) |
| `src/3a/IntelCca.cpp`, `IntelCcaWorker.h` | `hal/IntelCcaWorker.h` → `ipa/client/CcaClient.{h,cpp}` | 3A runs in the IPA (`IPA_SANDBOXING`); libcamera does not load the CCA libraries |
| `src/platformdata/CameraParserInvoker.cpp` | `hal/platformdata/CameraParserInvoker.cpp` | Generates the `MediaCtlConfig` of sensor files that have none (see [Topology generation](#topology-generation)) |

The source list in `meson.build` follows the HAL's libcamera CMake core
(`cmake/LibcameraCore.cmake`), excluding the replaced files and adding the
static graph descriptors of the selected IPU version from
`modules/ipu_desc/<ver>`. The `ipu7-version` option sets the IPU defines
(`IPU_SYSVER_<ver>`, `GRC_<VER>`), the configuration directory
(`CAMERA_DEFAULT_CFG_PATH`) and the imaging libraries.

`MediaControl.cpp` and `MediaCtlConfGenerator.cpp` are compiled in the
libcamera target rather than in the HAL library, because they need the
libcamera kernel headers (`linux/media.h`),
while the HAL library uses the HAL's own copies of the kernel headers. The
HAL library is built without `werror`, as it is third-party code.

```mermaid
flowchart LR
    sub["ipu7-camera-hal<br/>(submodule)"] --> core["ipu7-hal-core.a"]
    ovl["hal/ overrides"] --> core
    core -->|link_whole| lcso["libcamera.so"]
    ph["ipu7.cpp, ipa/client,<br/>hal/v4l2/MediaControl.cpp,<br/>MediaCtlConfGenerator.cpp"] --> lcso
    log["libia_log-#lt;ver#gt;"] --> lcso
    ipasrc["src/ipa/ipu7"] --> ipaso["ipa_ipu7.so"]
    ccalib["libia_cca-#lt;ver#gt;<br/>ia_imaging-#lt;ver#gt;"] --> ipaso
    mojom["ipu7.mojom"] --> lcso
    mojom --> ipaso
```

## Initialisation and camera registration

```mermaid
sequenceDiagram
    participant CM as CameraManager
    participant PH as PipelineHandlerIPU7
    participant MC as MediaControl
    participant PD as PlatformData
    participant IC as IPAClient
    participant IPA as ipa_ipu7

    CM->>PH: match(enumerator)
    PH->>PH: acquireIsys()
    PH->>MC: createInstance(isysDev)
    PH->>PH: SensorEnumerator::enumerate(isysDev)
    PH->>MC: setSensorEnumerator()
    PH->>PD: init()
    Note over PD: Parse libcamhal_configs.json<br/>and sensor profiles from<br/>CAMERA_DEFAULT_CFG_PATH
    PH->>IC: createInstance()
    IC->>IPA: createIPA("ipu7"), init(bufferId)
    IPA-->>IC: validation key in shared memory
    IC-->>PH: isIPAFine()
    PH->>PH: registerCameras()
    loop each HAL camera
        PH->>PD: sensor subdevice present?
        PH->>PD: NV12 or SGRBG10 configuration?
        PH->>CM: registerCamera("cameraN")
        PH->>PH: claim the source of the sensor
    end
    PH->>PH: SensorEnumerator::selectPaths()
    loop each unclaimed YUV/RGB source
        PH->>CM: registerCamera(firmware node path)
    end
```

The HAL configuration may describe more cameras than are connected (for
example generic ACPI profiles). Only cameras with a sensor subdevice and a
supported stream configuration are registered. The sources that no HAL camera
claims are registered as native cameras when they output YUV or RGB and
native cameras are enabled.

The iGPU IPA is connected only when the HAL configuration asks for it and the
`ipu7-igpu` option is enabled.

### Source enumeration

`SensorEnumerator::enumerate()` runs in `match()`, before the HAL parses its
configuration. It walks the media graph upstream from every capture video
node with the `MediaGraphWalker`, in both modes:

- The topology walk, through all links, gives the candidate paths of each
  origin of the walks (an entity without sink pads: a sensor, a bridge...),
  recorded as a source with its source pad.
- The active walk, through enabled links and active routes, gives the paths
  that the current state already feeds.

Each source is classified by the bus formats of its source pad: YUV, then
RGB, then Bayer, so that a source that can output processed images is used
as such. A source without a tuning file is thus expected to be YUV or RGB.

`selectPaths()` gives each source one path, with a capture node that no
other source uses:

1. Sources claimed by a camera keep their path.
2. A path of the active walk, if one ends at the source and none of its
   capture node and pad streams is used. It needs no routing change, which
   would reset the stream state of subdevices that other cameras share.
3. Otherwise the first topology path through a free capture node. On the
   routed hops of stream-aware subdevices, it takes the source stream of an
   active route of the same sink stream if free, or else the lowest stream
   that is free on the source pad. The streams of the sources that a GMSL
   deserializer multiplexes on its source pad thus get distinct stream IDs,
   which the deserializer driver maps to CSI-2 virtual channels.

Paths are selected once at enumeration, and again after the HAL cameras
register and claim the sources of their sensors, so that the other sources
get paths around theirs. `routes(entity)` returns the routes of all the
selected paths through a subdevice, as a routing table replaces the whole
previous one.

### Topology generation

The HAL describes the media controller topology of each camera in the
`MediaCtlConfig` section of its sensor file, parsed into
`CameraInfo::mMediaCtlConfs`. The HAL uses it to set up the links and formats
when a stream starts (`MediaControl::mediaCtlSetup()`), to find the capture,
receiver and sensor nodes (`PlatformData::getDevNameByType()`), and to select
a configuration per stream (`PlatformData::selectMcConf()`).

The libcamera variant of `CameraParserInvoker` calls
`generateMediaCtlConfs()` after parsing each sensor file, for every camera
from that file without a `MediaCtlConfig`. `PlatformData` keeps its parsed
configuration private, so the parser, which fills it, is the only place where
the HAL can be extended without modifying the submodule.

```mermaid
flowchart TD
    parse["CameraSensorsParser::run()<br/>sensor file without MediaCtlConfig"] --> gen["generateMediaCtlConfs()"]
    gen --> find["SensorEnumerator::findForSensorName()<br/>unreserved source through the CSI-2 receiver of the port"]
    find --> path["selected path of the source,<br/>reserved for the HAL camera"]
    path --> fmt["largest Bayer format of the sensor"]
    fmt --> conf["MediaCtlConf per mcId:<br/>links, formats, routes, video nodes"]
```

The sensor entity is matched like the HAL does: the sensor name up to the
first `-`, followed by the I2C address (`ov13b10-wf` matches
`ov13b10 1-0010`). The path is the one the enumerator selected for the source
(see [Source enumeration](#source-enumeration)), and the source is reserved so
that another camera of the HAL configuration doesn't take it. For each
subdevice that supports streams, the routes of all the selected paths through
it are recorded, so that the routing table set when the camera starts doesn't
drop the routes of other cameras.

### Routing

`MediaControl::mediaCtlSetup()` applies the `route` entries of the
`MediaCtlConf` (from the sensor file or generated) before the formats, as
setting the routing resets the formats of a subdevice. It sets the routing
table of each subdevice with one `VIDIOC_SUBDEV_S_ROUTING` holding all of the
routes listed for it, which replace the previous table. As in the HAL
`MediaControl`:

- The routing is not set when the current table already holds exactly the
  same routes, because `S_ROUTING` resets the stream state of the subdevice,
  which another camera sharing it (for instance on the same CSI-2 receiver)
  may be using.
- Routes are left active when the camera stops (`mediaCtlClear()`).

A configuration for several cameras sharing a subdevice must therefore list
the routes of all of them for that subdevice, as the HAL sensor files do with
`sensorCommonConfig`.

### Native cameras

Sources that output YUV or RGB, such as GMSL camera modules with an on-board
ISP or HDMI to CSI-2 bridges, need neither the PSYS nor 3A, and have no HAL
sensor configuration or tuning. When no HAL camera claims them, they are
registered as native cameras (`NativeCameraData`), which bypass the HAL and
capture the source formats with the ISYS capture node of their path:

- Formats: the bus formats of the source pad that map to a memory format the
  capture node supports (`UYVY8` → `UYVY`, `RGB888_1X24` → `RGB888`...), with
  the source frame sizes. There is no conversion or scaling.
- One stream, with the source format and size.
- Camera ID: the firmware node path of the source (`\_SB_.PC00.DES2.CH00...`),
  or its entity name. Model: the entity name without the I2C address.
- Metadata: `SensorTimestamp`.

Native cameras are disabled by default, as they change the set of cameras that
applications see. Enable them with the `pipelines.ipu7.native_cameras`
configuration option or `LIBCAMERA_IPU7_NATIVE_CAMERAS=1`. Bayer sources
without a HAL camera are not registered: they need a HAL sensor configuration
with tuning.

`configure()` sets up the path:

```mermaid
flowchart TD
    links["setupLinks()<br/>links of this path (exclusive),<br/>and of the other native paths if free"] --> routing["setupRouting()<br/>routes of all the selected paths<br/>on each stream-aware subdevice"]
    routing --> fmts["setupFormats()<br/>source to capture node"]
    fmts --> others["prepareOtherSources()<br/>restore the formats that the routing reset,<br/>set the idle capture nodes of the other paths"]
```

Sources multiplexed on a link, as by a GMSL deserializer, belong to the same
kernel media pipeline once one of them streams. The kernel then refuses link,
routing and format changes on its entities (`EBUSY`), and validates all of its
enabled links, up to the capture nodes of the other sources, when a stream
starts (`EPIPE` on a format mismatch). The first camera configured therefore
prepares the paths of the other native cameras: it enables their links,
installs their routes, restores the formats of their streams that its routing
change reset, and sets the formats of their idle capture nodes to match their
receiver streams.

The enumerator counts the streams that flow through each entity. Routing is
not changed on an entity that streams: some drivers accept it, which breaks the
running stream. A camera whose own route is missing on such an entity fails
to configure.

## Camera lifecycle

```mermaid
stateDiagram-v2
    [*] --> Available: registerCamera()
    Available --> Acquired: acquireDevice()
    Acquired --> Configured: configure()<br/>deviceConfigure(): media links,<br/>CaptureUnit, ProcessingUnit, 3A
    Configured --> Configured: configure()
    Configured --> Running: start()<br/>result thread, RequestThread,<br/>scheduler, listeners
    Running --> Streaming: first request queued<br/>startStream()
    Streaming --> Configured: stop()<br/>stopStream(), cancel<br/>uncompleted requests
    Running --> Configured: stop()
    Configured --> Available: releaseDevice()
    Acquired --> Available: releaseDevice()
```

The HAL device is configured in `configure()`; the stream is started after the
buffers of the first request are queued, as the HAL expects buffers before
streaming. On
`stop()` the pipeline handler stops the HAL, then cancels the requests that
the HAL did not complete and the requests not yet queued to it, oldest first,
so that every queued request is completed when `stopDevice()` returns.

## Request flow

```mermaid
sequenceDiagram
    participant App
    participant PH as PipelineHandlerIPU7<br/>(pipeline thread)
    participant CD as IPU7CameraData
    participant RT as HAL RequestThread
    participant AIQ as AiqUnit
    participant CU as CaptureUnit (ISYS)
    participant PU as ProcessingUnit (PSYS)
    participant RH as ResultHandler<br/>(result thread)

    App->>PH: queueRequest(request)
    PH->>CD: handleNewRequest()
    CD->>CD: merge controls into mActiveControls<br/>convert to HAL Parameters
    CD->>CD: IPUFrames: FrameBuffer → camera_buffer_t
    CD->>RT: qbuf(): CameraStream::qbuf(),<br/>RequestThread::processRequest()
    RT->>AIQ: run 3A (via CcaClient → IPA)
    RT->>CU: queue raw buffer
    CU-->>PU: raw frame + statistics
    PU->>PU: PSYS processing (PAC/AIC via IPA)
    PU-->>CD: EVENT_PSYS_REQUEST_BUF_READY
    CD->>RH: shutterReady(frame, timestamp)
    PU-->>CD: EVENT_REQUEST_METADATA_READY
    CD->>RH: metadataReady(frame, sequence)
    PU-->>CD: EVENT_FRAME_AVAILABLE
    CD->>RH: bufferReady(stream)
    RH->>RH: dqbuf, fill FrameMetadata<br/>convert HAL results to metadata
    RH-->>App: completeBuffer(), completeRequest()
```

HAL events arrive on HAL threads. `IPU7CameraData::handleEvent()` forwards them
to the `ResultHandler` object, which lives on a dedicated libcamera result
thread (queued invocation), so that HAL threads never call into the libcamera
core directly.

Buffers are imported by the HAL as one dma-buf per frame with the planes laid
out contiguously. `exportFrameBuffers()` allocates buffers in that layout with
the `DmaBufAllocator` (dma-heap or udmabuf).

## Controls and metadata

libcamera controls are sticky: a control keeps its value until the
application changes it. The HAL expects complete settings with every request.
The pipeline handler therefore keeps the active controls and merges every
request into them:

```mermaid
flowchart LR
    req["Request controls"] --> merge["updateActiveControls()<br/>merge, drop one-shot<br/>triggers (AfTrigger)"]
    start["start() controls<br/>+ default FrameDurationLimits"] --> merge
    merge --> active["mActiveControls"]
    active --> conv["ParameterConverter<br/>libcamera → icamera::Parameters"]
    auto["Last AE/AWB results<br/>(manual mode without values)"] --> conv
    conv --> hal["HAL request"]
    hal --> res["HAL results"]
    res --> sm["AE/AWB/AF state machines<br/>Camera3AMetadata"]
    sm --> md["Request metadata"]
    res --> auto
```

- When AE or AWB is switched to manual without explicit values, the last
  values computed by the algorithms are applied, so the image does not jump.
- `FrameDurationLimits` defaults to the control's default value at start, as
  the HAL AE otherwise uses its own 10–60 fps range.
- `AnalogueGain` is relative to the sensor base ISO.
- `ScalerCrop` is converted to and from the HAL zoom region; without a crop
  the full pixel array is reported.
- Enumerated controls are only reported when the HAL supports at least one
  value.

## IPA design

### Interface

The IPA interface is defined in `include/libcamera/ipa/ipu7.mojom`. It is a
generic command channel: the parameters and results of each CCA call are
exchanged through shared memory buffers, and `sendRequest()` only carries the
command and the buffer id.

```mermaid
classDiagram
    class IPAIPU7Interface {
        init(bufferId) int
        start() int
        stop()
        sendRequest(IPACmdInfo) async
        mapBuffers(IPABuffer[])
        unmapBuffers(uint32[])
    }
    class IPAIPU7EventInterface {
        requestReady(IPACmdInfo, ret)
    }
    class IPACmdInfo {
        int32 cameraId
        int32 tuningMode
        uint32 cmd
        uint32 bufferId
    }
    IPAIPU7Interface ..> IPACmdInfo
    IPAIPU7EventInterface ..> IPACmdInfo
```

Commands are grouped; each group is served by its own thread in the IPA, per
camera and tuning mode:

| Group | Commands |
| --- | --- |
| CCA | `INIT`, `SET_STATS`, `RUN_AEC`, `RUN_AIQ`, `GET_CMC`, `GET_MKN`, `GET_AIQD`, `UPDATE_TUNING`, `DEINIT` |
| PAC | `REINIT_AIC`, `CONFIG_AIC`, `REGISTER_AIC_BUFFER`, `GET_AIC_BUFFER`, `UPDATE_CONFIG_RES`, `RUN_AIC`, `DECODE_STATS` |

### Classes

```mermaid
classDiagram
    direction LR
    class IntelCca {
        <<HAL interface, CcaClient.cpp>>
        getInstance(cameraId, tuningMode)
        init()
        runAEC()
        runAIQ()
        runAIC()
        decodeStats()
    }
    class IAlgoClient {
        <<interface>>
        sendRequest(cameraId, tuningMode, cmd, bufferId)
    }
    class IPAClient {
        <<libcamera Thread, singleton>>
        runAec() / runAiq() / ...
        mapBuffers()
        isIPAFine()
    }
    class IPAClientWorker {
        sendRequest() waits for requestReady
    }
    class IPAMemory {
        allocateShmMem()
    }
    class IPAIPU {
        <<ipa_ipu7 module>>
    }
    class IPAServer
    class CcaWorker {
        cca::IntelCCA mCca
    }
    class IPAServerThread
    IntelCca --> IPAClient
    IntelCca --> IPAMemory
    IPAClient ..|> IAlgoClient
    IPAClient *-- IPAClientWorker : per cmd group
    IPAClientWorker --> IAlgoClient
    IPAClient ..> IPAIPU : IPC proxy
    IPAIPU *-- IPAServer
    IPAServer *-- CcaWorker : per camera, tuning mode
    CcaWorker *-- IPAServerThread : per cmd group
```

### CCA call over IPC

Shared memory buffers are allocated with `shm_open()` by `IPAMemory`, and
passed to the IPA once with `mapBuffers()`. A CCA call is synchronous for the
HAL thread that makes it:

```mermaid
sequenceDiagram
    participant HAL as HAL thread (AiqUnit)
    participant CC as CcaClient (IntelCca)
    participant W as IPAClientWorker
    participant IC as IPAClient thread
    participant IPA as ipa_ipu7 (IPAIPU, IPAServer)
    participant CW as CcaWorker thread
    participant CCA as libia_cca

    HAL->>CC: runAEC(frameId, params, &results)
    CC->>CC: write params to shared memory
    CC->>W: sendRequest(IPC_CCA_RUN_AEC, bufferId)
    W->>IC: sendRequest()
    IC->>IPA: sendRequest(IPACmdInfo) [async IPC]
    IPA->>CW: dispatch by cmd group
    CW->>CCA: runAEC(params)
    CCA-->>CW: results
    CW->>CW: write results to shared memory
    CW-->>IPA: returnRequestReady
    IPA-->>IC: requestReady(IPACmdInfo, ret)
    IC-->>W: signal completion
    W-->>CC: ret
    CC->>CC: read results from shared memory
    CC-->>HAL: results
```

`IPAClient::init()` validates the connection: the IPA reads a matching key from
a shared memory buffer and replaces it with a matched key, which proves that
the IPA can map the client's memory.

### iGPU IPA

`ipa_ipu7_igpu` (`igpu.cpp`, `IGPUIPAServer.cpp`, `ipu7_igpu.mojom`) loads the
Intel IC2 library and queries its version. It does not process frames yet. It
is built and connected only with `-Dipu7-igpu=true`.

## Threading

```mermaid
flowchart TB
    subgraph libcamera process
        pt["Pipeline handler thread<br/>(CameraManager)<br/>match, configure, queueRequest"]
        rt["HAL RequestThread<br/>(libcamera::Thread)<br/>per camera"]
        hal["HAL worker threads<br/>CaptureUnit poll, ProcessingUnit,<br/>scheduler, SOF<br/>(libcamera::Thread)"]
        res["Result thread<br/>ResultHandler, per camera"]
        ipc["IPAClient thread<br/>IPC calls"]
    end
    subgraph IPA process
        cca["CcaWorker threads<br/>per camera, tuning mode<br/>and cmd group"]
    end
    pt -->|qbuf| rt
    rt --> hal
    hal -->|HAL events, queued| res
    rt -->|CCA calls| ipc
    hal -->|PAC calls| ipc
    ipc <-->|IPC| cca
    res -->|completeRequest| pt
```

- All HAL threads are `libcamera::Thread`s through the `Thread.h` overlay, so
  libcamera objects, signals and timers work from them.
- `mActiveControls` is accessed only from the pipeline handler thread; the last
  AE/AWB results are written by the result thread under `mAutoResultsMutex`.
- `IPU7CameraData` releases the result handler before deleting the result
  thread, as the handler is bound to it.

## Limitations

- One IPU generation per build (`ipu7-version`).
- NV12 processed streams and SGRBG10 raw streams only.
- The HAL configuration files are not installed by libcamera.
- The HAL maps a large number of raw buffers for ZSL, which makes stream start
  slower on the ISYS.
- The iGPU IPA is a placeholder.
- Generated topologies use the largest Bayer format of the sensor for all
  streams.
- Native cameras have one stream, with the formats and sizes of the source.
  A native camera configured while another one that shares its media pipeline
  streams can only use the format already set on its path.
