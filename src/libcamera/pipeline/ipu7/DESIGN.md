# IPU7 pipeline handler design

This document describes the architecture and software design of the `ipu7`
pipeline handler and IPA. See [README.md](README.md) for the overview, build
and usage.

## Architecture

The pipeline handler drives two kinds of cameras on one ISYS media device:

- HAL cameras, for the raw sensors that the Intel IPU7 camera HAL has a
  configuration for. The pipeline handler is a thin libcamera front end on top
  of the HAL, which owns the hardware pipeline of these cameras: sensor and
  lens control, capture through the ISYS (V4L2), processing through the PSYS,
  and the 3A control loop. The pipeline handler translates between the
  libcamera API (configurations, requests, controls, metadata, buffers) and the
  HAL API (`stream_config_t`, `camera_buffer_t`, `Parameters`).
- Cameras of the `multistream` pipeline handler (`MultiStreamCameraData`) for
  the other sources: YUV and RGB sources captured directly, and raw sources
  processed by the software ISP.

Both kinds share one `MediaPathAllocator`, which owns the sources of the media
graph and their paths to the capture nodes. Sources multiplexed on a link, such
as the cameras of a GMSL deserializer, form one kernel media pipeline once one
of them streams, so their links, routes and formats must be set up together
whatever processes them.

The Intel 3A algorithms (CCA) are proprietary libraries. They run in the
`ipa_ipu7` IPA module, which libcamera may isolate in a separate process. The
HAL reaches them through `IntelCca`, which the pipeline handler implements as
an IPC client.

```mermaid
flowchart TB
    app["Application<br/>(cam, libcamerasrc, Python, ...)"]

    subgraph lc["libcamera.so"]
        core["libcamera core<br/>CameraManager, Camera, Request"]
        ph["PipelineHandlerIPU7"]
        alloc["MediaPathAllocator<br/>sources, paths, links,<br/>routes, formats"]
        halcam["IPU7CameraData<br/>HAL cameras"]
        mscam["MultiStreamCameraData<br/>direct capture and<br/>software ISP cameras"]
        swisp["SoftwareIsp"]
        conv["Control and metadata conversion<br/>ParameterConverter, Camera3AMetadata,<br/>AE/AWB/AF state machines"]
        subgraph hal["ipu7-hal-core (static library)"]
            pd["PlatformData<br/>HAL configuration"]
            aiq["AiqUnit<br/>3A control loop"]
            cap["CaptureUnit<br/>ISYS"]
            pu["ProcessingUnit<br/>PSYS pipeline"]
            sensor["SensorHwCtrl, LensHw"]
        end
        overlay["libcamera variants<br/>Thread, MediaControl,<br/>CameraParserInvoker"]
        ccac["CcaClient (IntelCca)<br/>IPAClient"]
    end

    subgraph ipa["ipa_ipu7.so (IPA, possibly isolated)"]
        srv["IPAIPU, IPAServer"]
        worker["CcaWorker"]
        cca["libia_cca<br/>Intel CCA 3A"]
    end
    softipa["ipa_softisp.so"]

    subgraph kernel["Linux kernel"]
        isys["intel-ipu7 ISYS<br/>media controller, V4L2"]
        psys["intel-ipu7 PSYS<br/>/dev/ipu7-psys0"]
        subdev["Sensors, serializers,<br/>deserializers"]
    end

    app --> core --> ph
    ph --> halcam
    ph --> mscam
    halcam <--> conv
    halcam --> hal
    hal --> overlay
    overlay --> alloc
    mscam --> alloc
    mscam --> swisp --> softipa
    alloc --> isys
    aiq --> ccac
    pu --> ccac
    ccac <-->|"IPC (mojom)<br/>+ shared memory"| srv
    srv --> worker --> cca
    cap --> isys
    pu --> psys
    sensor --> subdev
    mscam --> isys
```

### Main components

| Component | Location | Role |
| --- | --- | --- |
| `PipelineHandlerIPU7` | `ipu7.cpp` | Matches the ISYS media device (`intel-ipu7`, or `intel-ipu6` with an `ipu7*` model), initialises the HAL, connects to the IPA, registers the cameras, dispatches the libcamera pipeline handler API to the HAL or multistream cameras |
| `MediaPathAllocator` | `src/libcamera/media_path_allocator.cpp` | Finds the sources of the media graph, classifies them as raw, YUV or RGB, selects a path to a capture node for each, and sets up the links, routes and formats of the paths |
| `IPU7CameraData` | `ipu7.cpp` | Per-camera state of HAL cameras: HAL objects, streams, request queue, active controls, result handling |
| `IPU7CameraConfiguration` | `ipu7.cpp` | Validates stream configurations against the HAL static metadata and keeps the stream roles |
| `MultiStreamCameraData` | `../multistream/multistream_camera.cpp` | Cameras of the other sources: direct capture of YUV and RGB sources, software ISP for raw sources |
| `generateMediaCtlConfs()` | `MediaCtlConfGenerator.cpp` | Media controller configuration of the HAL cameras, from the allocated paths (see [Topology generation](#topology-generation)) |
| `ParameterConverter`, `Camera3AMetadata`, `AE/AWB/AFStateMachine` | `*.cpp` | Convert libcamera controls to HAL parameters, and HAL results to libcamera metadata and 3A states |
| `IPUFrames` | `Frames.cpp` | Tracks requests in flight and maps libcamera `FrameBuffer`s to HAL buffers |
| HAL core | `ipu7-camera-hal/src`, `modules` | PlatformData, CaptureUnit, ProcessingUnit, AiqUnit, sensor/lens control, scheduler |
| libcamera variants | `hal/`, `ipu7-camera-hal/libcamera/src` | `Thread` on `libcamera::Thread`, `MediaControl` on the libcamera `MediaDevice` and the allocator, `CameraParserInvoker`, `IntelCcaWorker.h` |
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
| `src/v4l2/MediaControl.{h,cpp}` | `hal/v4l2/MediaControl.{h,cpp}` | Uses the `MediaDevice` acquired by the pipeline handler instead of opening the media device itself; sets up the paths of the HAL cameras with the allocator (see [Paths of the HAL cameras](#paths-of-the-hal-cameras)) |
| `src/3a/IntelCca.cpp`, `IntelCcaWorker.h` | `hal/IntelCcaWorker.h` → `ipa/client/CcaClient.{h,cpp}` | 3A runs in the IPA (`IPA_SANDBOXING`); libcamera does not load the CCA libraries |
| `src/platformdata/CameraParserInvoker.cpp` | `hal/platformdata/CameraParserInvoker.cpp` | Generates the `MediaCtlConfig` of the cameras from the allocated paths (see [Topology generation](#topology-generation)) |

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
    participant AL as MediaPathAllocator
    participant MC as MediaControl
    participant PD as PlatformData
    participant IC as IPAClient
    participant IPA as ipa_ipu7

    CM->>PH: match(enumerator)
    PH->>PH: acquireIsys()
    PH->>AL: enumerate(isysDev, ignored_sources)
    Note over AL: sources, classification,<br/>a path for each source
    PH->>MC: createInstance(isysDev), setAllocator()
    PH->>PD: init()
    Note over PD: Parse libcamhal_configs.json<br/>and sensor files from<br/>CAMERA_DEFAULT_CFG_PATH,<br/>generate the topologies
    PH->>IC: createInstance()
    IC->>IPA: createIPA("ipu7"), init(bufferId)
    IPA-->>IC: validation key in shared memory
    IC-->>PH: isIPAFine()
    loop each HAL camera
        PH->>PD: sensor of the topology is a source with a path?
        PH->>PD: NV12 or SGRBG10 configuration?
        PH->>AL: claim the source
        PH->>CM: registerCamera(firmware node path)
    end
    alt no HAL camera
        PH-->>CM: false: release the HAL, leave the device
    else
        loop each unclaimed source
            PH->>CM: registerCamera(MultiStreamCameraData)
        end
    end
```

The HAL configuration may describe more cameras than are connected (generic
ACPI profiles, configurations of other ports). Only the cameras whose topology
was generated from a source, and that have a supported stream configuration,
are registered. The sources that no HAL camera claims are cameras of the
`multistream` pipeline handler (`MultiStreamCameraData::createCameras()`).

When no HAL camera is registered, the pipeline handler declines the device, and
its destruction releases the HAL and the IPA: the `multistream` or `simple`
pipeline handler then takes the device.

The iGPU IPA is connected only when the HAL configuration asks for it and the
`ipu7-igpu` option is enabled.

### Topology generation

The HAL describes the media controller topology of each camera in the
`MediaCtlConfig` section of its sensor file, parsed into
`CameraInfo::mMediaCtlConfs`. The HAL uses it to set up the links and formats
when a stream starts (`MediaControl::mediaCtlSetup()`), to find the capture,
receiver and sensor nodes (`PlatformData::getDevNameByType()`), and to select
a configuration per stream (`PlatformData::selectMcConf()`).

The capture node and the streams of a HAL camera must be those that the
`MediaPathAllocator` selected for its sensor, as the other cameras of the media
device use the other capture nodes and streams. The libcamera variant of
`CameraParserInvoker` therefore calls `generateMediaCtlConfs()` for every camera
of the HAL configuration once all sensor files are parsed. `PlatformData`
keeps its parsed configuration private, so the parser, which fills it, is the
only place where the HAL can be extended without modifying the submodule.

```mermaid
flowchart TD
    parse["CameraSensorsParser::run()<br/>each sensor file"] --> order["cameras tied to a CSI-2 port first"]
    order --> gen["generateMediaCtlConfs()"]
    gen --> find["free raw source of the sensor model,<br/>through the CSI-2 receiver of the port"]
    find --> path["allocated path of the source,<br/>reserved for the HAL camera"]
    path --> fmt["sensor format of the MediaCtlConfig if supported,<br/>else the largest Bayer format"]
    fmt --> conf["MediaCtlConf per mcId:<br/>links, formats, video nodes,<br/>controls of the sensor file"]
    find -->|none| drop["no MediaCtlConf:<br/>camera not registered"]
```

The sensor entity is matched like the HAL does: the sensor name up to the
first `-`, followed by the I2C address (`ar0234-a` matches `ar0234 1-0010`),
and the model of GMSL configurations (`ar0234_acpi-1` matches `ar0234`). The
source is reserved so that another camera of the HAL configuration doesn't
take it: configurations with a CSI-2 port (`ar0234-a-0`) are handled before
those without (`ar0234`), so that the latter only get the sensors left. The
generated configurations hold no routes, as the allocator sets them up.

### Paths of the HAL cameras

`MediaControl::mediaCtlSetup()` sets up the path of a HAL camera when its
stream starts, as the `configure()` of the multistream cameras does:

```mermaid
flowchart TD
    links["MediaPathAllocator::setupLinks(Shared)<br/>links of this path, and of the<br/>other claimed paths if free"] --> routing["MediaPathAllocator::setupRouting(Shared)<br/>routes of all the claimed paths<br/>through the same receiver"]
    routing --> fmts["HAL formats and links<br/>of the MediaCtlConf"]
    fmts --> others["MediaPathAllocator::prepareOtherPaths()<br/>restore the formats that the routing reset,<br/>set the idle capture nodes of the other paths"]
```

Sources multiplexed on a link, as by a GMSL deserializer, belong to the same
kernel media pipeline once one of them streams. The kernel then refuses link,
routing and format changes on its entities (`EBUSY`), and validates all of its
enabled links, up to the capture nodes of the other sources, when a stream
starts (`EPIPE` on a format mismatch). The first camera configured, HAL or not,
therefore prepares the paths of the other cameras.

The allocator counts the streams that flow through each entity: the pipeline
handler records the start and stop of the HAL cameras, and the multistream
cameras record theirs. Routing is not changed on an entity that streams: some
drivers accept it, which breaks the running streams. Routes are left active
when a HAL camera stops (`mediaCtlClear()`).

A `MediaCtlConf` whose sensor isn't a source claimed by a HAL camera, which
only happens without an allocator, is applied as by the HAL: its routing
tables, unless they are already set, then its formats and links.

### Other cameras

The sources that no HAL camera uses are `MultiStreamCameraData` cameras, which
behave as in the `multistream` pipeline handler: one stream, captured in the
source format for YUV and RGB sources, or debayered by the software ISP for raw
sources; the camera configures its own path with the allocator, and prepares
the paths of the other cameras. The pipeline handler forwards the pipeline
handler operations of these cameras to them.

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
- Generated topologies use the sensor format of the sensor file, or the
  largest Bayer format of the sensor, for all the streams of a configuration.
- Cameras of the other sources have one stream. A camera configured while
  another one that shares its media pipeline streams can only use the format
  already set on its path.
