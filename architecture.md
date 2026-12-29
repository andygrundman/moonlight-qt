# Streaming and VRR architecture

Source baseline: shared frame pacing on top of `e77ff437`, with fixed-refresh
refresh slots (`fix/fixed-refresh-slots`, 2026-11-30). Every Moonlight-owned
decoded frame enters the adaptive buffer through one controller. V-Sync and
the VRR setting decide how it meets the display. With V-Sync and the VRR
setting on a display with refresh headroom, the session presents for variable
refresh with the usual presenter selection, latch and
synchronization classification, borderless window, calibration identity and
startup reserve by default. Windows FSR Frame Smoothing has its own calibration
identity and can adjust scheduled deadlines (section 10.5). With V-Sync on
any other display, presentation is on fixed
refreshes and the controller plans whole refreshes (section 9.1). V-Sync off
presents at the buffered source deadline. The VRR setting also selects the
below-refresh maximum FPS preset. Ultra Low Latency requests a qualified native
presenter independently. The original latency HUD sections reflect the M6 changes on
top of `61cff94a`. The DXGI SPTP integration extends the Vulkan and D3D11
Composition comparison in `cba233b8` with common-c `8686ec1b`. Windows Vulkan
observation builds on the DXGI integration in `c09c1de2`. Metal SPTP extends
the presentation history in `aeeeff66`. MoltenVK extends the macOS negotiation
in `5fc0b94f`.
The original Valve Steam Link SLVideo decoder owns its own external presentation.
The opt-in Windows Composition gap refresh uses first-packet RTP timing and
verified independent-flip feedback as described in section 10.4.
The custom profile exposes the frame allowance, timing target, score history,
and interval tolerance. The earlier platform changes include the decode-buffer accounting
correction on 2026-10-30,
the buffer evidence corrections on 2026-11-04, the absorbable-loss solver,
release hold and blocked-evidence correction on 2026-11-09, and timestamped
D3D11 decode completion with the capped solver margin on 2026-11-13 (the D3D11
presenter part had not been run on Windows when this was written). The
production worker resolves VRR18 interval feedback with bounded per-frame
catch-up, a pacing score for buffer control, and a client timing score for
intervals with timely input. Smoothing and
recovery keep their shared movement limit even when
the input predictor is inactive. The
calibration key includes effective policy and presenter
capabilities; existing keys are not reused. Schema-6 capture and schema-2
replay configs support this current policy. Old compressed captures can still
be decoded, but older controller revisions require a fresh capture for replay.
The three former experimental environment switches are ignored with a warning.
Live smoothing is off, worker cadence-dependent, or native tolerance-bounded.
Exact replay can restore the retired Absorb mode and the earlier averaged
VRR18 control score from recorded parameters. Metronome state is absent
from the current capture and replay parameter contract. The follow-up
audit also removes metronome-specific frame dropping, its constant trace column,
the old absolute render ceiling, base-guard latch exit, and pre-schema queue
budget/disabled-budget alternatives. Current pacing budgets require a nonzero
divisor. The unused extra-frame session flag is also removed from traces,
replay and calibration identity; calibration keys use version 3.
Preparation, readiness, and scheduler sample windows keep a sorted view of
the same FIFO samples. Nearest-rank queries keep their existing values for
live playback and replay without copying or repartitioning each window.
The startup preparation predictor retains the later master safeguard: it uses
the bounded lead until eight samples exist and caps the learned prediction at
one source/display period. At the display ceiling, the current controller may
request replacement to shed standing phase; the worker reserves a proven-ready
successor first and preserves its observed decode boundary and wait.
On a latch-capable presenter, ceiling replacement policy 4 measures a sudden
delay from the frame’s intended smoothed slot. The longer-term replacement
check still includes smoothing when measuring persistent delay. Replay
joins a recorded reservation to that successor's lifecycle. These are software
contracts, not proof of optical display timing.
See [historical streaming notes](docs/streaming-history.md)
and [master VRR history](docs/master-vrr-history-20261029.md) for past revisions;
they are not evidence of current behavior.

## 1. Fundamental model

Moonlight is the client. The host captures and encodes video, sends compressed
frames, and receives input. The client receives and repairs packets, assembles
compressed frames, decodes them, renders the resulting image, and submits it for
display. Audio and input have their own queues and timing paths.

VRR changes the scheduling and presentation of decoded video. It cannot create
a missing host frame, reverse network loss, or remove the time already spent
capturing, encoding, transporting, and decoding. It can absorb some variability
by delaying frames to a more regular schedule. That costs latency, so the
implementation constrains both the frame queue and the learned delay.

```text
Host capture / encode                           [outside this client]
    |
    | UDP video: RTP timestamp + NV frame/packet identity + FEC
    v
VideoReceiveThreadProc -> RtpvAddPacket -> processRtpPayload
    | packet ordering, repair, access-unit assembly, recovery
    v
Bounded compressed-frame queue
    |
    v
FFDecoder thread: pull decode unit -> avcodec_send_packet
    |                            -> avcodec_receive_frame
    | AVFrame + retained identity/timing metadata + decode GPU boundary
    v
Pacer -> VrrPacingWorker: bounded decoded-frame queue
          -> establish the backend decode dependency; record any CPU wait
          -> controller computes source slot, target, render-start deadline
          -> discard stale work when a newer frame is available
          -> wait for render start
          -> prepare GPU rendering and establish completion/ownership state
          -> release only a source the presenter marks reusable
          -> wait for target and applicable submission floor
          -> recheck lifecycle -> verify deferred readiness -> presentAdaptive
          -> submission/native feedback -> future controller decisions
          -> retire deferred source ownership only at a safe backend boundary
          -> asynchronous trace writer

Audio UDP -> audio RTP queue -> Opus -> audio-device queue
SDL input events -> input queue / sender -> host
```

Keep these separate: intended source slot, scheduled CPU submission, GPU
readiness, actual native call, OS presentation feedback, and physical scanout.
They are related observations, not interchangeable timestamps.

The performance overlay can report the age of the same frame from host capture
to a platform presentation event in fixed-refresh and VRR sessions. The host
negotiates separate capture-start metadata and
the client maps the host monotonic clock into the presentation clock using
periodic four-timestamp probes. Capture timing is requested by default
when the host advertises v1 and uses encrypted ENet control.
`MOONLIGHT_CAPTURE_TIMING=0` opts a launch out of the presentation history.
The latency row names its endpoint. **Capture to OS display** uses a matched
platform event. Fresh events take priority over predictions, and the two
populations stay separate. DXGI and Gamescope estimates name their source.
**Capture to video layer (est.)** brackets a non-Metal image change.
**Capture to submit only** ends at the start of a successful native submission. The latter
excludes time in the call and the OS queue. Compare latency modes using the
same endpoint and statistic. None of these paths measures optical scanout,
input latency or the time the game took to produce a frame.

For the legacy clock, common-c requests up to four initial probes at intervals of at least 200 ms
and probes at intervals of at least 500 ms afterward. Only one encrypted
request is outstanding, with a one-second timeout. A two-second window limits
how long the client can use a reply. For the frame's capture timestamp, the
client uses the narrowest full interval from a single probe, allowing both
asymmetric transport and up to 500 ppm of relative drift. The interval assumes
continuous clocks and a capture timestamp from the same monotonic epoch.
The request and reply format is unchanged. Disjoint intervals at the same
client time invalidate history and leave timing unavailable until another
compatible reply arrives. Overlap does not rule out clock steps within the
bounds of the probes. No uncertainty reduction comes from intersecting probes.

The legacy HUD reports median and p95 for matched frames over five seconds. A
display source needs a sample in the last two seconds. The clock ± value includes clock conversion
allowances, rounded up to a tenth of a millisecond. It does not bound the error
of a scanout prediction. DXGI uses separate timing ranges described below.

FFmpeg associates capture metadata with the compressed packet's reference and
recovers it from the decoded frame with `AV_CODEC_FLAG_COPY_OPAQUE`. Without
that API, FFmpeg capture timing is unavailable. PyroWave pairs its synchronous
decode result with the metadata only when it queues an output. The presentation
history tracks successful native submissions by ID and drops duplicate host
captures, unmatched events, and retired clock or display epochs.

Linux Vulkan, Windows FFmpeg and macOS FFmpeg builds use `SptpPort` from server info.
Unless capture timing is disabled, a nonzero port enables SPTP and requests
every frame's capture timestamp (`frameTimingIntervalMs = 1`). This negotiation
precedes final renderer selection. After any startup fallback, the pacer enables
[PresentTracker](app/streaming/video/ffmpeg-renderers/pacer/presenttracker.h)
for Linux Vulkan, Windows D3D11 (Composition or DXGI), Windows Vulkan with
an initialized pixel-out observer, macOS Metal, or macOS MoltenVK with
`VK_GOOGLE_display_timing`. It accepts feedback only
from the selected presenter. The macOS sample layer remains outside SPTP.
This path works independently of the legacy capture header and clock.
Common-c converts the host's monotonic nanoseconds to client microseconds
using its SPTP offset and drift estimate. Frame timing packets arrive separately
on the control stream and can follow the video by about 150 ms.

The SPTP row reports an arithmetic mean and matched frame count over the
same two stats windows as the other video averages. The detailed session
log uses cumulative totals. A sample belongs to the window in which it was
resolved. Compare only like endpoints. The legacy median and p95 have a
different window and may cover different frames, so a difference between the
rows alone does not measure clock error.

Windows Composition uses qualified independent-flip present IDs. Legacy DXGI
reports a refresh reference and an image ID (section on DXGI statistics below).
Metal uses the drawable's presented handler. The sample layer uses image
observations or DisplayLink predictions. Desktop Wayland uses `wp_presentation` on the video
surface for Vulkan, EGL and SDL, with feedback requested before the swap.
Discarded commits, paint callbacks, resets and nested Gamescope output cannot
supply a display timestamp. In Gaming Mode the HUD can use a frame-matched
Vulkan WSI prediction where the driver and compositor support it. Missing
feedback never adds a latency-mode-specific offset.

Direct DRM, X11 VA-API, VDPAU, MMAL and DXVA2 record the start of an
accepted display call. On DXVA2 the timestamp belongs to the successful
retry. SDL and EGL also record the swap boundary on builds without Wayland.
These observations carry no display ID. They support fixed-refresh scenarios
and a submission endpoint. A failed call supplies no latency sample.

### Latency estimates without a presentation report

`CaptureLatency::modelMissingReports` runs only when stats are requested. It
uses successful submissions after the last usable report. It can start with
no reports or when submissions have continued for more than 250 ms beyond
the last report. A pause alone cannot trigger it. A mode change, gap longer
than 250 ms or known Wayland discard cuts off prediction history. The HUD
keeps measured and modeled samples separate. It suppresses modeled p95 and
does not feed forecasts to the scheduler, timing score or frame graph.

* **Recent model.** Use 8 to 32 recent frame matches within two seconds of
  the latest submission. Subtract the later of submission or accepted native
  target from each display time. Preserve early flips as negative residuals.
  Apply the median residual to each missing frame, flooring at submission.
  The brackets use the outer residuals after trimming 5% from each side and
  include capture clock uncertainty. These are empirical scenarios, with no
  guarantee that a new queue or a changed compositor path stays inside them.
  Prior reports already include queuing, so no extra FIFO term is added.
* **Refresh model.** With a synchronized fixed output and no usable history,
  start at the later of submission or accepted target. Add the fixed pacer's
  startup cutoff lead (2 ms, capped at half a period). Vary the unknown phase
  over one refresh and show the effect of zero or one extra compositor hold.
  For known FIFO paths, each endpoint must also follow its predecessor by at
  least one period. Mailbox images can replace each other. This interval
  illustrates queue assumptions rather than bounding an unknown OS delay.
  On macOS a usable display link prediction supplies phase. The scenarios
  then start at its target and extend to the following refresh.
* **Target model.** Without a known period or enough recent reports, use
  the current and next distinct increasing presentation targets from
  consecutive submissions. These can be accepted Vulkan or Composition
  targets or macOS display link predictions. A zero, elapsed, non-increasing
  or distant target invalidates that pair. Both endpoints must be within
  100 ms of the first submission and in the past at HUD sampling time.
  The next target can span multiple refreshes. This scenario cannot prove
  an image was shown or that the OS had a particular number of frames queued.
* Without usable history, a refresh model or a target pair, retain the explicit
  submission/handoff fallback. A refresh-rate ceiling alone cannot establish
  a cadence for VRR or tearing. No model proves that a frame was displayed.
  On hosts without a capture clock the same ranges replace only the final
  term of the estimated pipeline mean.

## 2. Source map and reading order

Paths are relative to the repository. The repeated `moonlight-common-c` directory
is intentional: the outer directory contains the qmake wrapper and the inner
directory contains the common library.

| Area | Source and entry points |
| --- | --- |
| User preferences | [streamingpreferences.cpp](app/settings/streamingpreferences.cpp): `reload()`, `save()`; [SettingsView.qml](app/gui/SettingsView.qml) |
| Session orchestration | [session.cpp](app/streaming/session.cpp): `snapshotPresentationSettings()`, `initialize()`, `drSubmitDecodeUnit()`, stream event loop |
| FPS recommendations | [vrrratepolicy.cpp](app/streaming/vrrratepolicy.cpp) |
| Protocol configuration | [Limelight.h](moonlight-common-c/moonlight-common-c/src/Limelight.h), [Connection.c](moonlight-common-c/moonlight-common-c/src/Connection.c), [SdpGenerator.c](moonlight-common-c/moonlight-common-c/src/SdpGenerator.c), [RtspConnection.c](moonlight-common-c/moonlight-common-c/src/RtspConnection.c) |
| Packet ingress | [VideoStream.c](moonlight-common-c/moonlight-common-c/src/VideoStream.c): `VideoReceiveThreadProc()`; [Video.h](moonlight-common-c/moonlight-common-c/src/Video.h) |
| Packet repair and assembly | [RtpVideoQueue.c](moonlight-common-c/moonlight-common-c/src/RtpVideoQueue.c): `RtpvAddPacket()`; [VideoDepacketizer.c](moonlight-common-c/moonlight-common-c/src/VideoDepacketizer.c): `processRtpPayload()`, `requestDecoderRefresh()` |
| Decoder | [ffmpeg.cpp](app/streaming/video/ffmpeg.cpp): `ffGetFormat()`, `submitDecodeUnit()`, decoder thread; [ffmpeg.h](app/streaming/video/ffmpeg.h) |
| Renderer abstraction | [renderer.h](app/streaming/video/ffmpeg-renderers/renderer.h): `IFFmpegRenderer` |
| Pacer mode selection | [pacer.cpp](app/streaming/video/ffmpeg-renderers/pacer/pacer.cpp) |
| Frame and presenter contracts | [vrrtypes.h](app/streaming/video/ffmpeg-renderers/pacer/vrr/vrrtypes.h), [ivrrframepresenter.h](app/streaming/video/ffmpeg-renderers/ivrrframepresenter.h) |
| VRR execution and tracing | [vrrpacingworker.cpp](app/streaming/video/ffmpeg-renderers/pacer/vrrpacingworker.cpp), [vrrpacingtrace.cpp](app/streaming/video/ffmpeg-renderers/pacer/vrrpacingtrace.cpp) |
| Deadline waiting | [vrrtargetwaiter.cpp](app/streaming/video/ffmpeg-renderers/pacer/vrr/vrrtargetwaiter.cpp) |
| Timing policy | [vrrtimingcontroller.cpp](app/streaming/video/ffmpeg-renderers/pacer/vrr/vrrtimingcontroller.cpp), [vrrtimingcontroller.h](app/streaming/video/ffmpeg-renderers/pacer/vrr/vrrtimingcontroller.h) |
| Active learning models | [prediction.h](app/streaming/video/ffmpeg-renderers/pacer/vrr/prediction.h), [reserve.h](app/streaming/video/ffmpeg-renderers/pacer/vrr/reserve.h), [smoothnessfeedback.h](app/streaming/video/ffmpeg-renderers/pacer/vrr/smoothnessfeedback.h) |
| Calibration persistence | [profile.cpp](app/streaming/video/ffmpeg-renderers/pacer/vrr/profile.cpp) |
| Windows native presentation | [d3d11va.cpp](app/streaming/video/ffmpeg-renderers/d3d11va.cpp), [d3d11composition.cpp](app/streaming/video/ffmpeg-renderers/d3d11composition.cpp) |
| macOS native presentation and display range | [vt_metal.mm](app/streaming/video/ffmpeg-renderers/vt_metal.mm), [macdisplaytiming.mm](app/streaming/video/ffmpeg-renderers/macdisplaytiming.mm) |
| PyroWave decode and framing | [pyrowavedecoder.cpp](app/streaming/video/pyrowave/pyrowavedecoder.cpp), [pyrowaveframing.cpp](app/streaming/video/pyrowave/pyrowaveframing.cpp) |
| macOS PyroWave shared output | [pyrowavemetal.mm](app/streaming/video/pyrowave/pyrowavemetal.mm) |
| macOS PyroWave calibration draw | [pyrowavemetalcalibrator.mm](app/streaming/video/pyrowave/pyrowavemetalcalibrator.mm) |
| Replay and its contract | [vrrreplay.cpp](tests/vrr/vrrreplay.cpp), [VRR test README](tests/vrr/README.md) |
| Statistics | [decoder.h](app/streaming/video/decoder.h): `VIDEO_STATS`; overlay formatting in `ffmpeg.cpp` |

For compute-decoded PyroWave 4:4:4, the decoder checks each component's three finest detail bands before dequantization. When the same components have no finest-level records on consecutive frames, the final inverse wavelet pass supplies their zero detail coefficients directly. A change in which components qualify selects ordinary reconstruction for the whole frame. This avoids alternating preparation times and preserves presentation cadence when chroma detail changes every frame.

For a timing change, start with the resolved session parameters, follow
`VrrPacingWorker` into `schedule()`, then follow the actual presenter call and
feedback back into the controller. Read replay only after understanding what
the live path records and which parts replay holds fixed.

## 3. Settings, negotiation, and mode selection

### 3.1 Preferences are not proof of an active mode

`StreamingPreferences` persists ordinary settings through `QSettings`.
V-Sync defaults on. Frame Pacing defaults on. The saved `smoothvrrframetiming`
value takes precedence over a legacy `framepacing` setting. With VRR, Frame
Pacing smooths source cadence; on fixed refresh it keeps one frame per refresh
(section 9.1). The adaptive buffer and its selected timing profile stay active
either way. `--allow-tearing` remains a command-line alias of `--no-vsync`.

Enabling the VRR preference replaces the maximum-refresh FPS preset with the
existing below-refresh recommendation, such as 116 FPS at 120 Hz or 138 FPS at
144 Hz. Selecting the maximum preset follows the launch display. Explicit FPS
values, per-game overrides and command-line FPS requests stay at the selected
rate. Older settings without a preset marker infer the maximum from the saved
rate and refresh preference. Automatic bitrate adjustment follows a changed
maximum preset. The native presenter and Ultra Low Latency qualify separately.
With V-Sync, the VRR setting also states that the display follows each
submission: `PresentationSettings::vrrDisplay` requires it, V-Sync and a stream
at or below the display refresh (and on macOS a variable-refresh screen). Such
a session is created borderless, as before; the saved window mode is untouched
and the window-mode setting shows it as locked.

GUI launches snapshot resolution, frame rate, bitrate, and HDR for the selected
host and game. Each unset field inherits its global preference. CLI launches
snapshot the preferences supplied by the command line. `m_StreamConfig.fps`
receives the resolved frame rate. For automatic PyroWave bitrate, the settings
screen estimates total bandwidth using the default LAN transport. Launch uses the
host's advertised critical FEC and packet-size estimate. A manual bitrate,
calibration result, or per-game bitrate override supplies the wire budget directly.

For SteamOS Gaming Mode Flatpak launches, Start and Resume
share an asynchronous performance-overlay check. The probe verifies Gamescope
focus on Moonlight's Xwayland window, the running MangoApp window and its X
client owner, and agreement between MangoApp's external-overlay role and the
current session config. MangoApp may be unmapped at level 0. The probe accepts
that state only when the role and config both indicate Off. Unavailable or
inconsistent data yields Unknown. A confirmed Off result shows a noninteractive
banner above the launch artwork in Gaming Mode. The launch UI waits up to
300 ms for the probe and shows a confirmed warning for the same 3.5 seconds
as other stream launch warnings. The Gaming Mode Video settings can disable
the warning and skip the probe on later launches. The setting requires readable
MangoApp telemetry supplied by the session. The Flatpak leaves the rotating
Gamescope stats symlink out of its filesystem grants because a stale link in
the shared app runtime directory can abort sandbox setup.

On SteamOS, optional BenQ GR10 recovery runs inside Moonlight before the
presentation snapshot and host launch. An asynchronous worker checks the selected
output, the Steam Deck and supported GR10 USB topology, the sole external DRM
connector and its VRR capability. The user opt-in asserts that the attached
display supports VRR, so a first launch can recover even if its current EDID
has already lost the VRR advertisement. The worker verifies the controller
firmware before sending a single reset,
then waits for the same dock and display to reappear and the connector capability
and any previous USB Ethernet route to return. It uses ordinary user USB and DRM
access, not debugfs or a separate service, and skips recovery if permissions or
identity checks fail. Cancellation stops pending work; it cannot undo a reset
already sent. Recovery results do not alter the normal presentation policy.

The session snapshots window mode, V-Sync, smoothing, timing profile
and Ultra Low Latency. `qualifyPresentation()` reads the window's display
refresh at launch and on decoder recreation. A stream at or below a known
refresh can use a native adaptive presenter. Window mode and the negotiated
stream FPS persist across display changes. Each decoder setup qualifies the
actual renderer and surface again.

On macOS the native screen timing query checks its maximum and variable interval
range. Native Metal requires Cocoa fullscreen. Its external-display Ultra Low
Latency path also checks the requested rate and drawable capabilities. On
Windows the D3D11 backend checks the adapter, output, flip chain and GPU fence.
On Linux Vulkan checks the surface's supported modes and, for scheduled
presentation, its timing and feedback capabilities.

The Pacer starts the same worker with either the qualified native presenter or
an adapter for the renderer's ordinary draw operation. Renderers restricted to
the main thread use a single interruptible SDL event handoff. A tearing-capable
presenter can submit a due frame at the buffered source deadline. A synchronized
presenter follows the display. Native feedback describes the presentation
boundary the backend can observe.

`tracevrrframes` defaults to false. The Settings checkbox enables diagnostic
frame tracing only, with export of the latest completed recording and a button
to open `Desktop/vrr-diagnostics`. The platform's Desktop location is resolved
through Qt, rather than hardcoding an English profile path. The session owns its
environment wrapper after acquiring the active-session semaphore, restoring it
only after decoder shutdown
and logger drain. Existing external trace launchers take precedence. Recording is
fixed for the stream, including decoder recreation; full UI/file/lifecycle
contracts are in [diagnostics](docs/vrr-diagnostics.md).

### 3.2 Host frame-limiter discovery

Vibeshine advertises optional `/serverinfo` fields `FrameLimiterSupported`,
`FrameLimiterEnabled`, `VirtualDisplayFrameLimiterEnabled` (integer booleans),
and
`FrameLimiterFpsLimitMilliHz` (zero follows stream FPS). The protocol is
brand-independent and can also be implemented by Vibepollo. Missing flags
mean no advertised integration; capabilities are ephemeral and refreshed on
host polling, including clearing them after downgrading a host.

`FrameLimiterEnabled` reports limiting for the configured host display path:
either the manual limiter is enabled with an applicable provider, or virtual
display mode is selected and automatic virtual-display limiting is enabled.
Windows does not require the manual checkbox for the automatic path. Linux
also requires a selected Linux limiter provider. The separate virtual-display
flag reports automatic policy availability, not activation on physical outputs.
These are configuration reports, not per-game proof of provider availability,
successful application, or app/client display overrides.

The game list no longer displays a frame-limiter warning. Capability discovery
remains available internally. Settings describe full-refresh streaming without requiring a host limiter.

### 3.3 What the host is told

Session setup fills `STREAM_CONFIGURATION` with FPS, dimensions, bitrate,
colorspace/range, encryption, codec capabilities, and other connection choices.
`clientRefreshRateX100` is a refresh hint in Hz times 100; SDP emits it as
`x-nv-video[0].clientRefreshRateX100`. RTSP negotiation determines the actual
codec/profile using host SDP and server codec flags, with AV1/HEVC/H.264 paths.
Renderer setup receives that negotiated format before video streaming starts.
For Amaterasu, the launch-scoped DESCRIBE must offer a compatible PyroWave
bitstream even when the host advertises PyroWave in `/serverinfo`. A missing
or incompatible offer leaves the standard codec negotiation available.

Packet size is aligned down to a 16-byte multiple for FEC. Connection setup
also applies route-dependent packet-size limits. These are transport decisions,
not VRR scheduling parameters.

When VRR presentation qualifies for the session
(`m_PresentationSettings.hostAdaptiveHint`, probed on the selected decoder before launch), `NvHTTP::startApp`
adds `clientVrrRequested=1` to the launch/resume query. Hosts that do not know
it ignore it. Vibeshine uses it for a low-latency WGC buffer and, in its
Automatic virtual-display capture mode (`vibe-test` 09b09ae8), holds the
virtual display at 1000 Hz. WGC stamps frames at DWM composition, which lands
on the virtual display's refresh grid; a 4x display at 116 FPS put every RTP
timestamp on a 2.156 ms grid (capture 20260922-195738 deep trace), while 1000 Hz
bounds that to 1 ms. Vibeshine also refines stamps from the game's DXGI Present
events at send time. This is host behavior the client only requests.

The client source proves which values it sends and how it interprets the
response. It does not prove how a particular Sunshine/GFE version captures,
timestamps, paces, or encodes in response. A refresh hint is not host/client
clock synchronization.

## 4. Packet ingress, frame assembly, and recovery

The video receive thread reads UDP into staging buffers, optionally decrypts
AES-GCM payloads, converts network-order RTP fields, and transfers packets to
`RtpvAddPacket()`. Video packets contain RTP sequence/timestamp identity plus
an NV header with stream packet index, frame index, SOF/EOF/picture-data flags,
and FEC metadata. RTP timestamps are in a 90 kHz domain.

The socket receive buffer accommodates roughly 2048 packets to absorb bursts.
Connection watchdogs detect prolonged absence of traffic or successful frames.
The receive path is not a frame scheduler: it should advance valid compressed
data without intentional presentation waiting.

`RtpVideoQueue` groups by frame and FEC block, tracks ordering and missing data,
and uses Reed-Solomon parity to recover losses when possible. Completed data
packets are delivered in order to the depacketizer. Unrecoverable gaps advance
recovery and notify the host. FEC status and frame-loss control messages should
not be described as individual RTP packet retransmission.

One frame's first receive time is reused for its packets. That gives a stable
assembly-duration boundary without taking a clock sample for every packet.
`processRtpPayload()` validates stream continuity, strips headers, identifies
frame boundaries/types, and assembles codec access units. H.264/HEVC Annex-B
NAL units become a linked buffer chain; IDR setup includes codec parameter sets.
AV1 follows its appropriate picture-data assembly path.

The resulting `DECODE_UNIT` owns the compressed buffer chain and carries
frame identity and timing metadata. Non-direct operation uses a bounded queue
of 15 decode units. Queue overflow flushes queued compressed frames and requests
IDR recovery, rather than allowing latency to grow without bound. Direct-submit
renderers can instead submit on the receive/depacketizer path, but the production
FFmpeg decoder advertises pull-renderer capability and owns its decoder thread.

Loss recovery respects codec dependencies. Dropping an arbitrary compressed
reference frame is different from discarding an already-decoded presentation
frame. Invalid packet continuity can drop the current frame and trigger IDR or
reference-frame invalidation recovery depending on capabilities. Repeated drops
eventually force IDR recovery; the inspected code has a 120-consecutive-drop
threshold. `requestDecoderRefresh()` flushes pending units and defers assembly
state reset to a suitable boundary. Completion releases the compressed buffers;
successful IDR completion establishes valid reference state.

## 5. Clock domains and latency boundaries

| Value | Domain / units | Meaning and limitation |
| --- | --- | --- |
| RTP timestamp | Host-origin 90 kHz counter | Source timing identity; wraps and must be unwrapped. Not a client wall-clock timestamp. |
| `presentationTimeUs` | Relative source presentation time, microseconds | Normally derived from RTP. Missing Sunshine PTS can use elapsed local receive time as fallback. |
| `receiveTimeUs` | Client monotonic microseconds | First packet arrival for the frame. Not host capture time. |
| `enqueueTimeUs` / reassembled time | Client monotonic microseconds | Complete compressed frame assembled/queued. |
| `decodeSubmitUs` | Client monotonic microseconds | Sampled immediately before FFmpeg packet submission. |
| `decoderOutputUs` | Client monotonic microseconds | Immutable timestamp captured immediately when FFmpeg returns the decoded frame; client-processing reporting origin. |
| `decodeCompleteUs` | Client monotonic microseconds | Post-output readiness observation; anchors production RTP-to-client mapping so hardware decode duration is absorbed in the sender offset. Linux samples it after `vaSyncSurface()`, Windows after the monitored decode-to-render fence wait. Every proven D3D11 completion, including a short wait or an already-ready fence, retains a post-observation upper bound. Historical captures and backends without completion evidence retain their output-time mapping fallback. |
| `decodeSyncWaitUs` | Elapsed client microseconds | Explicit CPU time spent by the worker on a decoder/backend completion primitive. It is serial service and latency accounting, not a source-clock timestamp. A zero value does not exclude a GPU-queued dependency. |
| Worker queue, decision, preparation, wait, submission times | Client monotonic microseconds | Distinct CPU-side lifecycle boundaries. |
| Shared fence values | GPU ordering identities | Establish dependencies/completion; not elapsed time by themselves. |
| Native DXGI QPC fields | QPC ticks plus frequency/correlation | OS timing evidence requiring identity and clock mapping. |
| Metal `MTLDrawable.presentedTime` | Core Animation seconds | OS-reported drawable presentation event, freshly correlated with `CACurrentMediaTime()` inside a bracket on the client clock; not the native call/return time or physical panel measurement. |
| Host processing latency | 1/10 millisecond units | Host-reported aggregate when present; zero means unavailable/inapplicable. |
| Audio samples | Audio stream/device cadence | Independent of video target scheduling. |
| `Reserve` internal time | Nanoseconds | Convert explicitly at the controller/model boundary. |

`LiGetMicroseconds()` calls the common platform clock. On Windows that is elapsed
QPC time from an opaque local epoch. Decoder and pacer timestamps therefore share
a monotonic domain. They are not automatically synchronized to host, GPU, audio
hardware, or panel clocks.

Useful differences are:

```text
assembly       = enqueueTimeUs       - receiveTimeUs
pre-submit     = decodeSubmitUs      - enqueueTimeUs
decode         = decoderOutputUs     - decodeSubmitUs
post-decode    = submissionTimeUs    - decoderOutputUs
client ingress = submissionTimeUs    - receiveTimeUs
client processing = presentationCallEndUs - decoderOutputUs
rendering         = preparationDurationUs + presentationCallDurationUs
queue/pacing      = client processing - rendering - explicitDecodeSyncWait
```

Check validity and ordering before subtracting. Post-decode includes queueing,
GPU dependencies, rendering/preparation, scheduler delays, deliberate pacing,
and native submission behavior. It is not simply the configured playout delay.
The performance overlay labels the first client packet to decode-unit enqueue
interval as frame reassembly. It also shows the observed compressed video
payload rate over recent completed measurement buckets, excluding transport
headers, FEC packets, and audio. Frame queue and rendering time appear side by
side.
Queue/pacing excludes explicit GPU decode wait, which is included in the total.
The pipeline fallback estimates a mean from host-reported processing, half
the latest control RTT, mean frame reassembly, mean decode (including deliberate
pre-decode hold) and mean decoder-output-to-handoff time. Each stage has its own
frame population. Without host processing or RTT it reads N/A. On a host
without negotiated capture timing the pacer can still match local decoder
output times to display feedback. Where available, the mean of this span
replaces the entire decoder-output-to-handoff term. This counts blocking in
Present, pacing and GPU waits once. Otherwise the label says **handoff only**,
ending at Present return. A clock outage on a negotiated session clears its
history and cannot change its time origin to decoder output. The VRR buffer
value combines the applied buffer and extra delay without adding them again to
latency.
The next row shows the controller's pacing score and goal. The frame graph
shows the individual buffer components, client timing and present timing issues.
Session logs retain their detailed breakdown.
Queue/pacing includes queue residence, target waits and other time outside
preparation, presentation and explicit decode synchronization. “Client processing
delay” ends when the presentation call returns. It does not include unmeasured
time from that return until the image becomes visible on the display.
On Windows with monitored fences, the worker waits for the decode fence before
scheduling, and that wait is the GPU decode synchronization line, as on Linux. The
GPU-side decode-to-render wait remains queued. The verified present-ready fence
wait occurs inside preparation, before the cadence hold, and is not a
decode-wait row. Its duration remains part of rendering time.
Linux VAAPI/Vulkan Mailbox output is asynchronous and
does not report a CPU output-completion sample; other Linux imports still poll
before the target hold. These accounting identities therefore partition the
observed CPU path; they do not expose every GPU stage.
None of these differences alone measures click-to-photon or glass-to-glass
latency. RTT is a round trip, not measured one-way video delay.

The controller keeps source periods in Q16 fixed point where needed. Do not
collapse that to rounded milliseconds when reasoning about long-run drift.
RTP-to-microsecond conversion and epoch/wrap handling must be followed at the
specific use site; a converted RTP number still needs a client-clock mapping.

## 6. Decoder ownership and renderer handoff

The production FFmpeg decoder starts a dedicated `FFDecoder` thread after
renderer setup. It waits through `LiWaitForNextVideoFrame()` when no packets are
outstanding and interleaves pulling compressed input with draining FFmpeg output
when work is in flight. “Pull decoder” describes ownership of the common-library
queue; FFmpeg still uses `avcodec_send_packet()` and `avcodec_receive_frame()`.
Individual FFmpeg codecs may execute more work at either call.

`submitDecodeUnit()` requires a suitable initial IDR, tracks frame-number gaps,
copies the `LENTRY` chain into the reusable packet buffer, and sends the packet.
After successful submission it retains a metadata copy and submission timestamp
in matching queues. The original compressed payload pointers become invalid
after completion and must not be retained as frame storage.

For each output `AVFrame`, the decoder associates queued metadata with that
output, stamps decode completion, and copies frame number, RTP identity,
receive/reassembly time, and decode-submit time into the VRR frame record.
FFmpeg and PyroWave feed the same move-only frame record to the worker.

`ffGetFormat()` selects the pixel format expected by the chosen renderer and
refuses an incompatible ordinary FFmpeg fallback. Windows has DXVA2 and D3D11VA
paths; software output and other platforms use their corresponding renderers.
Hardware decode can keep image data on the GPU. An `AVFrame` being available
does not by itself mean every GPU read/write dependency has completed.

`Session::drSubmitDecodeUnit()` also protects decoder lifetime with a try-lock:
decoder destruction has main-thread/API constraints, and units can be ignored
while that lock is held, with refresh recovery after recreation. The FFmpeg
pull path is the important steady-state path for this fork.

The worker owns the decoded-frame queue and retains a source until the presenter
can release it. The buffered adapter retains the last rendered frame across a
cancelled handoff. Asynchronous native capture observations keep their original
frame identity and stop contributing after the session closes.

## 7. VRR worker: queue, execution, and lifecycle

### 7.1 Queue ownership and backpressure

The VRR queue admits four waiting frames plus one active frame in every
profile (`playout_queue_frames`; Smooth alone until 2026-09-26, and 0 = the
historical three in older captures). Separately, profile playout-delay
allowances default to half, one, or four fitted source frames for Low Latency,
Balanced Target, or Smooth and can be customized. The queue limit in
`playoutQueueLimitUs()` remains a safety
bound on those allowances:
waiting frames x period, minus render lead and the full Frame Pacing retiming
budget. With three frames at 116 FPS that budget was ~16.9 ms once the retiming
cap rose to 6 ms, so Smooth's 24 ms ceiling was unreachable and live overlays
showed "limit 16.86 ms" (capture 20260922-221707). The decoder pool reserves
the extra surface (`extra_hw_frames` = classic pacer outstanding frames +
`VrrLargestQueuedFrames` - `VrrMaximumQueuedFrames`). This is a
decoded-frame queue, separate from the 15-unit compressed queue and native
swapchain buffers. Do not add these counts and treat the result as a fixed
latency: the queues have different owners, lifetimes, and service rates.
Backend-held source references can outlive the active worker step without
increasing decoded-frame admission. Their limits protect decoder-surface lifetime,
not a target amount of playout buffering.

At `submit()`, the presenter captures the decode boundary before subsequent
decoder GPU work can be queued. Under the queue mutex, stopped/suspended workers
reject frames; a full queue evicts the oldest waiting frame, marks a discontinuity,
and admits the new frame. Trace/counter work occurs outside the queue lock.

The worker also sheds stale work when a fresher queued successor exists and
age/capacity criteria apply (historical snapshots also retain floor-debt
and missed-tick rejection). All non-metronome profiles use a
two-source-period age allowance. Balanced Target and Low Latency measure it from
pacer admission, while Smooth uses the scheduled target for its second
check. A lone late frame may still be shown.
This differs from throwing away compressed reference frames and does not require
resetting the codec merely because an image was not presented.

### 7.2 One normal frame

1. Wake and consume pending window notifications. Before dequeuing for a blocking
   decode wait, reject expired queue fronts only while a newer adjacent source
   frame exists. Use two periods of the larger of fitted cadence and successor
   RTP spacing (four for historical metronome); skip this check on pending rebase
   or discontinuous stamps. Record `queue_stale` without a controller decision.
   The sole image remains eligible. Then dequeue the retained frame.
2. Check stop/suspend state and establish this frame's decode dependency. Record
   any explicit CPU wait as serial service. Production at `18602b1c` maps from
   decode completion; immutable `decoderOutputUs` remains the full-latency
   origin. Historical captured parameters can instead select decoder output.
3. Ask `VrrTimingController::schedule()` for the target, render-start deadline,
   latch request, and diagnostics using the current monotonic time.
4. Apply stale replacement policy when newer work is available.
5. Wait until render start, then recheck window/display epoch and lifecycle.
6. Call the presenter's `prepareFrame()` with the captured decode dependency
   and the selected `VrrPresentRequest`. Mode changes, rendering, and image
   acquisition belong inside this measured preparation interval; intentional
   target waiting does not. D3D11 keeps its mode selection at Present; Linux
   Vulkan keeps the swapchain's startup-selected mode.
7. If preparation supplies a completed renderer wait, feed that measured interval
   into the controller's bounded readiness history. A presenter may instead
   report completion after the target hold, or leave it unavailable. Future
   frames may start rendering earlier by an available learned lead; the source
   target and native latch decision are unchanged. Failed waits and incomplete
   timing are not training samples. The worker removes an explicit preparation-
   time GPU wait from the generic learned preparation cost so one stall cannot
   inflate both budgets.
8. Handle preparation failure/cancellation. If the presenter reports
   `sourceFrameReusable`, release the decoder surface before the target wait.
9. Wait for the target, then enforce the controller's currently applicable
   earliest-submission floor with another clock read and wait if necessary.
10. Consume final lifecycle notifications immediately before the native operation.
11. Call `presentAdaptive()`, capture result and timing, and consume any deferred
   completion result before recording submission. A deferred completion can
   train future readiness lead and bound current serial service; it cannot alter
   the target already issued for this frame.
12. Trace the outcome and retain/defer frame ownership as required by the presenter.
   Backend source retirement may continue after this worker step.

With `MOONLIGHT_VRR_OFFSCREEN_PREPARATION=1` on Linux VAAPI or PyroWave/Mailbox,
after the first ordinary frame establishes the real
swapchain format, admitted frames also receive cancellable preparation tickets.
A separate thread performs decode synchronization, source import, rendering
to an offscreen texture, and output-completion polling. It owns its own
libplacebo renderer and mapping textures; it never acquires a swapchain image.
The pacing thread waits for the ticket before scheduling, then acquires the
swapchain, copies the completed output, verifies that short copy has completed,
and applies the ordinary target wait. Only after the copy does preparation of
the next image proceed, preventing its GPU work from delaying that copy.

The 2026-09-21 freeze correction is based on `abd6b82d`. A completed
preparation ticket bypasses the two pre-render stale-replacement checks:
rendering has already finished, and a newer queued source is not evidence of
a ready replacement. Queue capacity and expiry still shed waiting work, and
shutdown, suspension and output-epoch checks still cancel active work. This
prevents a render/drop loop under sustained GPU load without altering source
timestamps or hiding preparation latency. The completed live capture
`20260921-002333-70409` reproduced exactly and contained only two presentations
in 45.8 seconds, with 2,528 completed staged images rejected as stale. This was
presentation starvation rather than a mutex deadlock. A worker regression
exercises repeated 40 ms preparation with newer queued images in all three
latency modes. It fails before the correction and passes afterward; all eleven
VRR/backend/profile/GPU trace suites, replay help, native startup and the latest
capture's exact replay check pass. Evidence is in `build/freeze-fix-validation/`.
Actual GPU throughput and visible recovery still need a live retest.

The subsequent `20260921-004719-85692` session log reported 54.17 and 31.90
rendered FPS for its two 3840x2160 streams, despite 105.36 and 107.74 incoming
FPS. Offscreen preparation introduces an extra target copy and CPU-observed
completion waits before allowing the next preparation job. It is now opt-in;
the default once again renders directly into the swapchain and retains the
mapped source until GPU reads retire, using the presentation semaphore for
completion. This removes the new staging cost; recovered 4K throughput still
requires live verification. The completed-ticket starvation correction remains
in place for experimental use.

Tickets refer to the existing three waiting admissions plus the active image;
they do not add another playout queue. Eviction and lifecycle discard cancel
the corresponding ticket. The preparation queue is independently bounded to
three pending jobs and one running job. Completed textures are reused. A
cancelled job that already submitted GPU work retains its source mapping until
the output completes; a timeout/error drains outstanding GPU work before
unmapping. Shutdown interrupts ticket waits and joins preparation before
renderer destruction. An output-size, representation, or colorspace mismatch
rerenders the same source into the current swapchain instead of displaying an
image encoded for the old output. Unsupported formats retain the existing path.

The main trace records `prepared_ahead` and `stage_*` fields in schema 6. Stage
decode, render-command, and output-ready boundaries precede the scheduling
decision and may precede pacing dequeue. The recorded pacing-thread decode wait
remains zero for these frames. Aggregate statistics include actual stage decode
wait and rendering service rather than counting them as queue residence.
The GPU sidecar adds `stage_render` and `stage_output_ready` spans. The latter
is a CPU completion observation, not a GPU execution timestamp or scanout proof.
Replay validates stage ordering independently of direct-worker readiness.
For direct-worker captures, serial-service revision 2 identifies post-wait
clock semantics independently of the source-mapping selection, fixing the
false exact-baseline rejection after Gemini restored decode-anchored mapping.
Counterfactual replay retains recorded stage readiness; it cannot predict
how changing GPU scheduling changes stage throughput or compositor service.

Preparation-stage validation (2026-09-21): the native incremental release and
offscreen startup help pass, as do eleven deterministic VRR/backend/profile/GPU
trace suites. Nine exact replay checks pass, including prepared-frame shutdown
while awaiting completion and the latest pre-change live capture
`20260920-231030-28049`. The signed playout-offset parser and direct readiness
clock audit were corrected without bypassing exactness checks. Evidence is in
`build/prepared-stage-validation/`. These tests do not exercise the complete
new GPU path in gameplay or establish lower physical judder; a matched live
capture is still required. No Windows build or ChaseShare deployment was made.

For performance reporting, the worker keeps the decoder-output timestamp
unchanged through this sequence. On a successful presentation it records the
full interval through presentation return and the sum of measured preparation
and presentation-call durations. Telemetry subtracts the explicit decode wait
before classifying the remaining time as queue/pacing. Failed and cancelled presentations retain outcome diagnostics but
do not enter any of these paired duration totals or their frame denominator.

The spacing floor is policy-dependent. In production, a frame classified as
latched can have the software floor disabled. Therefore “every submission is
at least one display period plus guard apart” is not a universal invariant.
The worker enforces the floor the controller returns. See the native latch
contract and historical-capture caveat in section 10 before inferring hardware
protection from this choice.

### 7.3 Waiting and scheduler accounting

`VrrTargetWaiter` uses the same monotonic clock as the controller. It sleeps
coarsely until a bounded active region, then polls using
`SDL_CPUPauseInstruction()` near the deadline. Unlike the previous
`std::this_thread::yield()`, this CPU hint does not voluntarily surrender the
OS timeslice just before submission. The base active region is 500 microseconds;
learned target wake lead adds at most another 500 microseconds, for a maximum
1 ms region per wait. Clock-stall escape and absolute-deadline checks remain.
Historical trace `active_yield_count` fields now count active polling steps;
the hook name remains `yield` for deterministic tests. Windows prefers a high-resolution waitable timer
with a sleep fallback. Render and target wake-delay observations feed later
decisions, with separate limits.

`VideoThreadPriority` runs once at entry on the dedicated decoder, renderer,
V-sync, VRR pacer and optional Vulkan preparation threads. Windows first
registers each with MMCSS `Playback`, at relative HIGH for deadline threads
and NORMAL for decode/render/preparation. Registration is released on the same
thread at exit; the system AVRT DLL is loaded dynamically. If unavailable,
SDL provides the platform fallback. On other platforms SDL is the primary
API: deadline threads retain the TIME_CRITICAL request but now retry HIGH on
failure, while other dedicated video threads request HIGH. Each accepted or
rejected request is logged once. These requests need no GPU-specific CPU API;
OS permissions and scheduler policy still control effectiveness. Main-thread
renderers, codec-internal workers, network, audio and the compositor retain
their existing scheduling. No process priority, affinity or system settings
are changed. Priority and polling improvements require a fresh live comparison
of submit jerk and matched display feedback; replay cannot predict scheduling
or compositor changes. The bounded active wait consumes more CPU than yielding
when another runnable thread could otherwise use that time.

A timer returning is not permission to submit early. The worker rereads time
and loops until the applicable floor has actually been reached. Conversely,
an OS deschedule can make it late despite a correct target. Trace planned
deadlines, actual wakeups, and native call boundaries separately.

### 7.4 Suspend, restore, cancellation, and shutdown

Minimize/suspend immediately clears queued work and wakes the worker. An
in-flight prepared image can be cancelled; the worker then blocks until restore
or stop. Display/window epoch changes invalidate current assumptions, reconcile
presenter state, and cause controller rebase. Session-level display changes can
recreate the renderer or disable VRR when refresh becomes different/unreadable.

Cancellation is backend-specific: some presenters may need a native submission
to release an acquired image. The worker accounts for that feedback and any
required spacing instead of assuming cancellation has no timing effect.
D3D11 cancellation unbinds its render target and does not use Present to cancel.

Shutdown sets stop state, wakes and joins the worker, discards remaining queued
frames, closes the trace, and conditionally saves calibration. The final
presenter cancellation releases retained native state. Avoid destroying a
decoder surface or native image while a GPU operation can still reference it.

## 8. Controller: source timeline and target construction

`vrrProductionSessionConfig()` resolves session settings before both the pacer
and worker use them. `vrrTimingParametersForSession()` turns the effective
settings and presenter capabilities into the controller policy. Follow the
actual session mode, smoothing preference, native scheduling and tearing
permission; default-constructed test parameters are not the production policy.

The source timeline tracks RTP frame identity and cadence, including rate
changes and discontinuities. It maps source time into the client monotonic
clock and builds the intended target, preparation deadline and presentation
floor. Requested FPS and display maximum are not evidence of a constant source
rate. The normalized producer mapping uses prompt GPU completion observations;
a delayed collection can include queue residence and is not treated as GPU
service. Real readiness still constrains the submitted frame.

Worker-paced Frame Pacing (mode 10) uses the fitted clock for
display-limited, regular and coarsely quantized source cadence. With display
headroom, variation in two-frame RTP averages beyond the selected tolerance
on a finer timestamp grid selects a local correction. When the fitted source intervals
clear the display minimum by the selected tolerance, it blends two estimates
from four consecutive RTP gaps. The older pair provides the local rate. The
fitted period provides an independent estimate from the two most recent gaps,
with the preceding gap contributing at most one tolerance of phase error.
When a variable source returns to a one-refresh interval outside the fitted
cadence’s 25% stability band, a latching presenter limits the increase in
retiming to one tolerance. This avoids prolonging that interval after a slower run.
On a presenter that enforces spacing in software, one late submission delays
the next at full refresh. If recent RTP gaps reach the display period within
one tolerance and that period lies outside the fitted cadence’s 25% band,
the worker bounds the variable-source correction to one tolerance in either
direction. Captures without `bound_unlatched_source_correction` replay with
their original correction.
Mode 9 retains the previous source-phase behavior for exact replay. Mode 8
retains the older-pair correction for exact replay. These decisions never
integrate prior corrected deadlines. The worker learns smoothing reserve
from meaningful interval shortening and independent decode readiness,
and limits advances to the time available after decode. Its input-buffer
release trials price both endpoints of the actual intended interval and
retain evidence across small changes in the fitted FPS when their tested
buffer levels still agree. Mode 2 retains the recorded phase-locked policy
for exact replay. Native future-target
Frame Pacing uses the tolerance-bounded source-gap path.
Existing installations keep their saved Frame Pacing choice when the retired
Absorb Microstutter setting is removed. Session-policy replay uses the same
Frame Pacing choice for captures recorded with Absorb enabled. The
controller also uses bounded phase-trajectory catch-up, readiness and display
floors, and presenter-specific latch protection. Applied input buffering,
planned extra delay, queue capacity and retained phase are distinct quantities.

Near the panel limit, scheduled VRR protects display spacing with Reduce Judder
off or on. The configured stream must be below refresh and within twice the
period margin of the recommended rate. Recovery starts only after a presenter
accepts a future deadline. Untargeted FIFO, fixed refresh and full refresh keep
their existing clocks. For a 116 FPS request on a 120 Hz panel the guard keeps
five eighths of the available margin, giving a temporary 8,513 µs minimum gap.
The controller tracks the last accepted slot and matched flips, pays back
phase gradually and allows sustained faster delivery to reach panel rate.
Recovery is bounded by the carry limit and a 40 ms planning horizon.
A lower source rate requires evidence of a missed flip before the extra
guard applies.

The correction can smooth at least 500 µs of short/long sender variation.
The selected tolerance still determines the interval score and bounds the
rate of release. Uniform output can score below a tight target when the
sender moves outside that band. The captured `scheduled_near_refresh` policy
and optional `previous_display_us` observation default to zero on old traces.

After a confirmed source-clock jump, the controller recomputes the nominal
submission deadline from the new clock mapping. Phase recovery and the render
wait use that deadline and still respect readiness and display spacing.
The recorded `playout_reseed_nominal_target` parameter lets exact replay
restore the earlier deadline behavior for captures made before this change.
Revision 2 applies to native scheduled presentation. While a large forward
projection still needs confirmation, the controller builds a deadline from
local frame readiness and the ordinary display-spacing floor. This allows the
worker to reach the frames that can confirm the new mapping. The original
mapping and confirmation threshold stay in effect until that confirmation.

## 9. Adaptive input buffer and calibration

Live sessions adjust the buffer from observed presentation spacing after a
qualification window. The controller grows only for attributable readiness
misses within the configured allowance and releases gradually after clean
evidence. Its readiness deadline includes any spacing already provided by the
presentation floor. With 8.0 ms covered and readiness at 8.6 ms, the observer
sees a 0.6 ms miss before applying tolerance.

The buffer uses the rolling Pacing score shown with the timing target.
For a scheduled FSR repair slot, the intended interval for that adjacent
pair is the predicted period. The observed handoff is still the later of
the accepted native deadline and the actual submission. A pushed deadline
or a late enqueue can lose points even when the shader runs. A skipped
shader pass keeps the schedule. Ordinary intervals use the source timeline
as before. Neither case overwrites RTP or the separate delivery observations.
The observer accumulates closed buckets and caches the still-active tail of
the preceding time block. This avoids scanning five minutes of history on
ordinary frames. For weighted comparisons close to the control threshold it
can sum in the historical bucket order to preserve the original decision.
Each adjacent pacing interval contributes only its deviation beyond the configured
tolerance, weighted by the time represented by that interval. The one-second
window qualifies service capacity and supplies the diagnostic mean. Growth also requires fresh
readiness evidence and available buffer capacity. Schema-6
captures with VRR18 feedback revision 1 retain the separate averaged control
score in exact replay. Revision 2 records the shared score policy.
Revision 3 compares adjacent RTP slots after Frame Pacing with the fitted
source period. A source interval outside the configured tolerance cannot
authorize growth or renew the pressure hold, including when its late frame
is blamed for a compressed successor. The one-second qualification window
also requires mean absolute source-spacing error within that same tolerance.
A steady lower frame rate can qualify at its own period.

Revision 4 keeps the normal growth rule for settled source pacing. During
irregular pacing, it checks whether delivery or decode added an independently
recoverable miss against the planned handoff. For both ends of the interval,
it estimates readiness from producer decode completion and normal render cost,
excluding queue residence and intentional waits. It considers the remaining
buffer allowance and the spacing already covered by the display floor.
Only intervals that could come back within tolerance contribute growth pressure.
The one-second window measures their severity against the selected timing target.
It limits each increase to the average interval improvement predicted for one
tolerance of extra delay, subject to the existing attack and capacity limits.
A compressed successor is attributed to the preceding late frame. The Pacing
and Client timing scores continue to report their full eligible populations.

Revision 5 uses the scheduling constraint actually enforced on each CPU
handoff. A latched presentation queue can accept another frame before the
next refresh. Crediting that future refresh as available buffer time hid
readiness misses in revision 4. For software-spaced submissions, the next
handoff can move earlier only if its predecessor could also move earlier.
The observer bounds that movement by the predecessor's readiness and keeps
any independent scanout floor in force.

The controller estimates how much of each interval's excess error the allowed
buffer can absorb. It compares both frames' independent readiness, including
when a late frame compresses the next interval. Repeated, corroborated misses
can raise the request on a steady source even when its one-second mean error
is below tolerance. Growth credit accumulates with elapsed time and is capped
between frames. The applied reserve follows that estimate with a release hold
and a tolerance band, so covering the disturbance does not immediately count
as evidence that the reserve can be removed. Clean observations allow release
back to the configured minimum. The pacing score, its tolerance and its
history window keep their existing definitions. Exact replay selects the
feedback revision recorded in each capture.

Revision 6 can request more buffer between hitches. It measures the mean
recoverable cost of stretched intervals over two successive seconds of
qualified input at a steady source cadence. Each second includes clean and
already-covered pairs in its elapsed time. A compressed successor adds no
second growth vote for the same late frame. Each proposal starts from the
smallest applied buffer in that window and asks for at most one tolerance
of extra delay, scaled by the measured benefit of that step. The controller
uses the smaller proposal only while the observed pacing score is below goal.
Gaps, cadence changes, missing readiness and overload discard the forecast.
The ordinary response to a fresh miss and the release law still apply.
Replay reports forecast growths and qualified time at goal in
`simulation.pacing_score`.

Revision 7 compares the pacing benefit of several standing buffer sizes in
250 µs increments, up to 3 ms above the reserve at the start of each
375 ms window. Each window includes the time and measured
severity of every qualified pair. For each candidate, the observer estimates
how much independent readiness at each endpoint would be covered and scores
the resulting signed interval error. An increase that turns a stretch into a
compression pays for the excess on either side of the tolerance. A benefit
requires independently measured input lateness that the allowed reserve can
cover. During rate variation, the difference in readiness at the two endpoints
must also explain the measured error to within tolerance, and the preceding
second's mean deviation from the estimated source period must fit within two
tolerances. This limits delay during erratic changes in source cadence.

The controller selects the smallest candidate predicted to reach the profile
goal. When the whole goal is out of reach, it selects the smallest candidate
providing 90% of the estimated additional benefit, provided that benefit is
at least a tenth of both the window's allowed loss and its gap to goal. Two consecutive windows must
agree, with recoverable stretches at least one window apart. The smaller
proposal can raise the target while the observed pacing score is below goal.
Missing readiness, overload and sequence breaks clear the evidence.
The reserve continues to follow its normal per-frame movement limit,
configured frame allowance and clean-stream release.

Revision 8 lets a corroborated cost-window proposal anticipate a change in
delivery while the trailing Pacing score is still at goal. It holds that
proposal for the next 375 ms evaluation window. A fresh, independently
recoverable stretched interval in that window can authorize the increase.
Clean input lets the proposal expire. Overload, a sequence break or an epoch
restore clears pending evidence. Once the trailing score is below goal the
normal two-window feedback path can act immediately. The production score,
buffer limits, slew and release rules retain their existing definitions.
Replay restores the captured revision, including revision 7's at-goal gate.

Revision 9 releases excess reserve faster for a user target below 99% when
the observed source cadence has room below the display ceiling. The release
factor uses the unused loss allowance after charging the larger of the
history's scored loss and the last second's absolute handoff error divided
by its total intended interval time. Each percentage point of unused allowance
permits one multiple of the normal release speed, up to 10. A full point of
remaining margin is required to accelerate. The recovery hold and taper time
scale inversely, with a one-second lower bound, and the requested release rate
is capped at 1,000 µs/s. The readiness estimator keeps its original observation
period and protects reserve with independently measured benefit. Qualification,
overload checks, the applied per-frame movement limit and physical spacing
still govern any actual advance. At the display ceiling the normal release
law applies. Before revision 10, targets of 99% and above used revision 8.

Revision 10 qualifies a lower reserve against the pacing goal when the source
cadence is steady and below the refresh ceiling on a latch-capable presenter.
The old release floor was the readiness estimate plus one tolerance, so a
recurring late input could keep all available protection even when its two
neighboring intervals would fit within the selected loss budget. For each
250 µs reserve step from the minimum through 3 ms above it, the controller
projects the change in readiness at both endpoints and charges additional
interval error on top of the observed loss. Two consecutive four-second
windows must fit within 90% of the goal's loss budget, capped at the Balanced
allowance. If the current reserve is already qualified, the same evidence
prevents the readiness estimate from immediately buying the delay back.
The ordinary recovery hold, slew, growth forecast, and queue limits still
apply. A below-goal score, an ineligible interval, a sequence break, or a
changed reserve range clears qualification. New evidence that exhausts the
current window's budget withdraws approval before the window finishes.
Exact replay and calibration identity use the recorded revision.

Revision 11 raises the release-budget cap from the Balanced allowance (0.5%)
to the Low Latency allowance (1%). The two four-second observations must fit
within 90% of the smaller of this cap and the configured goal's loss allowance.
For targets below 99.50%, an approved current reserve also takes precedence
over a short forecast of future loss. New interval losses can withdraw approval
mid-window and a score below goal permits growth immediately. This rule applies
to latch-capable presentation with observed source cadence below the ceiling.
When source and display both sustain 120 Hz, reducing the requested buffer
alone cannot advance flips already spaced at the 8.33 ms display minimum.

Revision 12 qualifies reserve against the user's selected pacing target throughout
the supported 90% to 99.99% range. It projects how far each actual handoff could
advance at a lower reserve using independent readiness and the spacing floors
that applied to that frame. The difference between the two advances gives the
projected interval. Each trial pays the observed loss plus any additional
projected loss. The budget accounts for the partial 100 ms bucket at the end
of the selected score history. The controller collects eligible evidence even
while recovering from a score deficit. It uses that evidence for release once
the measured score meets goal and two consecutive four-second windows approve
the reserve. If losses exhaust a low trial, a higher trial that still fits can
retain approval. While at goal, readiness growth can retry one step above a
recent approval. The short forecast can still respond to deteriorating input.
Trials cover the full permitted
range, in 250 µs steps near the minimum and at most 20 further steps above
that range. Replay selects the earlier budget and projection from the recorded
revision. The configured tolerance, movement limits and display ceiling still
apply.

Revision 13 lets the adaptive reserve range begin at zero. A sufficiently
relaxed pacing goal can release the entire reserve. The controller continues
observing readiness at zero and can rebuild protection when delivery changes.
It checks fixed reserves in 250 µs steps through 4 ms. A confirmed source-rate
change clears the previous rate's readiness estimate while the applied reserve
continues to follow the release law. At the display ceiling, a latch-capable
presenter also allows for exposed source displacement and the selected
tolerance before replacing a frame just over one refresh late. Preparation,
submission and display spacing can still add latency at zero reserve. The
startup cache and replay parameters distinguish a saved zero
from a missing seed, which uses the cold-start estimate. Only VRR display
sessions use the startup cache. Fixed-refresh sessions, buffered renderers and
Gamescope sessions without confirmed VRR support and enablement use that
cold-start estimate and adapt during playback. A Wayland sandbox may hide the
Gamescope XWayland properties. Separate calibration history can still load.
Older recordings use their recorded lower bound and retain their original startup behavior.

Revision 14 budgets voluntary changes to the applied reserve on each eligible
frame. The controller compares its planned handoff with the preceding
presentation anchor plus the actual RTP interval, accounting for smoothing,
readiness and display spacing. A 0.2 ms late plan with a 0.5 ms tolerance can
add up to 0.3 ms of exposed delay. It can remove up to 0.5 ms to correct that
error. A known readiness or spacing constraint can hide part of a change.
Each step is capped at one tolerance. Sequence breaks, skipped predecessors
and confirmed rate transitions defer voluntary movement until there is a
matched interval again. Queue capacity still caps the applied reserve.

Recurring delivery spikes can earn protection during an incomplete forecast
window when both the previous window and the current observations support it.
The predictor checks recurrence in frame numbers and sender time. When the
current loss still fits the score surplus, it also checks that the independently
measured spike sizes repeat. Below the display ceiling, a lower reserve that
passes the selected pacing goal can be applied on the next eligible frame.
A partial clean window can fund a small release by charging both adjacent
intervals for the reserve it exposes. A software-spaced presenter additionally
requires independent readiness within tolerance at the minimum reserve.
Revision 14 kept the earlier release law at the refresh ceiling.

Revision 15 also qualifies release on a latch-capable presenter at the
observed display ceiling. Each candidate reserve pays the larger of two
projected interval losses. One uses current handoff and display constraints.
The other uses the independently measured readiness of both frames at the
earlier phase, since a previous flip can temporarily conceal a delivery
spike. Crossing the ceiling boundary starts fresh release evidence. The
applied reserve still moves by at most one tolerance per eligible frame.
Physical refresh spacing can retain some delay until source cadence gives
the display room or the worker can replace a frame with a ready successor.

Revision 16 keeps the accumulated interval costs at full refresh when the
fitted source period nudges the frame allowance and the trial reserves still
align. The applied reserve always obeys the latest allowance. Coarse trials
use multiples of 250 µs so small capacity changes usually preserve their
spacing. A change of minimum, trial spacing, or ceiling model starts fresh
evidence. A matched-rate session continues pricing constrained flips while
headroom fits one tolerance and the fitted RTP span has gained less than a
display interval. Each eligible pair uses its own intended interval, including
alternating source intervals. Missing readiness, discontinuities and service
overload still invalidate the corresponding release evidence.

Revision 17 starts draining a stable full-refresh reserve during the next
observation window. Two earlier windows must have approved the same high
reserve, and the latest completed window must support a reduction larger than
one frame's tolerance. Each lower trial must have incurred zero additional
projected loss in the current window. Its accrued score budget must also cover
the observed loss and both interval edges of a late frame returning at that
reserve. Every step is priced from the original high reserve. The per-frame
movement limit still applies. A provisional release can affect live pacing,
while a reconnect seed requires approval in both completed windows.

Revision 18 prices forecast growth at a latch-capable display ceiling against
the user's unspent rolling pacing-score budget. Each cost block can spend the
share of that budget represented by its duration over the two release windows
needed to confirm a lower reserve. Brief delivery spikes can use that surplus.
As sustained errors consume it, more reserve qualifies on fresh evidence,
including before the rolling score falls below goal. A corroborated forecast
that needs only the first 250 µs trial step can buy it at the ordinary loss
allowance. The applied reserve retains its per-frame tolerance limit.

Revision 19 forecasts growth only from intervals that the permitted reserve
could bring within tolerance. It projects the additional wait at both
handoffs at the maximum reserve and repeats the comparison using independent
readiness. When a long host interval and its compensating short interval
explain the whole error, an already fast handoff supplies no forecast pressure.
The returning short handoff inherits the earlier late frame's eligibility.
If the incoming stretch was hidden, the observer can price the compressed
handoff against the same earlier frame. Unavoidable misses contribute to
the measured Pacing score. The direct readiness response also checks remaining
buffer headroom and requires this interval evidence during source variation.
At a steady source rate, corroborated delivery misses can still qualify
through the existing readiness model. Exact replay retains revision 18.

Revision 20 budgets direct readiness growth at the latch-capable display
ceiling. While the rolling Pacing score meets the goal, a direct increase
requires the last second of scored intervals to exceed the same loss
allowance and a fresh, corroborated readiness miss. Each such increase is
limited to one interval tolerance, with at least 250 ms between attempts.
The loss-budgeted forecast continues evaluating sustained pressure. A
rolling score deficit and source cadence below the ceiling retain the
ordinary direct response. Exact replay can still restore revision 19.

Revision 21 budgets direct readiness growth on a latching presenter in a
matched stream/display session when the fitted source period exceeds the
display period by no more than one tolerance. While the rolling Pacing score
meets its goal, the one-second window must exceed its loss allowance after
charging one more interval with the current miss's scored cost. This leaves room to act near
the limit and lets the pacing budget absorb affordable misses. At the
ceiling, revision 20's one-second check, cap and cooldown apply. Exact replay
restores revision 20 for existing captures.

For an uncalibrated latch-capable session requesting the display's refresh
rate, the initial reserve spends the selected goal's one-second loss allowance
on one possible delivery stretch. For period P, tolerance T and stretch x,
the modeled loss is (P+x) × max(0,x−T)/P microseconds. Stricter goals retain
more initial protection. Where startup reserve caching is enabled, a measured
startup seed takes precedence, including a saved zero. Historical replay uses
the startup and release rules recorded in the session.

The Client timing score and its one-second mean require timely complete-frame
arrival at both ends of an interval. The controller compares compressed-frame
reassembly with the nominal decode-ready deadline, leaving time for normal
decode service estimated from the recent 95th percentile of decode submission
to completion. It uses preceding service observations and excludes decoder
queue residence and intentional decode holds from that estimate. A late,
loss-affected or unmeasured input excludes both neighboring intervals from
Client timing and its hitch markers. It can still contribute to the Pacing
score under the existing interval rules. This is an attribution boundary at
complete-frame delivery. A mixed interval can contain real client delay, and
the available receive timestamps alone cannot distinguish host, transport,
and client receive-thread delay before reassembly.

The fallback Balanced release law tapers below the controller's display
ceiling threshold, with the same 0.1% margin used for phase recovery. In that
case release begins after five seconds of qualified recovery and slows to
the current excess above the floor divided by 12 seconds, capped at the
usual 250 us/s. At the ceiling, the fallback uses constant-rate release when
no lower reserve has qualified. Older captures
without the taper parameters use constant-rate release during exact replay.

The following describes the historical goal-solver policy, retained for replay
of its schema-6 captures.

`InputGoalBuffer` observes eligible input readiness against the unbuffered
source slot. The goal solver selects the smallest buffer meeting the selected
severity-weighted client timing goal over its configured window, aiming at a
fraction of the allowed loss. That aim is a margin and may cost at most
`GoalMarginCostUs` (500 us) beyond the smallest buffer that meets the goal
itself (`requiredUs`): where the loss curve is flat the margin is all the aim
buys. On a recorded 138 FPS session whose remaining loss was one 15 ms frame
every 36 s, 8.25 ms met Smooth's 99.95% and the uncapped aim stepped between
8.25 and 9.0 ms as the fourth such frame entered and left the 120 s window.
Three rules keep it from buying latency that removes no hitch:

- An interval loses at most itself. The reported client-timing score weights
  loss by presented duration, so a freeze counts for its whole length; sizing
  from that let every millisecond of buffer shorten a freeze it could not
  remove. A wholly lost interval is lost at every buffer and asks for nothing.
- Loss that remains at the cap cannot be bought back. The goal applies to the
  loss the cap would remove, so a stall beyond the cap spends no buffer however
  many the window holds, while sustained jitter beyond it still reaches the cap.
- A loss rate needs several late frames. While fewer than eight intervals lose
  at a candidate buffer (four late frames, each a stretched and a compressed
  interval) and less than a quarter of the goal window has been observed, the
  allowance is that quarter's, scaled by the eligible share of the elapsed
  time. A session start, a source epoch and a new rate layer all begin such a
  window. Sustained lateness is held to its rate from the first second.

Rise is rate limited and never delayed. Release is rate limited and held: it
goes no lower than the highest target solved within `playoutMeanMissHoldUs`
(8 s), because the solved target steps between neighbouring 250 us values as
single late frames enter and leave the window. A layer transition and a
headroom credit clear the held targets so their drain is not delayed. The
controller maintains rate-specific evidence layers and credits available VRR
headroom according to the profile. Eligible outcomes, actual input coverage,
interval quality, network and decoder stage attribution are separate metrics.
Packet loss, discontinuities and invalid observations have explicit eligibility
rules. Submission delay is not input lateness, and preparation counts only after
a blocked D3D11 decode, as described below.

The existing `normalized_source_intrinsic_decode_gpu=1` path admits a GPU
service sample only when a blocking completion check began within 1 ms of
decoder output. A late check can include our own queue residence even when
the final wait blocks. Source mapping and input accounting share one median
of those prompt samples. Late observations use output plus that median,
bounded by observed completion; without a qualified sample they use output.
This is an accounting estimate: the worker still waits for actual readiness
before presentation. Promptly observed GPU stalls retain their full duration
for input feedback instead of being clipped to the median. No second policy
or additional user setting is introduced.

On D3D11, decoder output is only a GPU submission, and the decoder thread signals
the decode fence. A wait of at least `PreciseCompletionWaitUs` therefore ends at
real GPU completion however long the frame sat in the worker queue. Such a frame
reports at least that completion plus the render work that follows it, less the
render time its target already allows: the target sits the typical preparation
after slot plus buffer, so only work beyond that needs buffer. GPU render time
after preparation is known only when its fence was still pending at the target,
and then exactly (completion less the end of preparation); a fence that had
already completed adds nothing, because when it completed is not known. These
are durations from the fixed slot, whenever preparation actually began. Frames
that did not block stay queue-neutral. Source mapping keeps prompt samples
only, and other presenters keep the estimate until their wait semantics are
verified.

A completion the worker observes depends on when the worker collects the
frame, and the worker is free only after the previous present. Once the buffer
exceeds one source interval it reaches every fast frame after that frame's
decode finished and can report only its own arrival time, so the measurement
moves with the buffer it sizes. On the recorded Radeon 780M span
(`tests/vrr/slowdecodespan.h`, decode 3 to 8.5 ms a frame at 138 FPS) the share
of frames still blocked fell from 95% to 63% above 7.25 ms, the source mapping
rose 2 ms while the solved buffer fell 2 ms, and both swung back every 10 to
15 s. The D3D11 presenter therefore timestamps every decode-to-render fence
completion on a watcher thread (`d3d11decodecompletion.h`) and returns it in
`VrrDecodeReadiness::completedUs`. `PacedFrame::noteDecodeCompletedUs()` marks
that time exact: source mapping, the GPU service median and input evidence use
it whenever the frame was collected, and a later collection time cannot replace
it. The trace records the flag as `decode_completion_exact`, and replay restores
it. PyroWave's decode fence, Vulkan and VAAPI are unchanged and keep the
collection-time estimate; the regression gate's `slow-gpu-decode` scenario
prints what that costs beside the timestamped result.

This evidence is censored, and it does move with the applied buffer: a frame
that was on time reports a lower bound, and a frame that missed reports what it
needed. Release therefore probes one 250 us step, and the misses it causes
restore the buffer within seconds. Until 2026-11-09 the requirement counted
preparation from the slot although the target allows for it, and used only the
residual wait at the target as GPU render time. On the blocked-fence fixture
(2 ms preparation, 141 FPS) every frame needed 2.6 ms and the buffer held
4.0 ms; with a 2 ms preparation and a decode tail it held 7.4 ms where a
pinned 5.5 ms reached 99.97%, and now holds 5.9 ms. Where preparation ended before the target, a late frame read
as absorbed, and a tail-free stream settled at 99.89% under a 99.95% goal; it
now reaches 99.98% at 3.5 ms. The requirement still excludes decoder backlog,
including the steady 0.1 ms handoff, so it can land one grid step short at a
tolerance edge.

On a 2026-11-03 Radeon 780M capture at 4K144, the input before 2026-11-04
predicted 99.77% at a 2.75 ms buffer against 91.97% actual, while actual timing
reached 99.95% at 9 ms. Three captures on that client showed no growth of GPU
completion with buffer size. That is software timing evidence from one device,
not optical proof. The 2026-11-09 correction has not been replayed against
those captures.

`profile.cpp` stores calibration under the cache path. The worker constructs
the key from device/session context, effective controller policy and presenter
capabilities before loading. The new key deliberately cold-starts rather than
borrowing an old policy's cached evidence. Cached history is not proof of live
coverage or physical presentation, and phase rebases and complete resets have
different lifecycle effects.
On normal worker shutdown the startup-delay file prefers a reserve that the
last submitted interval actually used at both endpoints, while meeting the
selected score and passing the release trials over two completed windows.
This lets short, clean connections save zero and lets a recent qualified
reserve replace an older session median. Without a qualified endpoint, the
worker uses its previous fallback of at least 60 one-second samples after
the first 30 seconds. If neither source qualifies, it leaves the saved entry
alone. The first decision logs the applied reserve and whether it came from
the matching cache entry or the cold policy.
The `prompt-decode-accounting` cache marker additionally isolates both saved
startup delay and reserve history from the former queue-contaminated estimator.
Existing cache files are preserved, but their prior keys are not loaded. The
`measured-readiness` marker likewise isolates delay learned before stalls beyond
the cap stopped pinning the buffer and before blocked decode evidence counted.
The `absorbable-loss` marker isolates delay learned while a stall beyond the
cap, or one late frame in a window that had only begun to fill, still raised
the buffer, and while blocked decode evidence counted preparation the target
already allows.

The 2026-11-09 rules were measured on synthetic input through the production
controller, against the same input through the v6.1.0-vrr18 controller. At
116 FPS on 120 Hz, a 30 ms stall every 45 s took Smooth from its 1 ms floor to
as much as 10.75 ms and back, twelve times in five minutes, for the same seven
hitches vrr18 showed at about 1 ms; it now stays at 1 ms. One 6 ms frame 8 s
into a session took Smooth to 4.25 ms and now moves nothing. On a modelled
GPU-bound 141 FPS stream Smooth turned its buffer around 113 times in 240 s
(vrr18: 4) and now does so 18 times, each a single 250 us probe, at 7.0 ms
either way. The hold keeps the buffer at the top of the target's steps: across
the scenarios mean latency rose by at most 0.5 ms (the GPU-bound Smooth cases)
and fell by 1.8 ms in the stall case.

The solver still holds more buffer than vrr18 wherever that reaches the
profile goal. vrr18 grew by at most 250 us per observed miss and did not
buffer GPU-bound lateness. On the modelled GPU-bound stream it held
2.4/2.5/3.4 ms (Low Latency/Balanced/Smooth) for 99.33/99.35/99.65% client
timing, where the solver holds 3.0/4.3/7.1 ms for 99.46/99.77/99.99%. With the
buffer pinned on that stream, timing is 99.67% at 3.5 ms, 99.74% at 4.0 ms and
99.95% at 6.5 ms: half the frames need 2.3 ms and 99.5% need 4.4 ms, but the
slowest 0.5% need up to 9.6 ms, and Smooth's goal lies inside that tail. The
last 0.2% of timing costs 2.5 ms there; the same model without the tail
reaches 99.98% at 3.5 ms. How far a real client's buffer sits above vrr18's is
set by its own tail. None of this is a live or optical measurement, and no
capture from the reporting client was available to replay.

### 9.1 Fixed refresh: refresh slots

A fixed-refresh compositor latches a frame at a cutoff before each refresh and
shows it on that refresh. Submission timing inside one refresh window never
reaches the screen, and crossing a cutoff costs a whole refresh. The VRR
buffer's sub-refresh delay and source retiming therefore cannot smooth what is
shown; they only add latency when they push a frame past a cutoff, and scoring
CPU handoff spacing penalizes timing the compositor absorbs. With V-Sync on a
display that is not a VRR display (`VrrSessionConfig::fixedRefresh`) and a
synchronized presenter, `vrrTimingParametersForSession()` sets
`fixed_refresh_slots` and turns off source retiming, catch-up and ceiling
replacement. `playoutDelayCapUs()` is zero, so the interval buffer adds no
sub-refresh delay.

`Vrr13::RefreshSlots` (`refreshslots.h`) learns the refresh grid from every
display report the presenter supplies (Wayland presentation events, Gamescope
scanout estimates, DXGI refresh references), refining the period from the
residuals. It bounds the compositor cutoff by the shortest lead that made its
refresh and the longest that missed one with the previous refresh empty;
reports are matched to their present IDs, and the prior is 2 ms. Until the grid
is valid the frame is handed over as soon as it is ready and not scored.

Worker-paced presenters (`fixed_refresh_slots` 1 or 3: Mailbox, Gamescope FIFO,
DXGI flip, buffered FIFO) receive a refresh plan:

- The frame's earliest refresh is the first whose cutoff follows its expected
  readiness. Rendering starts immediately; nothing is retimed within a refresh.
- With Frame Pacing (1), consecutive source frames keep consecutive refreshes
  (the source interval rounded to refreshes). A frame waits only until its
  predecessor's refresh, so a mailbox never replaces it and a FIFO never queues
  two. Without Frame Pacing (3) the frame goes to the compositor when ready.
- A late frame lands on a later refresh. The frames after it then carry a whole
  refresh of standing lead. That lead is kept while frames that needed it, the
  handoff after any hold included, exceed half the timing target's allowance
  over the score history; otherwise one frame is dropped for its successor,
  which takes that refresh. A late frame whose successor can make its refresh
  is likewise dropped instead of creating lead, as a mailbox would. No release
  happens within two seconds of a frame that needed lead or before two seconds
  of evidence, so a phase near a cutoff does not trade one refresh for
  repeated misses.
- The decision's original target is the planned refresh's cutoff, so HUD
  lateness means a frame missed its refresh. Its playout delay reports the
  standing lead, which also extends the stale-frame horizon.

Compositor-paced and natively scheduled presenters (`fixed_refresh_slots` 2,
Ultra Low Latency FIFO) keep their admission pacing; only scoring changes.
In every mode the interval score compares the refresh each frame lands on with
the source interval rounded to refreshes, so the pacing and client-timing
scores count repeats and skips, not handoff jitter. The HUD labels this score
"refresh slots". Dropped frames are reported separately, as on VRR.

Evidence (`tests/vrr/tst_fixedrefresh.cpp`, 120 FPS on fixed 120 Hz, mailbox and
FIFO, three profiles, eight display phases, a compositor cutoff 1.8 ms before
each refresh): against the unified buffer that ran fixed refresh before this
change, refresh slots with Frame Pacing showed no disturbances in any clean,
handoff-jitter, delivery-jitter, bunched or slow-preparation input, scored
99.98-100% where the unified buffer scored 90-95% under jitter the screen did
not show, and used less latency wherever the unified buffer was also free of
disturbances (FIFO Smooth clean: 11.9 versus 20.2 ms). A 4 ms late frame every
5 s costs Balanced and Low Latency one disturbance each at base latency,
inside their allowance; Smooth keeps a refresh of lead. 200 ppm source drift
costs one or two disturbances per slipped refresh. These are simulations
of a compositor model, not live or optical measurements.

## 10. Windows D3D11 mechanics and native synchronization

### 10.1 Eligibility and GPU synchronization

The renderer prefers the adapter owning the display, creates a flip-discard
HWND swapchain with five buffers, and chooses appropriate RGBA/10-bit format.
It checks tearing support and uses `DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING` when
supported. Adaptive eligibility checks borderless fullscreen,
flip-model state, refresh, renderer threading, readiness fencing, tearing
capability/flags, and render/output adapter compatibility. Actual swapchain and
fullscreen descriptors are rechecked through display transitions.

The source deliberately avoids assuming `SetMaximumFrameLatency(1)` is a free
latency improvement: with interval-zero presentation it can make Present block
in a V-sync-like way. Swapchain buffer count is not the worker queue capacity.

With separate decode/render devices, `captureDecodeBoundary()` signals a shared
decode-to-render fence when a decoder output is handed off. Rendering waits for
that exact value, so it need not wait for newer decode work. Render-to-decode
ordering protects texture reuse. The purpose is both correctness and avoiding
accidental waits for work belonging to subsequent frames.
`renderVideo()` queues `ID3D11DeviceContext4::Wait` for the captured boundary
before any copy or shader read; that GPU dependency is the correctness mechanism.
With monitored fences, `observeDecodeReadiness()` independently reports CPU
wait duration and completion evidence, taking no context lock and using its own
event with the 50 ms / fence-value-verified wait described below. The worker
records its post-observation upper bound as `decodeCompleteUs` even for short
waits and already-ready fences; the former 200 us threshold cannot determine
timestamp correctness. When the completion watcher saw the boundary finish, or
the worker's own wait ended on the fence event, the reported `completedUs`
replaces that bound with the completion itself (section 9). Unknown
asynchronous readiness stays unknown in the input graph. Production source mapping uses the observed completion boundary. Between
`78b99f1c` and 2026-09-22 this check was nonblocking, which left Windows mapped
from decoder output while Linux mapped from completion. Non-monitored fences and
shared devices remain nonblocking; there, a zero CPU decode-wait measurement
does not mean the decode dependency was already complete.

Two mutexes serialize this renderer. FFmpeg's D3D11VA lock (`m_ContextLock`)
guards the decode device's immediate context; FFmpeg holds it for each frame's
entire decode submission. A separate presentation lock guards the render
context, swapchain and prepared VRR frame against window-change callbacks. The
presentation lock includes FFmpeg's lock only when decode and render share one
immediate context. On separate devices, preparation and `Present` never hold
FFmpeg's lock; `renderVideo()` and `captureDecodeBoundary()` take it only
around decode-context `Signal`/`Wait`/`Flush`. Lock order is presentation, then
context.

Preparation binds and clears the backbuffer, renders video and overlays, and sets
colorspace/HDR state. Direct decoder texture binding follows stock Moonlight on
Intel and on separate decode/render devices. AMD/NVIDIA single-device sessions
keep the compatibility copy below 4K; 4K streams bind when the GPU has Feature
Level 11.1+ or D3D11 fences. It holds the presentation lock while manipulating
render state. Immediately after recording the frame, preparation signals and
flushes a present-ready fence, arms its event, and performs one nonblocking value
poll. It publishes the in-flight marker under the presentation lock, then
verifies completion of that exact value during preparation. The lock is released
while waiting and reacquired before checking the prepared frame, display state
and device. Successful preparation caches that exact completion proof, reports
`sourceFrameReusable=true`, and releases the presentation lock before the worker's
cadence hold. The worker may then release the source `AVFrame`: the completed
rendering marker proves that every GPU read from it has retired. The separate-
device render-to-decode fence remains an additional ordering dependency.

At the target boundary `presentAdaptive()` reacquires the presentation lock and
checks the cached proof for the exact prepared marker before calling `Present`.
It does not poll or wait for GPU completion at that boundary. Cancellation or
replacement clears the proof, and completion returning from an interrupted wait
cannot revive a discarded frame. Final presentation still revalidates the display
and device; mutex acquisition and the native Present call may themselves block.
The preparation fence wait has a 50 ms
bound, blocks on the event in 1 ms slices, and checks the fence value between
waits; the value, rather than notification delivery alone, proves readiness. A
stale notification cannot release incomplete work, and a delayed notification
cannot hold already-completed work for 50 ms. Display/resize mutation drains an
outstanding prepared fence before invalidating its backbuffer. The device-removed
sentinel is rejected. A true fence timeout or wait failure disables the adaptive
path and requests recovery; its log includes the target, final completed value,
last event result and device status.
Decode-to-render and render-to-decode Signal/Wait failures likewise abort frame
preparation and request device recovery; an unsynchronized frame is never
submitted as a fallback.
`gpu_ready_wait_result` records the aggregate fence-wait status in Win32 wait
codes; individual slice timeouts are not whole-fence failures. The trace's poll
fields describe the first poll during the completion verification in preparation,
replacing the earlier nonblocking poll after Signal. Poll and final readiness
timestamps retain conservative completion bounds. Historical captures retain
their original preparation or Present-boundary observations unchanged.

When preparation verifies completion successfully, the VRR worker records its
verified wait as `gpu_readiness_applied_us` and the next controller
decision exposes the bounded `gpu_readiness_lead_us`. The estimator uses only completed waits in
the current ten-second window, takes the configured percentile (99% in live
sessions), adds a 500 us margin, and slews toward that demand. It is a render
start opportunity, not a promise of completion: a late fence still follows the
bounded failure/recovery path, and the current source target
is never moved to hide the stall.

Fence completion proves the prepared backbuffer work has finished before Present.
If the recorded poll found the value complete, its end is the completion upper
bound; otherwise the successful preparation wait is the upper bound. A historical
final-boundary poll may overstate service because the fence could have completed
earlier during the cadence hold. Replay accepts either a preparation poll or a final poll and
anchors counterfactual upper-bound mapping according to that poll's placement.
The controller uses the resulting uncertainty conservatively for the serial-
service gate. CPU poll/event brackets are not an exact hardware timestamp or a
measurement of total GPU execution time.

### 10.2 Native Present parameters and telemetry

The synchronized DXGI path uses `Present(1, 0)`. A VRR display session flips
without the fixed-refresh latch, as before. With V-Sync off and a
qualified tearing flip chain, DXGI uses `Present(0, DXGI_PRESENT_ALLOW_TEARING)`
at the buffered source deadline. The ordinary buffered D3D11 draw path also
uses the requested interval and the flags supported by its chain. The native
trace records the same parameters sent to the swapchain. Composition is always
synchronized. `MOONLIGHT_VRR_SYNC_FLIPS=1` forces synchronization for diagnosis.

Historical adaptive sessions could require a fresh blank and matched predecessor
before requesting a tearing flip. Their trace protection fields and recorded
policy remain available to replay. New source-deadline timing is recorded as
`playoutAdaptiveOnly=2`. Earlier values retain their recorded spacing rules.

Historical builds computed and recorded interval one but hardcoded zero in
the native helper. Their `latched_present` and native interval fields describe
intent, not proof that DXGI received interval one. Replay cannot repair that
old instrumentation or turn historical `confirmed_safe_latched` classifications
into independent scanout evidence. Check the executable used for each capture.

On fallback the buffer stays active and the renderer uses its ordinary draw
operation on the existing DXGI swapchain.

### 10.3 Native evidence limits

Only `S_OK` is treated as a presented result. Failed calls request recovery;
non-display success statuses such as occlusion are cancellation outcomes rather
than proof of monitor delivery.

`GetLastPresentCount()` and `GetFrameStatistics()` can report earlier operations.
`PresentRefreshCount` and `SyncRefreshCount` are different identities;
`SyncQPCTime` timestamps the sync observation and is not automatically the
presentation timestamp of the accompanying present ID.

Production cadence diagnostics require `playout_require_display_events=1`. Presentation feedback
explicitly distinguishes unavailable timestamps, refresh references, and display
events. DXGI `GetFrameStatistics()` is marked as a refresh reference and cannot
teach compositor latency, authorize buffer growth/release, or create a measured
cadence sample, even when its refresh IDs match and its timestamp follows
submission. The Windows-host vrr14/vrr15 captures and the Ally GTA capture
demonstrate why: different present IDs can share an identical raw `SyncQPCTime`,
including frames submitted after that reference. A reference is not the frame's
image-change instant. Current schema-6 captures record
`latch_time_kind` (0 unavailable, 1 refresh reference, 2 display event).

The fallback DXGI statistics provider supplies no verified display events.
The graph separately joins its image IDs and measured refresh-count/QPC anchors
to show `Display refresh (DXGI)`. That observation does not enter verified
display-event cadence, latency learning, or adaptation.

The latency HUD also joins `GetLastPresentCount` at submission with the
matching `GetFrameStatistics` PresentCount, including delayed reports on the
buffered path. For a synchronized fixed-refresh flip, the estimate is the
translated SyncQPCTime plus the signed, wrap-aware difference between
PresentRefreshCount and SyncRefreshCount times the display period. The rate
comes from the active path when known, with the nominal display rate as a
fallback. A disjoint report resets history. A stale reference or an estimate
outside the interval from Present entry to observation is rejected.
For variable refresh, tearing or unknown period, an ID match gives only that
interval. The HUD shows ranges without assigning a midpoint. Quantile bounds
sort the lower and upper endpoints independently, accounting for capture clock
uncertainty. Detailed fixed-refresh stats include these bounds and match counts.
With no ID match the HUD cannot infer a display time from a QPC sample alone.

The SPTP observer uses the same DXGI refresh projection and 100 ms report
age limit. It retains the period qualified at submission, since the poll can
describe an older frame. It extends the 32-bit present ID across wrap, ignores
duplicate submissions and clears pending matches on disjoint statistics.
For synchronized fixed refresh it reports the mean projected capture-to-display
latency as a DXGI estimate. For VRR, tearing or an unknown period, it bounds
each sample by Present entry and the first qualifying matching post-Present
poll. The upper endpoint uses the client clock immediately after the statistics
query, even when the exact host capture arrives later. The bounds include
SPTP uncertainty, drift back to capture and microsecond quantization. The
HUD averages the lower and upper endpoints separately and rounds outwards.
This interval bounds the mean for matched frames. It is neither a percentile
range nor evidence of changes in source cadence. Estimates and bounds each
have their own count and neither enters measured display-event statistics.

The frametime graph marks a VRR18 client hitch with a red X in the submission
lane when both frames had timely input and their scored interval stretches
beyond the tolerance against intended cadence. Each marker belongs to the
stretched interval.
The input lane shows the applied buffer and the dashed allowance. An
asynchronous completion check can establish coverage if its timestamp fits the
buffer. A check made after that deadline leaves actual completion unknown.
Production uses submission estimates for its client cadence report. Matched
DXGI refresh observations populate the separately labeled graph lane;
independent-flip events from composition populate display-event timing
and present-timing diagnostics.
Readiness prediction independently adapts padding in both directions. Composition-frame statistics also lack a verified frame
display instant, so the same estimator covers periods without independent-flip
events. This lower-confidence timing remains internal telemetry; it does not
claim native display coverage or learn display-service latency from it.
Desktop Wayland presentation events remain eligible for measurement. On
Gamescope the capture HUD treats WSI pixel-out predictions as estimates even
when a driver returns a target in an actual-present field.

`MOONLIGHT_VRR_ALIGN=1` adds observation-only raster probes around Present.
The independent protection guard can record a before-only sample with alignment
off. Such samples require matching protection-query and native Present brackets;
replay accepts that provenance without relaxing the paired alignment contract.
DisplayConfig signal geometry and QPC correlation support phase modeling.
`D3DKMTGetScanLine()` reports raster position around a CPU observation; it does
not establish when a queued flip became visible. Cloned/ambiguous display paths
must not be silently treated as an exact calibration match.

Software timing, tearing permission, and modeled active-scanout exposure do not
confirm an optical tear or its absence. External display measurement is needed
for that claim.

### 10.4 Composition presentation and display timing

A VRR display session uses Composition for a stream below the display refresh,
as it did before fixed refresh shared the buffer (`MOONLIGHT_VRR_COMPOSITION=1`
forces it). Otherwise Windows D3D11 uses Composition when Ultra Low Latency is
selected and the surface supports the presentation manager and independent
flip, at full and below-refresh rates. V-Sync off takes precedence when DXGI
can present immediately. `MOONLIGHT_VRR_COMPOSITION=0` keeps the DXGI path for
diagnostics. Startup logs identify the selected presenter and any setup fallback.

The renderer checks the actual OS version using `RtlGetVersion` (including
revision 194 on build 22000), loads `CreatePresentationFactory` dynamically,
and requires `IsPresentationSupportedWithIndependentFlip()`. OS version alone
is insufficient. The render device uses BGRA support and disables internal
threading optimizations as required by this API; an unsupported device retries
with the original DXGI device flags. Setup failure retains the DXGI path.
Qualified playback provisions the HWND swapchain for waitable DXGI fallback.
Only active DXGI playback acquires its queue permit. Composition submits the
ready image for the controller's deadline, then the worker holds the next
dequeue until that deadline. This permits one future target at a time without
adding a refresh to the current frame.
System-relative presentation time is QPC scaled to 100 ns with the actual QPC
frequency, a conversion documented in Microsoft's [Composition Swapchain timing guidance](https://learn.microsoft.com/en-us/windows/win32/comp_swapchain/comp-swapchain-examples#present-queue-and-timing).
The presenter uses the same reference clock to interpret independent-flip
feedback. Commit `a5500a26` adopted this reference after interrupt time
produced estimated-only timing on the client.

`D3D11CompositionPresenter` owns five displayable textures, a presentation
manager/surface, and a DirectComposition visual bound to the streaming window.
Initial allocation and each resize explicitly set the surface source rectangle
to the full buffer; omitting this leaves successful submissions with no image.
The same shaders, overlays, colorspace, GPU-ready fence, and pacing deadline
are used. Buffer acquisition checks availability without waiting and returns
`S_FALSE` when all five buffers remain unavailable. Scheduled submission preserves
accepted predecessors and translates the worker's future display deadline into
QPC-derived 100 ns presentation time using a fresh clock bracket. Elapsed
deadlines request immediate presentation, without adding a period to hide
lateness. The legacy immediate overload remains available for probes.
`MOONLIGHT_VRR_COMPOSITION_EARLY_ENQUEUE=1` enables the A/B experiment on
the Composition path with Vulkan PyroWave decoding or separate D3D11VA
decode and render devices. PyroWave's decode and surface-reuse fences cross
the Vulkan/D3D11 boundary even though the D3D11 handles alias. The experiment
keeps the controller's target calculation and the decode-to-render dependency.
The renderer signals and flushes the output fence, sends the same controller
target to the presentation manager, then verifies completion before releasing
its ownership of the decoder input. The native call timestamps exclude that
post-enqueue wait. Resize and cancellation still drain pending rendering.
The ChaseShare Composition A/B launcher forces Composition for all options
and tags the capture names by mode. The default waits for the fence before
enqueue. Use the fresh capture's matched display intervals and latency to
evaluate whether moving this wait helps live playback.
The launcher's third option keeps early enqueue and sets
`MOONLIGHT_VRR_COMPOSITION_OVERLAP_SETUP=1`. With PyroWave at 120 FPS on a
120 Hz display, the pacing worker binds video geometry, shader and color
conversion state while the decode fence is pending. The renderer holds its
presentation mutex only during setup. It keys the bindings to the frame's
decode fence and invalidates them after use, resize or cancellation. Buffer
acquisition, the GPU-side fence wait, texture reads, CPU decode observation,
target calculation and frame-drop rules stay in their existing order.
The session log counts setup stages that started before decode completed.

Option 4 adds `MOONLIGHT_VRR_COMPOSITION_GAP_REFRESH=1` to Option 3. The
first accepted packet of the first FEC block supplies the next frame number
and RTP timestamp. During near-ceiling playback an adjacent source interval
between 1.75 and 2 display periods can wake the idle pacing worker. It checks
the last game frame's independent-flip ID and time on this output. If two
scans fit within 0.5 ms of the extrapolated RTP slot and roughly a period is still left,
it re-presents the displayed buffer with an immediate target. This puts a
refresh of the old image in the spare slot before the new image is ready.
Decoded frames take priority and receive their usual controller deadlines.
The renderer requests cancellation of an outstanding repeat before submitting
new content. Native present IDs include accepted repeats. The session log
identifies each repeat and its predecessor, and only flips of game content
enter the pacer's display feedback.
Clock correlation is retried a bounded number of times when preemption makes
the bracket unreliable; persistent uncertainty drops that frame with `S_FALSE`
instead of treating a scheduling interruption as device loss.
`ForceVSyncInterrupt`
requests prompt statistics even with hardware flip queues. Buffer storage
is not a queue-depth target; OS/driver scheduling still needs measurement.
`CancelPresentsFrom(1)` is restricted to resize/reset, window/display epoch,
suspension, and worker shutdown rather than discarding accepted predecessors
before each new present. Retiring-fence, availability, and skipped/canceled
status evidence release the ownership accounting. Queued status alone does
not release ownership or establish display. Trace rows expose cumulative skip,
cancel, and status-overflow counts plus the latest drained status ID and value.

Only independent-flip statistics with the matching surface tag, output adapter,
source ID, and increasing present ID become display events. Their 100 ns system-relative
timestamps are correlated with scaled QPC through a fresh bracket on the worker
clock, with bounded age and uncertainty. Composition statistics do not become
display events. The backend is trace value 3; DXGI flags, query results, and raw
QPC fields remain unset. The explicit `native_synchronized_presentation` flag
keeps every controller decision latched without claiming DXGI flag switching.
The independent `native_scheduled_presentation` flag enforces a display-period
deadline floor and permits early CPU enqueue. `submission_us` records actual
native enqueue; `native_target_us` records an accepted deadline, and
`scheduling_boundary_us` is their maximum for accepted work. The normal CPU
hold follows enqueue outside the renderer lock. Failed enqueue does not
reserve a future anchor. Raw clock brackets audit native deadline translation and
skipped/canceled counts distinguish acceptance from display. The raw
`native_displayed_duration_100ns` field is Windows' `GetPresentDuration()` value:
the driver-approved custom refresh duration, not measured image residency or
proof that the image remained visible for that long.

For the SPTP comparison, both buffered and adaptive D3D11 use the matched
independent-flip time minus the exact host capture converted to client time.
A newer flip retires lower IDs without a display report, including skipped
or canceled presents. Earlier verified flips still awaiting capture metadata
remain eligible for up to one second from submission. A queued status, target,
gap refresh or DXGI refresh reference contributes no latency sample. Without
verified matches the active Composition row reads `N/A`. The existing latency
row keeps its own clock and sample window.

An independent flip can precede its target. Before the next scheduling decision
the worker can read the last content ID's matched display timestamp without
consuming its feedback. Only normal feedback contributes to the score.
Three matched flips more than 1 ms early qualify a bounded pre-enqueue wait
near refresh. The worker sleeps outside the renderer lock, checks for lifecycle
changes, then the presenter spends only the remainder of the fine wait after
buffer setup. The wait expires with stale evidence, a clock reset or a full
frame of decoder backlog. Continued early flips can tighten submission spacing.
Session-policy replay resolves the current composition capabilities, but
cannot predict native service timing
under a changed queue model. D3D11 calibration identity includes
`native-scheduled=1` so old scheduling history is not silently reused.
Resize replaces
buffers; display changes recreate the renderer and its output identity.

`compositionprobe --run` is an optional fullscreen Windows hardware diagnostic
for independent-flip coverage and submission-to-display latency. Its immediate
mode uses the original one-refresh service check. Passing `--lead-us N` uses
the production scheduled call and reports actual CPU enqueue lead, OS-reported
target error, and adjacent display interval jerk. Scheduled runs use the
matched independent-flip coverage check as their exit gate, since
submission-to-display latency includes the intentionally queued lead. Compare
different leads at the same synthetic cadence, with the skip, cancellation,
and composition statistics counts beside the target and interval metrics.
The probe's `--decode-setup serial` and `--decode-setup overlap` modes use
the same fixed target schedule and a second D3D11 device that fills a shared
texture on a timed producer thread. The serial arm waits on the CPU before
acquiring the render target and recording commands. The overlap arm records
and flushes those commands while the producer fence can still be pending.
Both queue a GPU wait before copying the shared source, and the consumer fence
must retire the copy before the producer may reuse the texture. The probe
reports signed CPU enqueue lead and how often a render batch was flushed with
decode still pending. This isolates the overlap opportunity using a synthetic
source and a copy in place of the live video decoder and shaders.
`--decode-setup queued` also submits the scheduled present before the CPU
waits on the consumer fence. Microsoft's [present lifecycle documentation](https://learn.microsoft.com/en-us/windows/win32/comp_swapchain/comp-swapchain#lifecycle-of-a-present)
states that drawing issued before the present must finish before that
present becomes eligible for display. The probe checks whether the call
returned successfully while its render fence was pending, then waits
before recycling the shared source. This arm exercises that native
contract independently of live worker scheduling and source ownership.
These measurements describe OS behavior. The 2026-10-04 native
ALLYTWO probe confirmed independent-flip coverage with no rejected timestamps
or unavailable buffers. At 116 FPS/120 Hz, steady-state coverage was 464/465,
submission-to-display p50 was 7.057 ms and p99 was 15.968 ms. Its strict
below-one-refresh p99 gate failed (exit 2); native capability does not guarantee
sub-refresh latency or live VRR cadence. The 60 FPS probe also failed that gate.
These are synthetic presenter observations, not gameplay or optical validation.

Windows integration validation for this update: the incremental application
build and diagnostics build pass. All six required VRR suites, DXGI call-boundary
and presentation-clock suites pass. The overlay check passes on retry after a
stats-only asynchronous assertion in the unchanged fixture. The new composition
worker fixture populates 22 matched display intervals for 24 submissions and
passed exact replay under the then-current schema-5 tool; fresh schema-6 captures are required now. The newest
completed capture in the canonical trace roots (`20260926-131302-979`) remains
exploratory: old and new replay both exit 3 with identical fidelity results
(6,622 exact targets and tear classifications, 6,621 exact submissions). This
change has not been validated in a new live gameplay stream.

### 10.5 FSR Frame Smoothing

On Windows, **Settings → FSR Frame Smoothing** is independent of Frame Pacing,
off by default and read at the next connection. Allow an extra frame of
latency. This port of Moonlight 7 core-repair 0.3.6 and Core VRR 1.6.2
(M7 commit `6bcc2c8`)
uses the existing M6 worker and D3D11 Composition presenter. It requires
VRR, V-Sync and native scheduled presentation. Other paths keep their
usual behavior. The renderer advertises support only after shader setup
succeeds.

[`judderclock.h`](app/streaming/video/ffmpeg-renderers/pacer/vrr/judderclock.h)
fits the previous 12–32 original RTP timestamps, with a shorter fit for
changing rates. A stable 40–125 FPS source must have at least 10% of
a display interval of headroom (up to 109 FPS at 120 Hz). A 60 FPS game in a 116 FPS
stream can qualify, while actual 116 FPS playback stays on ordinary VRR.
Packet completion and decode service estimate readiness in the worker's
`LiGetMicroseconds` clock. Gaps, lost continuity, transfer changes and
restarts discard history. The controller accepts at most one future slot
per frame. A short clean history lets the clock recover after a stall.
The worker limits added waits against a 25 ms frame age budget. A full
queued interval cancels the hold. Only matched early display events can
authorize an advance near a missed flip. Ordinary VRR resumes from the
last handoff when repair ends.

The VRR interval tolerance gates motion correction. The
[video shader](app/streaming/video/ffmpeg-renderers/fsr/video.hlsl) uses
a video motion field and the [AMD FSR 3 interpolation pass](https://github.com/GPUOpen-LibrariesAndSDKs/FidelityFX-SDK/blob/7539ae8b6568ad29ed78a753404351daf3b5cca7/Kits/FidelityFX/framegeneration/fsr3/include/gpu/frameinterpolation/ffx_frameinterpolation.h)
for late pictures. Early ones can project forward by up to a quarter of
the observed motion. Both references are real pre-overlay pictures.
Missing references, packet loss, extreme phases and less than 2 ms of
remaining time (4 ms above 1080p) skip correction. If preparation skips
a planned correction, the worker replans using the original RTP phase
so the next interval starts from the motion actually shown. No additional frame
is presented. Fast motion and game UI can show artifacts.

The optional trace columns `fsr_target_us`, `fsr_period_us` and
`fsr_reconstructed` distinguish accepted schedules from reconstruction
dispatches. A target with zero period records the transition to ordinary
VRR. A dispatch may leave individual pixels untouched. Reconstructed
pictures omit the capture timestamp. Replay consumes recorded slots and
cannot infer new GPU costs or physical display timing. The Windows
`tst_fsr` test reads back 8-bit and 10-bit WARP output. The controller and
worker suites cover interval scoring, late submissions and skipped passes.

On Linux, the same preference is available for PyroWave. Vulkan playback
with V-Sync and the native presenter uses the [video shader](app/streaming/video/ffmpeg-renderers/fsr/vulkan.glsl)
through a libplacebo RGB hook. It searches the two original luma planes
at tile resolution, checks the projected colors, then samples the shared
planes with the input YUV matrix before output color mapping and overlays.
The worker retains one original decoder slot during steady playback. A gap,
suspension, transfer change or incompatible geometry prevents reuse.
The optional ahead-of-schedule preparation thread skips these frames because
it cannot yet know the correction phase.

When the compositor owns cadence, refresh is fixed, the stream matches
refresh or there is no native target, the shader can adjust motion while the
ordinary worker retains its deadlines. These frames can have
`fsr_reconstructed` with no FSR target. Timed VRR below refresh uses the
scheduled repair clock and retains its original-picture fallback. The
Linux `tst_vulkanrepair` test reads back a PQ pan, a cut and discontinuities.

## 11. Other presentation paths

The shared presenter interface separates support checks, decode-boundary
capture/readiness, preparation, adaptive presentation, cancellation, and feedback.
Its implementations can have different acquisition and cancellation semantics.
Completion feedback may be available during preparation, deferred until the
native-present boundary, or unavailable when the backend instead retains source
ownership asynchronously. The worker treats those cases explicitly.
Do not transfer D3D11 fence or Present assumptions directly to Vulkan.

### macOS sample layer presentation

On macOS 14.4 and newer, builds with a compatible SDK ask
`AVSampleBufferVideoRenderer` for the currently displayed buffer before the
next enqueue. A short history associates pixel identities with submissions
without retaining decoder surfaces. Two different matching observations
bracket an image change between the prior read (or submission, if later) and
the current read. Repeated observations of an old image move the lower bound
forward. Slow reads are rejected, and two over 500 µs disable further lookups.

When layer identity is unavailable, a screen-specific `CVDisplayLink` supplies
the refresh target and period. The renderer brackets the host clock read
after enqueueing on a ready layer. The latest candidate before the target can
be modeled on that refresh or one refresh later. A visible, ready layer
without a usable target can still use the session's fixed-refresh scenario.
A missing screen or a layer reporting backpressure prevents that prediction.
The observer never adds a V-Sync wait when V-Sync is off. Neither path
proves panel emission.

### macOS Metal presentation

On buffered Metal with an active `CAMetalDisplayLink`, the HUD reads the
[per-drawable presentation target](https://developer.apple.com/documentation/quartzcore/cametaldisplaylink/update)
from `targetPresentationTimestamp`. The separate `targetTimestamp` is the
render deadline. A missed deadline, invalid target or Core Animation clock
read spanning over 500 µs rejects the prediction. The presented handler's
matched `presentedTime` takes precedence. The adaptive Metal worker does
not start another display link to obtain predictions. It uses matched
drawable reports or recent timing history when available.

For the SPTP comparison, [VTMetalRenderer](app/streaming/video/ffmpeg-renderers/vt_metal.mm)
uses only a matched drawable's `presentedTime`. Buffered playback records the
frame identity and submission serial before command-buffer commit. Its
presented handler reports that serial through the original history epoch.
Adaptive playback associates each new serial with its own frame and reports
the latest completed drawable separately. Repeated reports count once.
If multiple callbacks arrive between adaptive submissions, only the newest
serial is observed. Skipped reports, DisplayLink targets and estimated
refresh times never complete an SPTP sample. The tracker retries late host
metadata on feedback and stats reads independently of the legacy HUD.

An Auto VideoToolbox renderer request uses `VTMetalRenderer` when either VRR
playback or the matching startup renderer probe is requested. The probe does
not start adaptive presentation; it keeps color-range/HDR negotiation aligned
with the playback renderer. The native display helper qualifies both continuous
Adaptive-Sync ranges and discrete ProMotion ranges on macOS 12 or newer. A
requested checkbox, the 120 Hz maximum, or the existence of a Metal device
alone cannot establish a variable-refresh range. Playback also requires native
Cocoa fullscreen; a windowed or older borderless path falls back to fixed pacing.

Active Metal VRR uses a persistent `CAMetalLayer` with
`displaySyncEnabled=YES`, three drawable slots, and drawable acquisition timeout
enabled. `CAMetalDisplayLink` is bypassed only while the shared VRR worker owns
cadence. A synchronized layer can retain both its displayed drawable and a
submitted successor; the third resource lets early preparation proceed without
waiting for the compositor to retire either. The worker still prepares one
image at a time and submits at its existing target, with no additional playout
queue. Startup logging records drawable dimensions, bounds, count, and
transaction mode alongside the native display range.
Preparation acquires a drawable, encodes the existing video/color
conversion and overlays, commits the render command buffer, then observes its
completion with a 50 ms CPU wait bound. Acquisition is a separately measured
native backpressure cost; that 50 ms bound applies to command completion, not
the entire preparation call. Failed rendering or a timed-out wait requests
renderer recovery rather than submitting an incomplete image.

Each render command retains its source `AVFrame` and any CoreVideo texture-cache
wrappers until its GPU completion callback. Those references remain valid even
if the bounded wait fails and the worker/renderer is torn down. Successful
completion permits the worker to release its source before the target hold;
the prepared drawable remains owned until presentation or cancellation.
Cancellation releases an already-rendered drawable without a native submit.

At the worker's target, `presentAdaptive()` calls
`presentAfterMinimumDuration:` with the screen's native minimum refresh
interval. This constrains the previous drawable's visible duration; it is not
an added sleep or source frame period. Every VRR drawable is synchronized, so
Metal advertises native protected-slot support without switching modes for the
controller's per-frame latch request. On fixed fallback the layer returns to the
session's V-sync setting and three drawable slots, and the existing fixed
presentation/display-link path remains available. An active display change
requires renderer recreation even if both screens have the same maximum Hz,
because the native interval range and drawable epoch can differ.
Readiness calibration identity snapshots the Metal device registry ID, stable
CoreGraphics display UUID, and native minimum/maximum/granularity during main-
thread initialization. The worker therefore does not touch AppKit while using
or saving calibration history.

Metal is native backend value 4. Submission IDs are local increasing serials.
The native method returns void, so result 0 denotes accepted submission, not
proof the compositor showed the drawable. DXGI query results, tearing flags,
adapter snapshots, fence values and raw QPC fields remain unavailable. GPU-ready
fields describe the CPU-observed command-completion bracket, not an exact GPU
execution timestamp.

`addPresentedHandler:` obtains the drawable's OS-reported `presentedTime`.
A nonpositive time supplies no event. A fresh `CACurrentMediaTime()` reference
is sampled inside a `LiGetMicroseconds()` bracket; the shared clock translator
rejects future events, events older than 100 ms, and brackets wider than 500 us.
Callbacks retain only shared observation state, never a renderer pointer or
decoder surface. A later submit can report a previous serial's `DisplayEvent`
with correlation uncertainty. Shared diagnostics match that identity and keep
missing events as gaps; requested latch transitions do not reset Metal's fixed
native presentation mode. This is compositor evidence, not optical confirmation
of panel cadence, tearing, or end-to-end latency.

First external-display investigation (2026-10-04): clean-close capture
`20261004-222950-425-c89ef903-1755-412c-bf82-cf0abaaea792/Moonlight.vrrtrace`
(SHA-256 `415d1cb8f8914cafa4c3b05d4ebc7d784fd0289dc4babe1d3d76312716baee19`)
requested 4K90 PyroWave 4:4:4 10-bit on the LG TV's advertised 40-120 Hz range.
The log reported 90.19 incoming FPS, 71.02 rendered FPS, and 21.05% client pacing
drops. Recorded drawable acquisition averaged 9.01 ms, versus 1.45 ms rendering;
native display intervals were predominantly 16.67 ms. Trace sequence/footer
integrity passes and all controller targets and submissions replay exactly,
but five queue-depth semantic errors reject the strict baseline gate. This is
recorded execution evidence, not strict counterfactual A/B proof.

A host-free 600-frame native smoke at 90 FPS on the same display reproduced
401 submissions and 199 drops with two resources. Three resources produced
600 submissions and zero drops and passed exact replay. The observed display
intervals still alternated around 8.33/16.67 ms; successful submission throughput
must not be described as adaptive display-cadence success. The constant-rate
`check_metal_cadence.py` hardware gate independently checks matched OS display
events and rejects that result. The user confirmed that macOS and the TV are
already in VRR mode; asking to enable VRR again does not resolve this failure.

Follow-up native experiments explicitly requested 90 FPS through a
`CADisplayLink`, and separately passed the controller's fitted 11.111 ms source
period to `presentAfterMinimumDuration:`. Neither produced uniform 90 Hz OS
presentation events. The fitted-period run submitted all 600 frames, matched
99.65% of steady display events, but only 0.35% of consecutive intervals were
within 500 us of the requested period; acquisition rose to 4.63 ms on average.
Both experiments were reverted. A standalone Cocoa/Metal control using
`CAMetalDisplayLink`, a 90 FPS preferred range, and its supplied drawables also
received predominantly 120 Hz callbacks. A display-link preference is a
best-effort request, not proof of adaptive scanout, and its drawables reject
`presentAfterMinimumDuration:`; mixing the two APIs throws a native exception.
These experiments do not establish the root cause or justify a new production
timing policy. The remaining investigation is native presentation eligibility,
including direct versus composited presentation; optical panel validation also
remains outstanding. The resource correction must not be presented as a VRR fix.

Continuation on 2026-10-04 separated environmental throttling from native cadence.
The user observed the TV's numerical refresh rate vary toward 90 Hz in the native
control. The Metal HUD then exposed Low Power Mode, composited presentation, and
about 60 presented FPS during a 90 FPS request; the control's display events were
predominantly 16.67 ms. The user changed AC power mode to Automatic. A fullscreen
settle and a focus check were also necessary: an earlier unsettled smoke dropped
245 of 900 frames and cannot establish steady fullscreen performance.

With Automatic power, fullscreen settled, and no focus loss, the production
presenter submitted all 900 frames with zero drops and passed exact replay.
Recorded display intervals were distributed around 11.11 ms rather than a fixed
120 Hz grid. The strict constant-cadence gate still failed: 44.71% of consecutive
events were within 500 us, with 2.111 ms p95 interval error. Passing the fitted
source period to Metal also submitted all 900 frames but yielded similar cadence
(47.97%, 2.249 ms p95); that experiment was reverted. Neither gate failure alone
proves VRR is inactive, nor does zero-drop throughput prove uniform scanout.
Optical validation and an end-to-end stream remain separate from this smoke.

Initialization now logs Low Power Mode and warns when it is enabled. The advertised
`NSScreen` range remains a capability snapshot, not proof that the current power
policy permits the requested presentation rate. The native smoke logs fullscreen,
activation, focus, and power state, waits for fullscreen to settle before the
worker run, and rejects focus loss during frame delivery.

### Linux Vulkan presentation

Linux package capabilities must be qualified independently of launch/version.
The daily.183 AppImage disabled Moonlight Wayland, lacked matching Qt Wayland
plugins, and built SDL without its Wayland backend; its X11 launch test did not
qualify native feedback or HDR. The corrected packaging candidate enables all
three layers, keeps DRM/EGLFS renderer policy separate, and uses host libwayland
with host Mesa/EGL to avoid an older bundled client library hiding host symbols.
AMDGPU stable-pstate capability detection accepts distribution header layouts
while retaining required ioctl operations and the existing stream-scoped hold.
Package gates inspect actual SDL drivers, Qt plugins, feedback/HDR code and GPU
capability; isolated feedback tests and private headless Wayland startup complement
the existing X11 smoke test. They do not establish hardware HDR surface negotiation,
physical VRR, GPU state changes or calibration quality. Matched Deck runtime
validation remains required; backend/present-mode calibration caches are preserved
and must not be cross-seeded from Immediate into Mailbox.

Linux prefers the Vulkan frontend for an eligible display. A VRR display with
V-Sync keeps the selection it had before fixed refresh shared the buffer:
Immediate first on Gamescope and X11/KMSDRM, Mailbox on desktop Wayland, then
Gamescope's Mailbox experiment or WSI FIFO. Such a presenter is synchronized
only when natively scheduled. With V-Sync off, the surface first tries
Immediate and then FIFO Relaxed. For fixed-refresh V-Sync, desktop surfaces
prefer Mailbox when available, Gamescope uses Mailbox or its compatible FIFO
path, and every latching mode is treated as synchronized. An unsupported native route still
uses the shared buffer with the ordinary Vulkan swapchain.

Ultra Low Latency probes a timed FIFO swapchain on Gamescope WSI or desktop
Wayland. Desktop Wayland also requires per-surface compositor feedback for
frame admission. A supported tearing mode takes precedence. Failure to qualify
leaves the negotiated FPS intact.

The same timed FIFO presenter can be requested independently for experiments
with `MOONLIGHT_VRR_VULKAN_SCHEDULED=1`. It requires headers with `VK_EXT_present_timing`, enabled device
features, and absolute timing and pixel-out feedback on the streaming surface.
The shipped SteamOS 3.10.1 Gamescope layer exposes these on its Xwayland-bypass
route. Plasma Wayland with Mesa requires the FIFO and commit-timing protocols.
KWin 6.8.2 requires `KWIN_WAYLAND_SUPPORT_COMMIT_TIMING_V1=1` in the compositor
environment before starting the desktop session; setting it on Moonlight alone
does not enable the compositor protocol. SteamOS 3.10 is not by itself proof
that desktop presentation qualifies. The extension and surface features are
queried at runtime.
The Flatpak pins the same Vulkan headers as its libplacebo build and checks
the shipped renderer for scheduled FIFO. On SteamOS 3.10.x its x86-64 launcher
tests whether the host Gamescope layer loads inside the sandbox. A successful
probe puts Moonlight's manifest ahead of runtime extensions so Vulkan uses the host layer.
If the layer needs the host C++ runtime and the retry succeeds, the launcher
preloads that library for Moonlight. An explicit implicit-layer search path
takes precedence.

The Vulkan dispatch bridge adds present IDs and absolute targets to libplacebo's
existing swapchain operations and keeps its render-complete semaphore. The
Wayland path attaches a frame callback and presentation feedback to the same
surface commit. KWin sends the callback when it paints that commit, allowing the
next frame to reach FIFO before the previous frame's hardware presentation
feedback. Admission allows one commit waiting for paint. Three timing records
cover that commit and two already painted frames in KWin's display pipeline.
Completed and discarded records retire by present ID in a single batch. The
Gamescope path admits one present until its matching terminal timing record.
SteamOS 3.10.1 reports the commit latch and predicted scanout in that record.
The capture HUD can use the pixel-out estimate after matching the native
present ID, stage, domain ID and domain generation. The conversion samples
the swapchain's stage-local, monotonic or raw monotonic clock. For the
GOOGLE timing extension, an early report within 100 ms of submission can
enter the HUD after warmup. Predictions ahead of the poll are counted only
after their timestamps pass. These paths also support the local
decoder-to-display span without host capture timestamps. The timing graph
and display interval score accept measured events only.

macOS Vulkan uses the buffered libplacebo presenter. On an SPTP session,
the observer requests `VK_GOOGLE_display_timing` when available and attaches
a nonzero token with `desiredPresentTime = 0`. It polls after accepted presents,
matches each result by token, and clears pending reports on swapchain or
output changes. The observer never schedules a presentation or asks Metal
for another drawable.

[MoltenVK 1.4.2](https://github.com/KhronosGroup/MoltenVK/blob/v1.4.2/MoltenVK/MoltenVK/GPUObjects/MVKImage.mm#L1550-L1584)
normally reports the drawable's Core Animation `presentedTime` in nanoseconds.
It substitutes a runtime timestamp for a zero value without marking the
substitution in [swapchain history](https://github.com/KhronosGroup/MoltenVK/blob/v1.4.2/MoltenVK/MoltenVK/GPUObjects/MVKSwapchain.mm#L234-L249).
The HUD therefore labels these results **MoltenVK est.** and accounts for
them separately from native Metal events and Gamescope predictions. A fresh
`CACurrentMediaTime()` sample uses the native Metal clock translation limits.
Future, pre-submission, stale and unmatched reports are rejected. Both
capture clocks can use the same matched estimate.

Windows Vulkan uses the buffered presenter. For sessions requesting frame
timing, [plvk.cpp](app/streaming/video/ffmpeg-renderers/plvk.cpp) logs
`Vulkan SPTP` with the selected adapter, driver and extension revisions.
It requires `VK_EXT_present_timing` revision 3 or later, `VK_KHR_present_id2`,
`VK_KHR_calibrated_timestamps`, enabled timing and ID features and surface
support for IDs and first-pixel-out queries. The Windows build uses the
vendored Khronos headers. The existing Intel Vulkan Video selection guard
and Windows VRR fallback remain in effect.

[VulkanTiming](app/streaming/video/ffmpeg-renderers/vulkantiming.cpp) requests
first pixel out with a zero target and leaves the selected present mode alone.
Full timing queues and existing timing or ID chains pass through untagged.
After submission the observer polls up to three outstanding queries. A completed
nonzero timestamp must match an accepted present ID, stage and clock domain.
It correlates the swapchain's stage-local nanoseconds with `LiGetMicroseconds()`
using `vkGetCalibratedTimestampsKHR`. It rejects future and pre-submit times,
reports over 100 ms old, submit-to-output times over 100 ms and correlation
uncertainty above 500 µs. A domain change invalidates outstanding samples
and triggers a fresh domain query after draining. Both capture rows can use
the same driver-reported output event. This marks data leaving the presentation
engine for display hardware. Panel response is outside the measurement.
The first matched timestamp is logged separately from device support.
Without valid reports the SPTP row stays absent. Neither present waits nor
CPU submission times stand in for display events.

Both buffered and adaptive Vulkan use the existing presentation history lock
to correlate accepted submission IDs with later reports. The SPTP tracker
holds up to 512 pending IDs for one second. It uses the original frame number
and RTP timestamp carried through FFmpeg packet metadata or synchronous
PyroWave output. Reconstructed frames have no capture identity. On feedback
and stats reads, the tracker retries `LiGetFrameCaptureTimeUs()` until it gets
`FRAME_TIMING_EXACT`. Exact describes the host entry, not clock accuracy.
Only a matching, non-nested OS event, an elapsed Gamescope estimate or a
validated MoltenVK estimate can complete a Vulkan sample. Each has its own sum and count. Submission-only timing,
RTP extrapolation, missing identities and discarded commits contribute no
samples. Display epoch changes and SPTP resets invalidate pending matches.
This observer does not change controller input, trace data or presentation
deadlines.

Gamescope in Ultra Low Latency mode or at full refresh bounds its completion polling to 125 µs sleeps around
the expected return, based on the previous retirement and the display period.
Outside that window it can sleep up to 1 ms. Only a matching record opens the slot.

Linux PyroWave playback requires a shared Vulkan device. An incompatible
device fails the codec probe so negotiation can select a standard codec.
Readback remains available to standalone diagnostics. At full refresh with
compositor-paced FIFO, PyroWave renders directly to the admitted swapchain
image, saving the full-size staging blit. Fixed-refresh Wayland retains its
deferred target when Ultra Low Latency permits preparation before admission.
The decode timeline and source retirement checks still apply.

At full refresh on Wayland and Gamescope, and with Ultra Low Latency
on Gamescope, FIFO sets the cadence and commits are
eligible for the next repaint. The worker prepares immediately and keeps frames
through software phase corrections. On Gamescope, after the first submission,
a prepared frame with continuous RTP timing can wait for its buffered source
deadline. The worker deducts the previous call's time to enqueue. The controller's
buffer remains effective when the source slows below the display refresh rate.
Late frames proceed immediately.
Wayland's frame-callback path submits as soon as the image is ready and
the compositor admits it. At full refresh, qualified Ultra Low Latency can
claim and prepare one frame in an offscreen target while the previous commit
waits for paint. Swapchain acquisition and submission still wait for admission.
Without a valid offscreen target, admission precedes frame selection.
On fixed refresh the compositor-paced Wayland controller omits software phase
retiming because this path commits for the next available repaint (section
9.1); a VRR display keeps its smoothing preference, and the offscreen
preparation and socket wake apply only to fixed refresh. Its adaptive input
buffer and native feedback remain active. Socket readability can wake a
bounded admission wait early. SDL may consume the socket first, so the
renderer still checks its private queue after the timeout.
Gamescope uses a zero target and still tracks the present ID. Mesa Wayland uses
an immediately eligible timestamp because a zero target would make Mesa
extrapolate the refresh timing.
In below-refresh experiments with Ultra Low Latency disabled, the worker assigns explicit display deadlines. A late
Wayland frame also requests an immediately eligible timestamp. Both paths
keep the newest unclaimed decoded frame in a one-frame handoff. Timed
acquisition has a bounded wait. Losing completion feedback requests a renderer
reset to worker-paced mode for that window. Calibration distinguishes
Gamescope refresh pacing, Wayland refresh pacing, and deadline-paced playback.

The startup decoder probe that asks the host for a color range must use that
same Linux Vulkan preference without activating VRR presentation.
`chooseDecoder()` still forbids `enableVrr` in test-only mode; the probe passes
`preferVrrRenderer` from the session VRR snapshot instead. Otherwise an EGL
probe can request limited-range video while VRR playback interprets it as full
range, which washes out SDR. Vulkan's AMF AV1 full-range mapping override
applies only when the negotiated stream range is full. HDR remains gated on the
client's Enable HDR preference; VRR does not advertise 10-bit formats by itself.

For VAAPI hardware frames, the worker performs the explicit `vaSyncSurface()`
readiness check once and records its CPU wait. Preparation no longer repeats that
explicit synchronization; libplacebo's `AV_HWFRAME_MAP_READ` import still
validates/maps the dependency. A failed explicit VA sync disables the adaptive
path and requests renderer recovery before preparation can import or read the
surface. This removes redundant CPU serialization without treating decoder
output as proof of GPU completion.

Hardware Vulkan preparation retains the mapped `pl_frame`, including libplacebo's
AVFrame reference and imported source textures, until their GPU reads finish.
Retained hardware output is submitted asynchronously in every presentation mode:
libplacebo transitions the output image, signals a render-complete semaphore, and supplies it to
`vkQueuePresentKHR`. CPU completion is not required for this handoff. Preparation,
presentation and cancellation retire idle source mappings and preparation reports
`sourceFrameReusable=true` only when no retained mapping remains. This releases
the worker's surface before the target hold without recycling external decoder
memory while Vulkan reads it. Cancellation and failure can leave mappings pending;
they remain owned until idle or healthy-GPU teardown finishes them.

The first asynchronous output-wait bypass was withdrawn after the 2026-09-19 23:54:19
clean capture: 117.67 incoming FPS, 85.29 rendered FPS, 27.52% client drops and
zero network drops. Concurrent Vibeshine capture was reported to cause a hard
stall. Restoring the barrier did not establish the cause. The subsequent trace
proved decode-wait discard starvation, corrected in `78b99f1c`. The 00:30:01
launch then produced 76.11% client timing / 100.23 rendered FPS at 301.5 Mbps,
versus 99.67% / 117.37 FPS at 57 Mbps, both Smooth without concurrent capture.
After 20 seconds from the first arrival, high-bitrate presented frames averaged 9.559 ms of serial
decode-wait + preparation + submission service against an 8.333 ms period.

The updated path pairs asynchronous retained-hardware output and the corrected stale
policy with preparation on arrival. It retains up to four source mappings to
prevent capacity stalls, applies bounded retirement backpressure before acquiring another swapchain image, and
never calls an unavailable output-completion sample a zero-duration completion.
Immediate presentation omits that CPU completion check
when the source mapping is retained. GPU-delayed flips may still bunch despite
correctly spaced CPU submissions. Software and unretained imports keep the 50 ms / 100,000-observation output-poll bound.
D3D11 fence/event fields remain unset on Vulkan rows. Windows explicitly flushes the decoder context
after signaling its cross-device boundary, so dispatch does not depend on a later input frame.

The selected adaptive mode remains immutable for the lifetime of one persistent
swapchain. Per-frame controller requests never destroy or recreate that chain.
Persistent Mailbox provides synchronized, stale-image-replacing presentation,
so it advertises protected latch support without a native mode change or the
controller's redundant software spacing floor. Immediate and the FIFO fallback
space submissions by at least one display period. VRR18 tracks how much delay
the extra base guard would accumulate between consecutive RTP frames. Longer
source intervals repay that delay. Once it reaches one display period, the
controller limits the base guard to the spare time in the fitted source cadence.
A measured spacing deficit can still raise the guard. Older captures replay with
their original base guard. Explicit historical
revision 2 adds a 225 us entry margin to that floor; current revision 1 does not.
That historical extra spacing can reduce sustainable throughput near native refresh;
worker stale-frame replacement remains responsible for bounded backlog.
It does not turn Immediate into a tear-free native presentation mode.
A FIFO-only compatibility path likewise does not advertise
adaptive latch support because it may accumulate queued frames. Actual resize,
reset, or fallback can recreate the swapchain and restores the cached
colorspace/HDR hint before the next acquisition. Deterministic tests do not
establish compositor or physical scanout behavior.

Gamescope WSI's FIFO compatibility exception is used when Immediate is unavailable
and the Mailbox experiment is disabled or Mailbox is unavailable. Although the WSI layer sends Mailbox to the underlying
driver, it forwards the application's original present mode to Gamescope, which
implements FIFO commit scheduling itself. Selecting Mailbox explicitly avoids
that FIFO policy. Steam's frame
limiter can still override a request to FIFO. Native presentation here remains
compositor-owned, and submission success is not physical scanout feedback.
See [SteamOS VRR investigation](docs/steamos-vrr.md) for source evidence and the
reversible composition test for performance-overlay-dependent stutter.
Unsupported renderer combinations
fall back to fixed pacing. Windows Vulkan remains rejected for VRR, and macOS
VRR uses the native Metal path above rather than Vulkan swapchain mode switching.
DRM VRR properties, compositor policy,
and physical scanout evidence remain separate from the client's mode request.

Gamescope timing rejection counters are cumulative across swapchain resets and
logged at renderer teardown. They distinguish empty queries, returned and emitted
records, unmatched IDs, timestamps before submission or in the future, stale or
invalid timestamps, clock-correlation failures, and skipped warmup. They do not
relax validation or change pacing. Sparse usable feedback alone does not establish
that the compositor dropped the other frames. The installed Gamescope 3.16.23.5
source supplies its scheduled vblank target as `actualPresentTime`; these records
must not be treated as an independent physical scanout measurement.

On Vulkan the worker presents newly received frames and waits for queue activity
when empty. The display handles low-frame-rate compensation. The Windows
Composition experiment in section 10.4 can explicitly refresh the displayed
image during an eligible near-ceiling interval.
Historical `gap_fills_before` and `gap_fill_last_us` CSV columns remain reserved
and zero-valued to preserve trace compatibility.

#### KWin scanout guard (2026-10-11)

On Plasma Wayland, a fullscreen stream's handoff-to-screen latency
(`latch_time_us - presenter_submission_time_us`) has a floor of about 1.4 ms
with direct scanout and about 6 ms when KWin composites. KWin 6.4.3 never sets
the presentation ZERO_COPY flag, so that floor is the evidence. A TV hotplug
left two KWin states that composite every frame until something resets them:

- A short animation effect (`fadingpopups`) stayed active forever. Its
  timeline only advances when its window is painted, and any active effect that
  does not opt out blocks direct scanout on every output.
- The atomic test that moves the HDR gamma 2.2 to PQ conversion into the CRTC
  `GAMMA_LUT` failed, so KWin fell back to a shadow buffer: an extra 4K GPU pass
  per frame that delayed PyroWave 4K 4:4:4 decode (decode wait p50 3.7 ms
  -> 8 ms, about 20% client pacing drops).

`streaming/kwinscanoutguard.cpp` runs on its own thread while a stream is
active. Every 2 s while fullscreen it reads KWin's `activeEffects` over D-Bus
and reloads a short animation effect active for 6 s, at most three times per
effect. KMS checks identify active HDR connectors with no CRTC `GAMMA_LUT`;
that can indicate hardware-color fallback. Recovery requires two consistent
fullscreen observations at least 2 s apart and consumes a single attempt per
stream, including failures or uncertain replies. Intentional color-accuracy
outputs are left alone. Unknown KMS state and output hotplug reset only the
settling observation, never a consumed retry budget.

Output discovery supports legacy `kde_output_device_v2` globals through
version 16 and `kde_output_device_registry_v2` at version 21. Initial state
must include `done`; removed outputs/modes, duplicate descriptions, stale
state and configuration failures are handled without applying stale values.
Registry-based KWin receives an output-configuration apply with no setting
setters. Legacy KWin receives only the current SDR reference value, after a
freshness check; no brightness nudge or mode/HDR/VRR/calibration setter is sent.
Source-path fixtures for KWin 6.7.3 and 6.4.3 verify that an unchanged reference
creates the change set and reaches `tryKmsColorOffloading()`. The 6.7.3 apply
path adds current DPMS state even to an empty configuration. These fixtures
verify the retry entry, not GPU acceptance. A live KWin 6.7.3 test restored a
nonzero CRTC gamma LUT at the unchanged 300-nit reference; the user confirmed
correct color and no flicker. The remaining present-timing issue was not
resolved. Hardware gamma offload alone does not establish direct scanout or
correct display cadence. An accepted configuration is logged separately from
the later KMS result.

The guard links neither libwayland-client nor libdrm (the AppImage disables
both). It loads libwayland-client at runtime. A single 2 s deadline covers the
whole short-lived output-management operation, including enumeration,
freshness and reply waits. The Flatpak needs `--talk-name=org.kde.KWin` for the
effect check. The KMS check and HDR retry use the Wayland socket and `/dev/dri`.
`MOONLIGHT_KWIN_SCANOUT_GUARD=0` disables the guard. The isolated
`tests/vrr/tst_kwinscanoutguard` fixture checks registry/legacy requests,
unchanged settings, hotplug, timeouts and the one-attempt policy under sanitizers.

## 12. Audio, input, and end-to-end latency

Audio has its own UDP/RTP queue, Opus decoding callback, and renderer/device
queue. See [AudioStream.c](moonlight-common-c/moonlight-common-c/src/AudioStream.c),
[audio.cpp](app/streaming/audio/audio.cpp), and
[sdlaud.cpp](app/streaming/audio/renderers/sdlaud.cpp).
Audio packet duration controls its sample cadence, independent of video FPS.

The SDL renderer requests at least 480 samples (10 ms) or three Opus frames,
providing buffering for audio jitter. It uses pending-audio and device-queue
limits (including 30 ms and 50 ms checks) rather than video timestamps to control
backpressure. Audio startup intentionally discards an initial backlog of about
500 ms; renderer reinitialization similarly prevents downtime becoming permanent
queued audio latency. Muting can suppress audio processing without retiming VRR.

Input goes from SDL handlers to common-library input APIs and a separate sender.
The direct Steam Controller (2026) path bypasses SDL's gamepad button handler.
Its host bridge detects Start+View+LB+RB with a bitmask, queues one stream quit
event per press unless `NO_GAMEPAD_QUIT=1`, sends a neutral host state, and holds
the combination back until release. Stream teardown removes pending shortcut
events. Focus suppression neither triggers the shortcut nor replays a held
combination to the host.

Windows/Linux DualSense waveform feedback (updated 2026-10-05) runs separately
from video and ordinary stream audio. A Bluetooth Sony DualSense/Edge with an
exact SDL HID device path can advertise controller capability
`LI_CCAP_HAPTICS_PCM` (`0x8000`) after its output backend opens successfully.
The client also advertises `ML_FF_HAPTICS_PCM` (`0x04`) in SDP. Vibeshine captures
48 kHz S16LE actuator channels 3/4 from its virtual USB audio interface and sends
5 ms stereo blocks using encrypted control type `0x5601`, unreliable ENet
channel `0x08`. Both flags and the versioned payload are a coordinated extension
in these forks; they are not an upstream Moonlight protocol guarantee.

The session registers the waveform receive callback on both Windows and Linux
with SDL 2.24 or newer. The common library advertises the SDP flag only when
that callback is present; enabling the controller backend alone cannot enable
waveform delivery. A Linux-only session callback guard previously left Windows
controllers advertising `LI_CCAP_HAPTICS_PCM` while the connection omitted
`ML_FF_HAPTICS_PCM`, so the host discarded their PCM feedback.

The receive callback validates exact length, version, format, controller range,
reserved fields and sample count before copying into a bounded per-controller
queue. It never accesses Session/InputHandler objects that may be tearing down.
The shared worker resamples to 3 kHz signed 8-bit stereo with SDL's audio stream,
then sends SAxense-derived Bluetooth reports. Linux uses the controller's hidraw
node and verifies its kernel bus identity. Windows opens SDL's exact device
path with shared access, verifies Sony VID/PID and the Bluetooth gamepad HID
collection's report lengths, and writes through overlapped Windows HID I/O.
Output is padded to the descriptor's maximum report length while preserving the
142-byte waveform report's CRC offset. A pending write has a 40 ms completion
wait; timeout cancels and drains the operation before its buffer can be reused
or freed. This is not a hard bound on a faulty driver's cancellation completion.
Input stays with SDL. The separate speaker extension uses encrypted control type
`0x5602` and negotiates on Windows and Linux. A controller advertises
`LI_CCAP_PS_SPEAKER_PCM` after its renderer accepts output. The owner token and
producer generation prevent queued samples from a previous controller binding
from reaching its replacement. Bluetooth speaker audio uses 10.67 ms reports
with a stereo Opus payload and an optional, independent haptic payload. The
microphone remains disabled. Speaker-only playback leaves ordinary rumble
available.

For USB, Windows matches the SDL controller's HID container to its WASAPI render
endpoint. It uses a four-channel shared mix when available and can open native
four-channel PCM in exclusive mode when the shared mix is stereo. Linux matches
the SDL HID or input path to a raw ALSA PCM on the same USB parent. USB playback
writes 48 kHz audio with speaker samples in channels 1/2 and actuator samples in
channels 3/4. The worker buffers up to 10 ms at startup, caps its software FIFO
at 40 ms, and joins before SDL closes the controller. If the endpoint is busy
or unavailable, ordinary controller feedback remains available. A compatible
Pico bridge is treated as a USB controller.

Native game effects originate at the host's composite controller audio endpoint.
Linux uses its composite DS5, and Windows uses the optional local usbip-win2
composite DS5. USB/IP stays on the Windows host. The main stream audio has its
own renderer.

Bluetooth playback drops old/duplicate packets, resets conversion history on
packet loss,
bounds its input and converted queues, sends silence on underflow/idle/removal,
and joins its worker before SDL closes the controller. It cancels SDL emulated
rumble when waveform playback starts and suppresses legacy rumble while active;
LED, motion and adaptive-trigger callbacks retain their own paths. Shared
receive admission rejects late/duplicate sequences, including wrap, before
changing rumble priority; the sequence remains tracked across idle silence.
Silent actuator packets cannot start playback. The workers give legacy rumble
priority again after 60 ms without an actuator signal. Windows HID transport
includes the SDK before SDL so `CancelIoEx` remains declared when compiled
separately. A device write failure stops feedback from that renderer. Reconnecting
reopens the device. The Haptics tests validate channel isolation, report
framing, and owner changes with simulated output. Hearing an in-game speaker
effect still requires a physical controller check.

Adaptive triggers already use `SDL_GameControllerSendEffect` on Windows and
Linux, independently of PCM support. SDL owns Bluetooth framing/CRC. The shared
47-byte effect builder sets only trigger validity bits, preserving waveform,
rumble, LED and audio state. Callback admission and event consumption reject
controller indices outside 0–15; allocation and event-push failure release the
report safely. Failed SDL effect submission is logged. Trigger dispatch runs on
the input thread so controller removal cannot race its SDL handle.

The pinned SAxense source, license, research credit and adaptation notes are in
[`third-party/saxense`](third-party/saxense/PROVENANCE.md). Every binary embeds the
original/adapted covered source and both license texts, printable headlessly with
`--haptics-license`. Hardware-free validation is `tests/haptics/haptics.pro`;
passing it does not establish actual Bluetooth/game behavior. The suite runs on
Windows, Linux and macOS using a recording output and SDL's real resampler; a
virtual controller checks trigger payload dispatch. Windows CI builds the native
HID transport and runs the suite. Local 2026-09-19 validation passed on macOS
using isolated headers from the pinned common-library revision; Windows native
build, simultaneous physical waveform/trigger playback and deployment remain
unverified. The pre-existing local common-library checkout was left unchanged.

See [InputStream.c](moonlight-common-c/moonlight-common-c/src/InputStream.c) and
[input handlers](app/streaming/input). Mouse movement is coalesced/batched with
a 1 ms interval; the stream event loop normally sleeps 1 ms when idle, with
platform differences. Input does not wait for the next video target to be sent.

The inspected paths show no client mechanism that makes audio playout follow
VRR targets or makes VRR follow the audio device clock. Added video protection
therefore must not be assumed to produce a corresponding audio delay.

An end-to-end interaction contains client input collection/sending, host
simulation, host capture/encode, network transit, client receive/decode,
presentation, and physical scanout. Client statistics expose only portions.
Host-processing reports, local decoder/pacer timings, and RTT cannot be summed
into a precise physical latency measurement without defining non-overlapping
boundaries and obtaining the missing evidence.

## 13. Trace architecture and replay fidelity

SDL, Qt and FFmpeg messages share a process log writer. During streaming,
callbacks enqueue messages on a dedicated worker started before the handlers
are installed. This avoids re-entering the logger while SDL holds its log lock
and Qt starts a pool thread. Log writes suppress recursion on the writing
thread. If the worker cannot start, logging falls back to synchronous writes.
A drain waits for queued and in-flight writes before closing a session capture.

`MOONLIGHT_VRR_TRACE` enables a local CSV or compressed `.vrrtrace` capture;
`MOONLIGHT_VRR_DEEP_TRACE` adds diagnostic detail. The bounded producer queue
and background writer keep formatting, compression and I/O off frame delivery.
When the queue fills, diagnostic rows are dropped instead of blocking the pacer.
Capture retains at least an hour before applying the 512 MiB cap. UNC paths
are rejected so network writes do not enter the frame path. Settings recording
and the launchers manage capture lifecycle and export; see
[VRR diagnostics](docs/vrr-diagnostics.md).

The worker emits schema 6 and freezes its resolved controller parameters and
startup seed for each trace. Rows include frame identity, source timestamps,
queue lifecycle, controller decisions, preparation and submission times,
presenter feedback, and optional GPU/raster evidence. The writer footer records
sequence, integrity, write-failure and cap state. Older compressed traces remain
decodable by `scripts/decode-vrr-trace.py`, but replay rejects older schemas and
retired controller policies. Schema-2 scenario configs derive the current
session policy rather than selecting historical revision families.

An exact baseline requires a successful replay process, complete recorded
sequence, `capture.recorded_sequence_integrity_valid`, and
`fidelity.baseline_exact`. A JSON file alone is insufficient. Exact replay
checks deterministic reproduction in the recorded model; it is not an optical
measurement and cannot establish the real effects of a changed policy on the
host, network, GPU, compositor or panel. See [VRR tests](tests/vrr/README.md)
and `AGENTS.md` for capture selection, baseline and scenario workflows.

## 14. Metrics and investigation

Follow matching frame identities and source/RTP timestamps across boundaries.
Separate host source cadence, packet ingress, decode output and GPU completion,
worker queue residence, preparation, CPU submission, OS-reported display
feedback and physical scanout. A long interval alone is not a stall: an idle or
lower-rate source can produce it legitimately. CPU enqueue spacing may vary
while a native presentation queue maintains display cadence. OS reports require
matching identities and do not establish optical output.

Compare presented-interval jerk and sender-spacing fidelity together with
latency, drift, interval violations and modeled raster bounds. Input coverage is
a binary measurement. Client timing and Pacing scores both weight the severity
of interval errors, with different eligibility as described above. Use matched
display evidence for visible smoothness. Fixed-admission replay can
become saturated where the live worker would shed frames, invalidating its
latency result. Use matched live A/B evidence for visible behavior.

**Host pacing** measures the regularity of adjacent host RTP timestamps.
For each interval, the mean of the two preceding intervals and the mean of
the two following intervals estimate the local source cadence. The error is
the distance outside the range of those estimates, allowing a sustained rate
change or ramp to carry through. At sequence boundaries a single available
estimate suffices. The newest two intervals can be revised as evidence arrives.
Errors use the Pacing score's tolerance and severity weighting. Host interval
duration supplies the weight. The RTP clock ages a fixed 20-second Host pacing
history, independent of the client playback and Pacing score history.
Missing frame identities, repeated stamps and gaps of a second or more break
the cadence fit. A backward clock jump starts a new history. This diagnostic
reflects game and host capture timestamp variation. Packet arrival, decoding,
rendering and the requested stream FPS do not enter its calculation.

## 15. Tests, deployment boundaries, and maintenance

For opt-in Linux bandwidth testing, [moonlight-link-test.py](scripts/moonlight-link-test.py)
redirects incoming IPv4/IPv6 traffic on a selected interface through an IFB with a bounded TBF
queue (default 1000 Mbps, 2 ms of queue service). It exercises packet delivery
and reassembly before decode; existing frame-level VRR replay cannot model this
bottleneck. It is an approximate software link, not physical gigabit timing,
and does not alter production policy. An optional host filter limits only that
host's incoming UDP. See [network-link-testing.md](docs/network-link-testing.md)
for activation, counters, limitations and removal. Isolated Linux namespace
checks cover IPv4/IPv6 setup/removal, real IPv4 UDP redirection and overflow,
host isolation, existing-rule refusal and failed-setup rollback; live gameplay
and sustained gigabit throughput remain separate validation.

The fast adaptive-buffer gate, [vrrbuffersim](tests/vrr/vrrstreamsimulator.cpp),
executes the live controller and frame-drop policies on a virtual event clock.
Source frames and their seeded transport costs are independent of the controller.
Optional serial encoder service defers host sends while capture and RTP timing
continue. Queued frames leave in order at the encode service cadence before
the independent transport delay is applied.
Decoded-queue residence, replacement eligibility, submission and modeled display
feedback depend on earlier scheduling decisions. The simulator measures pacing
target coverage over virtual time, delay and display-interval distributions, and
frame loss. Its optional waitable DXGI model applies the production admission
limit ahead of preparation, so a fast burst can wait in the decoded queue rather
than entering an unbounded display queue. Minimum display spacing grows from
the preceding flip and preserves dynamic cadence. Its fixed-buffer sweep and
saved-report comparisons use matching
workloads. Its optional gap recovery reference uses the measured next flip to
find a spare display slot for a replaced frame at matched stream and display
rates. It preserves the baseline timeline and requires available preparation
time and presentation capacity. This is an offline comparison for the jitter
cases. The `ceiling-forecast` workload compares an above-goal reserve purchase
with a smaller adaptive maximum from the same submission and prior history.
It measures the brief and sustained disturbance separately, including reserve,
time at goal, handoff latency, and modeled display latency and jerk.
See the [scenario guide](tests/vrr/README.md#virtual-buffer-simulator)
for editing a workload, running the fast gate and comparing a controller change.
The extended buffer contracts and exact replay retain recorded regression and
worker lifecycle coverage.

The other deterministic suites include
[tst_vrrtimingcontroller.cpp](tests/vrr/tst_vrrtimingcontroller.cpp),
[tst_vrrratepolicy.cpp](tests/vrr/tst_vrrratepolicy.cpp),
[tst_vrrpacingworker.cpp](tests/vrr/tst_vrrpacingworker.cpp),
[tst_vrrreplayconfig.cpp](tests/vrr/tst_vrrreplayconfig.cpp),
[tst_vrrrenderpolicy.cpp](tests/vrr/tst_vrrrenderpolicy.cpp), and
[tst_d3d11bindpolicy.cpp](tests/vrr/tst_d3d11bindpolicy.cpp).
The last covers the 4K decoder-bind vs compatibility-copy rule.
They cover timing arithmetic, timestamp wrap/rebase, cadence changes, delay and
history behavior, queue/drop/cancellation/suspension, ownership, wait floors,
trace integrity, native diagnostic modeling, and replay configuration/contracts.
Consult the test names and assertions for the specific behavior being changed;
the existence of a broad suite is not proof that a native API argument is tested.
`tst_vrrdiagnostics` additionally exercises capture scope, environment restoration,
export locking, file preservation and ZIP bounds; the independent Python ZIP
check verifies contents and CRCs. Windows CI includes that test and exact replay
of cold and warm-history worker fixtures under the unchanged production policy.

The ordinary application build does not build the opt-in replay/tests.
Follow AGENTS.md to build diagnostics separately and run the deterministic
gates and `vrrreplay --help` when required. Missing runtime DLLs are environment failures,
not pacing failures. The macOS native presenter smoke test exercises the actual
Metal/VideoToolbox renderer separately from the hardware-free worker fixture.
The display-range test checks range validation independently of a particular
attached display. See [Mac build and use](docs/macos-vrr-pyrowave.md) for build
commands and validation outcomes. No deterministic test here establishes optical
tearing, full host behavior, or physical A/V synchronization.

Mac validation (2026-10-04, Apple M5 Pro): 17 deterministic VRR suites and
seven CPU PyroWave/haptics suites pass. Native shared-plane regression passes
12 cases through 4K and 3024x1964 with exact Metal/Vulkan byte agreement,
exhaustion, poison/reuse and retained-lifetime checks. The native calibration
smoke passes 288 draws across eight format/resolution combinations through
1080p into a 1440p target, including grayscale/color/alpha and matrix checks.
An actual encode/framing/asynchronous shared-decode-to-Metal smoke presents
128x96 4:2:0 8-bit and 4:4:4 10-bit patterns adaptively, including cancellation,
source recycling and decoder teardown. A 4:4:4 10-bit shared frame also passes
the fixed/display-link path.
Its native worker fixture submits 100 synthetic frames at 116 FPS with no worker
drops and 97 matched native display intervals. The then-current schema-5 trace
passed exact replay, as did success/failed-preparation Metal feedback fixtures;
11 corrupted-evidence checks remain rejected. These validate native ownership,
rendering and diagnostic contracts without a live host, network or game.
External-display behavior, sustained live throughput and physical display/A/V
results remain unmeasured. Runtime evidence here is arm64; the PyroWave static
library also cross-compiles for x86_64, without an Intel runtime test.

For the current Windows setup, ALLYTWO is this client and also the SMB server;
the Sunshine host is another LAN machine. The private live portable installation
is `\\allytwo\ChaseShare\MoonlightPortable-x64-6.1.0-vrr-lite`.
Keep its stable name. `AllyShare` is an open host-log drop and must not receive
release builds or profile/settings data.

An incremental local link is not publication. A requested ChaseShare update
also needs staging, changed diagnostics, refreshed ZIP, process-safety checks,
complete copy, source/live hashes, and the UNC replay smoke test. Preserve
`portable.dat.inactive`, dependencies, and tools; do not overwrite a running
gaming installation. Follow the complete commands in AGENTS.md rather than
reconstructing them from this architectural summary.

When maintaining this document:

- Update the baseline and affected explanations when active behavior changes.
- Follow resolver values through effective formulas, not only declarations.
- Follow intended native parameters through the actual API call and telemetry.
- Keep live policy, fallback behavior, historical notes, and optional
  experiments distinct.
- Preserve clock units, frame identity, queue ownership, and lifecycle order in
  every new diagnostic or model.
- Revisit exact replay whenever schema, feedback, policy state, or execution
  boundaries change; update both share launchers when their contract changes.
- Keep native Present arguments and telemetry aligned; validate the native call
  boundary and real Windows behavior before interpreting optical results.

The durable debugging approach is to trace an observed frame through the full
chain, identify the first boundary that differs from its intended behavior,
and check how that difference propagates into subsequent frames and feedback.
That keeps host stalls, local overload, scheduling policy, native behavior,
and measurement limitations from being conflated.
