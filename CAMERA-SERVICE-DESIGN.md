# Camera service: how an app gets frames

**Status: built, the "direct" variant.** The camera service is the driver task `camerad` itself (Metallium-fajita, `camerad.rs`): programs with `permission = camera` call its endpoint
(`EP_CAMERA`, slot 12 of the program) and map the capture pool read-only (slot 13). One program streams at a time; the hardware comes up at the first `OPEN` and goes off at `CLOSE`.
A program that declares the permission gets the camera only once the user allows it. The kernel carries the permission as a spawn flag (`FLAG_CAMERA`, right `R_SPAWN_CAMERA`) that the session manager passes on; the SDK side is `ctx.media().camera()` (Metallium-kernel `programs/src/media.rs`).
Frames are raw packed RAW10 in three buffers of the pool: from the main rear sensor 1152x864 (builds with `FAJITA_CAMERA_SENSOR`), otherwise the CSID's test pattern at 720x1280
(see Metallium-fajita `HARDWARE-NOTES.md`, *Camera*). Besides open, next, release and close there are ops for exposure and gain, lens focus and a 2304x1728 still.
Apps use this library's image steps (`develop_quads` for the viewfinder, `develop` and `develop_band_turned` for photos). Photos are kept in the user's shared media folder
(`permission = media`: `/data/media`, the same folder for Camera and Gallery). The text below is the original proposal; where it describes a separate service program, the direct variant replaced it.


Original status line (superseded by the paragraph above): **proposal, nothing built**. The hardware side works on the test pattern (Metallium-fajita `CAMERA-DMA-DESIGN.md`, stages 0-4); the software image steps are in `src/isp.rs` (host-tested).

## Who does what

```
 app (UI program)            camera service (program, `provides = camera 1`)        camerad (driver task, role 28)
 ctx.media().camera() ──IPC──▶ permission check, one owner at a time,  ──driver IPC──▶ sensor + CSID + VFE, pool, SMMU
        ▲                      develop() RAW10 -> BGRA into the app's                  frames into the pool ring
        └──shared frame buffer──  shared buffer, controls, auto exposure/WB
```

- **camerad** stays the hardware driver (no policy). It gets an endpoint (new `EP_CAMERA`) with a handful of ops: `open(sensor, mode)`, `start`, `stop`, `release(buffer)`, `controls(exposure, gain)`, and an event "frame n is in buffer k". It only talks to the camera service.
- **The camera service** is an ordinary program run by the program manager (like the other system services): manifest `provides = camera 1`, `uses`-style permission `camera`. It owns the policy: only apps that declare `permission = camera` may connect, one streaming client at a time, the camera is released when the app goes away. It runs `develop()` (Metallium-camera) and white balance / exposure control.
- **The SDK** gets `ctx.media().camera()` returning a `Camera` handle (`open`, `frame()`, `controls`, `close`), built on `Services::connect("camera", 1)` like every other service client.

## Wire protocol (three words in, three out, like every endpoint here)

| Op | In | Out |
|---|---|---|
| `OPEN` | sensor id, mode index | status, width, height, frame bytes |
| `START` / `STOP` | | status |
| `NEXT` | timeout ms | status, buffer index, sequence |
| `RELEASE` | buffer index | status |
| `SET` | control id, value | status |
| `LIST` | sensor index | status, id, number of modes |

Frames do not go through the IPC words. At `OPEN` the service shares a **frame region** (a few BGRA buffers, e.g. 720x1280x4 = 3.7 MB each; 3 buffers) with the client as a shared-memory capability, the way the network service shares its packet buffers. `NEXT` answers which buffer holds the newest developed frame; `RELEASE` gives it back. Raw (undeveloped) output for apps that want RAW: a second region of RAW10 buffers, same calls.

## Decisions I need from you

1. **Split**: camerad (hardware only, endpoint `EP_CAMERA`) + a separate camera service program with the policy, as above, rather than camerad doing everything. (Costs one more task and an IPC hop per frame batch, gives the permission and ownership logic a safe place.)
2. **Frames in shared memory** (developed BGRA by default, raw on request), not copied through IPC.
3. **`camera` permission** in the manifest, with a user-visible prompt later (the Settings app's permissions section); first version: declared permission only, no prompt.

## Order of work if you agree

1. camerad: `EP_CAMERA` endpoint and the ops, serving test-pattern frames (a "test sensor" mode) so everything above can be built and shown on the phone before the real sensor works.
2. Camera service program with `develop()`, auto white balance, the frame region.
3. SDK `ctx.media().camera()` and a small camera app (viewfinder drawn through the window API).
4. Real sensor frames replace the test pattern when the link works (nothing above changes).

## Not in this proposal

Video recording and encoding (multimedia item 4, deferred), the front/rear 1 sensors, autofocus (the IMX519 has a VCM), flash, HDR.
