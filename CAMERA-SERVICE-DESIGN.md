# Camera service: how an app gets frames

The camera service is the driver task `camerad` itself (the board's overlay, Metallium-fajita `camerad.rs`); there is no separate service program. Programs with `permission = camera` call its
endpoint (`EP_CAMERA`, slot 12 of the program) and map the capture pool read-only (slot 13).

- One program streams at a time. The hardware comes up at the first `OPEN` and goes off at `CLOSE`, or when the owner dies.
- A program that declares the permission gets the camera only once the user allows it. The kernel carries it as a spawn flag (`FLAG_CAMERA`, right `R_SPAWN_CAMERA`) that the session manager passes on.
- The SDK side is `ctx.media().camera()` (Metallium-kernel `programs/src/media.rs`).
- Frames are raw packed RAW10 in three buffers of the pool: from the main rear sensor 1152x864 (builds with `FAJITA_CAMERA_SENSOR`), otherwise the CSID's test pattern at 720x1280 (see Metallium-fajita `HARDWARE-NOTES.md`, *Camera*).
- Apps develop the frames themselves with this library (`src/isp.rs`): `develop_quads` for the viewfinder, `develop` and `develop_band_turned` for photos.
- Photos are kept in the shared media folder (`permission = media`: `/data/media`, the same folder for Camera and Gallery).

## Wire protocol

The request is three words `[op, argument, argument]`; the reply is `[status, a, b]`.

| Op | Number | Arguments | Reply `a`, `b` on success |
|---|---|---|---|
| `OPEN` | 1 | | width \| height << 32, frame bytes \| buffers << 32 |
| `CLOSE` | 2 | | |
| `NEXT` | 3 | | buffer index, sequence |
| `RELEASE` | 4 | buffer index | |
| `SET` | 5 | exposure (lines), analogue gain (256 is 1x) | (ignored on the test pattern) |
| `STILL` | 6 | exposure (lines), gain (256 is 1x) | width \| height << 32, offset in the pool \| row bytes << 32 (2304x1728) |
| `FOCUS` | 7 | lens position 0..=2047 | |

Status: 0 ok, 1 another program is streaming, 2 bad request, 3 every buffer is held, 4 hardware failure, 5 not open.

## Not done

Video recording, the other sensors, flash, HDR. Auto-focus is the app's job (the service only moves the lens; the Camera app does contrast auto-focus).

## Tuning

The sensor module's numbers (black level, filter order, white balance line, colour matrices, tone curve, lens shading, exposure limits) belong to the board. Its camera service writes them
into the pool at `TUNING_OFFSET` while it answers `OPEN`; the client reads them with `Tuning::from_bytes` (`src/tuning.rs`, which has the layout). With no block the picture is developed neutrally.
