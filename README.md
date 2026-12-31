# Metallium-camera

> Part of [MetalliumOS](https://github.com/MetalliumOS).

The camera stack: everything about cameras that does not depend on a device. A `no_std` crate with no dependencies.

- **`PixelFormat`, `Mode`**: raw Bayer, gray and BGRA frames; what a sensor can run at.
- **`Sensor`**: the interface a sensor driver implements (power, id, modes, exposure and gain, test pattern, start and stop).
- **`Capture`**: the interface a receiver driver implements (CSI-2 PHY and decoder to memory).

It also has the software image steps on raw frames (`src/isp.rs`): developing to colour, white balance gains, colour matrices, lens shading, denoise, sharpen. No sensor's numbers are in this crate: a board's camera service hands its module's tuning to the client (`src/tuning.rs`).

Device code lives in the device repositories: the SDM845 camera blocks and the phone's sensors and wiring are in Metallium-fajita (`camerad.rs`), which is also the camera service; the SDK's client is in Metallium-kernel (`programs/src/media.rs`). See `CAMERA-SERVICE-DESIGN.md`.

Status: first version. The Camera app (Metallium-window-service) uses the image steps; no driver implements `Sensor` or `Capture` yet.

## Licence

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT), at your option.
