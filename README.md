# Metallium-camera

> Part of [MetalliumOS](https://github.com/MetalliumOS).

The camera stack: everything about cameras that does not depend on a device. A `no_std` crate with no dependencies.

- **`PixelFormat`, `Mode`**: raw Bayer, gray and BGRA frames; what a sensor can run at.
- **`Sensor`**: the interface a sensor driver implements (power, id, modes, exposure and gain, test pattern, start and stop).
- **`Capture`**: the interface a receiver driver implements (CSI-2 PHY and decoder to memory).

Device code lives in the device repositories: the SDM845 camera blocks in Metallium-qcom, the 6T's sensors and wiring in Metallium-fajita. Software image steps (debayer, white balance, exposure control) and the camera service protocol come next.

Status: first version; nothing uses it yet.

## Licence

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT), at your option.
