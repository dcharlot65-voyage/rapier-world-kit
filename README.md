# rapier-world-kit

Deterministic `60 Hz` WASM-SIMD physics kernel utilities extracted from PlayDimension (`overture.playdimension.ai`, `playdimension.ai/forge`, and `faeble.playdimension.ai`), paired cleanly with `@dimforge/rapier3d-simd-compat` and Rust `rapier3d = "0.35"`.

## Capabilities

- **Fixed-Timestep Accumulator**: Spiral-of-death clamped `60 Hz` simulation stepping + fractional interpolation `alpha`.
- **Shortest-Path Quaternion Slerp**: Artifact-free visual interpolation across 60 Hz physics ticks on 120 Hz+ ProMotion displays.
- **Archimedes Fluid Buoyancy**: Submerged-volume buoyancy + hydrodynamic drag impulse calculations for drifting orbs, buoys, and vessels.
- **4-Wheel Suspension & Pendulum Specs**: Spring-damper normal force solver and multi-link spherical impulse joint chain specification.

## Verification

```bash
npm test
```

## License

Dual-licensed under [MIT](./LICENSE-MIT) OR [Apache-2.0](./LICENSE-APACHE), copyright Voyage Tracable, LLC ([voyagetracable.com](https://voyagetracable.com)).
