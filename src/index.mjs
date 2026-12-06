/**
 * Deterministic 60 Hz Physics Accumulator, Pose Interpolator, Archimedes Buoyancy,
 * and 4-Wheel Suspension Math for WASM-SIMD & Rust Rapier3D Engines.
 */

export const DEFAULT_STEP_HZ = 60;
export const DEFAULT_FIXED_DT = 1 / DEFAULT_STEP_HZ;

/**
 * Fixed-timestep physics accumulator with spiral-of-death clamping and alpha output.
 */
export class FixedStepAccumulator {
  constructor(stepHz = DEFAULT_STEP_HZ, maxSubsteps = 5) {
    this.fixedDt = 1 / stepHz;
    this.maxSubsteps = maxSubsteps;
    this.accumulator = 0;
    this.stepCount = 0;
  }

  advance(frameDtSeconds, stepCallback) {
    const clamped = Math.min(Math.max(0, frameDtSeconds || 0), this.fixedDt * this.maxSubsteps);
    this.accumulator += clamped;
    let substeps = 0;
    while (this.accumulator >= this.fixedDt && substeps < this.maxSubsteps) {
      stepCallback(this.fixedDt, this.stepCount);
      this.accumulator -= this.fixedDt;
      this.stepCount += 1;
      substeps += 1;
    }
    return {
      substeps,
      alpha: Math.max(0, Math.min(1, this.accumulator / this.fixedDt)),
      stepCount: this.stepCount,
    };
  }
}

/**
 * Shortest-path normalized quaternion slerp for smooth 60/120fps render interpolation.
 */
export function slerpQuat(a, b, t) {
  let bx = b.x;
  let by = b.y;
  let bz = b.z;
  let bw = b.w;
  let dot = a.x * bx + a.y * by + a.z * bz + a.w * bw;
  if (dot < 0) {
    dot = -dot;
    bx = -bx;
    by = -by;
    bz = -bz;
    bw = -bw;
  }
  if (dot > 0.9995) {
    const x = a.x + (bx - a.x) * t;
    const y = a.y + (by - a.y) * t;
    const z = a.z + (bz - a.z) * t;
    const w = a.w + (bw - a.w) * t;
    const inv = 1 / Math.hypot(x, y, z, w);
    return { x: x * inv, y: y * inv, z: z * inv, w: w * inv };
  }
  const theta0 = Math.acos(Math.min(1, Math.max(-1, dot)));
  const sinTheta0 = Math.sin(theta0);
  const theta = theta0 * t;
  const s0 = Math.cos(theta) - (dot * Math.sin(theta)) / sinTheta0;
  const s1 = Math.sin(theta) / sinTheta0;
  return {
    x: s0 * a.x + s1 * bx,
    y: s0 * a.y + s1 * by,
    z: s0 * a.z + s1 * bz,
    w: s0 * a.w + s1 * bw,
  };
}

/**
 * Archimedes hydrostatic buoyancy force & viscous drag impulse for ocean swell bodies.
 */
export function computeBuoyancyImpulse({
  bodyY,
  bodyVelY,
  waterSurfaceY,
  halfExtentY,
  mass,
  gravity = 9.81,
  fluidDensityRatio = 1.65,
  linearDamping = 2.4,
  dt = DEFAULT_FIXED_DT,
}) {
  const depthBelowSurface = waterSurfaceY - (bodyY - halfExtentY);
  if (depthBelowSurface <= 0) return 0;
  const submergedFraction = Math.max(0, Math.min(1, depthBelowSurface / (2 * halfExtentY)));
  const buoyantForce = mass * gravity * fluidDensityRatio * submergedFraction;
  const dragForce = -bodyVelY * linearDamping * mass * submergedFraction;
  return (buoyantForce + dragForce) * dt;
}

/**
 * Spring-damper suspension force for 4-wheel raycast chassis control.
 */
export function computeWheelSuspensionForce({
  restLength = 0.45,
  currentDistance,
  prevCompression = 0,
  stiffness = 38.0,
  damping = 4.8,
  dt = DEFAULT_FIXED_DT,
}) {
  if (currentDistance >= restLength) {
    return { grounded: false, compression: 0, normalForce: 0 };
  }
  const compression = Math.max(0, restLength - currentDistance);
  const compressionVel = (compression - prevCompression) / Math.max(1e-5, dt);
  const normalForce = Math.max(0, stiffness * compression + damping * compressionVel);
  return { grounded: true, compression, normalForce };
}

/**
 * Construct spherical impulse-joint pendulum chain link transforms.
 */
export function buildPendulumChainSpec({ anchor, linkCount = 4, linkLength = 0.65, bobMass = 2.0 }) {
  const links = [];
  for (let i = 0; i < linkCount; i++) {
    links.push({
      index: i,
      position: { x: anchor.x, y: anchor.y - (i + 1) * linkLength, z: anchor.z },
      jointAnchorLocalA: { x: 0, y: i === 0 ? 0 : -linkLength * 0.5, z: 0 },
      jointAnchorLocalB: { x: 0, y: linkLength * 0.5, z: 0 },
      mass: i === linkCount - 1 ? bobMass : 0.45,
    });
  }
  return links;
}
