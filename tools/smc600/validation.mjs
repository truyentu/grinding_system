/** Offline engineering calculations. No SDK, network, or controller operations. */
import { resolve } from 'node:path';
import { pathToFileURL } from 'node:url';

function positive(value, name) {
  if (!Number.isFinite(value) || value <= 0) throw new RangeError(`${name} must be finite and positive`);
}

function four(values, name, requirePositive = false) {
  if (!Array.isArray(values) || values.length !== 4) throw new TypeError(`${name} must contain four values`);
  for (const value of values) {
    if (!Number.isFinite(value)) throw new RangeError(`${name} must be finite`);
    if (requirePositive && value <= 0) throw new RangeError(`${name} must be positive`);
  }
}

/** Hypotheses to compare on a bench, NOT asserted firmware specifications. */
export function metricLength(delta, metric, equiv) {
  four(delta, 'delta');
  if (metric === 'joint_units') return Math.hypot(...delta);
  if (metric === 'xyz_leader') return Math.hypot(...delta.slice(0, 3));
  if (metric === 'pulse_space') {
    four(equiv, 'equiv', true);
    const length = Math.hypot(...delta.map((v, i) => v * equiv[i]));
    if (!Number.isFinite(length)) throw new RangeError('pulse metric overflow');
    return length;
  }
  throw new RangeError('explicit metric required');
}

/** Ideal rest-to-rest T profile. tacc/tdec mean zero-to-configured-V times.
 * Excludes S-curve, lookahead, quantization, latency, and physical contact speed.
 */
export function tProfile(length, maxSpeed, tacc, tdec) {
  if (!Number.isFinite(length) || length < 0) throw new RangeError('length must be finite and nonnegative');
  positive(maxSpeed, 'maxSpeed');
  positive(tacc, 'tacc');
  positive(tdec, 'tdec');
  if (length === 0) return { durationS: 0, peakSpeed: 0, shape: 'stationary' };
  const transitionDistance = maxSpeed * (tacc + tdec) / 2;
  if (length >= transitionDistance) {
    return { durationS: length / maxSpeed + (tacc + tdec) / 2,
      peakSpeed: maxSpeed, shape: 'trapezoidal' };
  }
  const peakSpeed = Math.sqrt(2 * length * maxSpeed / (tacc + tdec));
  return { durationS: peakSpeed * (tacc + tdec) / maxSpeed, peakSpeed, shape: 'triangular' };
}

/** Inverts the ideal T-profile equation; the result still needs axis/pulse caps. */
export function vectorFeedForDuration(delta, metric, durationS, tacc, tdec, equiv) {
  positive(durationS, 'durationS');
  positive(tacc, 'tacc');
  positive(tdec, 'tdec');
  const length = metricLength(delta, metric, equiv);
  if (length === 0) {
    if (delta.some(v => v !== 0)) throw new RangeError('nonzero motion has zero metric length');
    return 0;
  }
  const speed = durationS >= tacc + tdec
    ? length / (durationS - (tacc + tdec) / 2)
    : 2 * length * (tacc + tdec) / durationS ** 2;
  positive(speed, 'computed vector feed');
  return speed;
}

/** Conservative vector-V caps for an ideal line, NOT lookahead corner limits.
 * delta is physical mm/degree. limits use physical units/s, units/s^2;
 * equiv uses pulse/mm or pulse/degree even for the pulse-space hypothesis.
 */
export function limitVectorFeed({ delta, metric, equiv, requestedSpeed, tacc, tdec,
  maxVelocity, maxAcceleration, maxDeceleration, pulseHz }) {
  four(equiv, 'equiv', true);
  four(maxVelocity, 'maxVelocity', true);
  four(maxAcceleration, 'maxAcceleration', true);
  four(maxDeceleration, 'maxDeceleration', true);
  four(pulseHz, 'pulseHz', true);
  positive(requestedSpeed, 'requestedSpeed');
  positive(tacc, 'tacc');
  positive(tdec, 'tdec');
  const length = metricLength(delta, metric, equiv);
  if (length === 0) {
    if (delta.some(v => v !== 0)) throw new RangeError('nonzero motion has zero metric length');
    return 0;
  }
  let cap = requestedSpeed;
  for (let i = 0; i < 4; i++) {
    const derivative = Math.abs(delta[i]) / length;
    if (derivative === 0) continue;
    cap = Math.min(cap, maxVelocity[i] / derivative,
      maxAcceleration[i] * tacc / derivative,
      maxDeceleration[i] * tdec / derivative,
      pulseHz[i] / (equiv[i] * derivative));
  }
  positive(cap, 'computed cap');
  return cap;
}

/** Enum translation only. Model/exports alone do not qualify a firmware runtime. */
export function latchProfile(family, { mode, edge, source }) {
  if (!['legacy_axis', 'channel_20170308'].includes(family)) throw new RangeError('explicit latch family required');
  if (!['single', 'continuous'].includes(mode)) throw new RangeError('unsupported latch mode');
  if (!['falling', 'rising', 'both'].includes(edge) || (family === 'legacy_axis' && edge === 'both')) {
    throw new RangeError('unsupported latch edge for family');
  }
  if (!['commanded', 'encoder'].includes(source)) throw new RangeError('explicit latch source required');
  return {
    family,
    captureModeCode: mode === 'single' ? 0 : (family === 'legacy_axis' ? 2 : 1),
    edgeCode: { falling: 0, rising: 1, both: 2 }[edge],
    sourceCode: source === 'commanded' ? 0 : 1,
    filter: 0,
    runtimeVerified: false,
  };
}

if (process.argv[1] && import.meta.url === pathToFileURL(resolve(process.argv[1])).href) {
  const cases = [
    { name: 'XYZ', delta: [3, 4, 0, 0] },
    { name: 'XYZ+C', delta: [3, 4, 0, 12] },
    { name: 'C-only', delta: [0, 0, 0, 12] },
  ];
  const rows = cases.map(c => ({ ...c, predictions: Object.fromEntries(
    ['joint_units', 'xyz_leader', 'pulse_space'].map(metric => {
      const length = metricLength(c.delta, metric, [100, 100, 100, 100]);
      return [metric, length === 0 && c.delta.some(v => v !== 0)
        ? { status: 'undefined_for_this_hypothesis' } : tProfile(length, 1, 0.1, 0.1)];
    }),
  ) }));
  console.log(JSON.stringify({ status: 'OFFLINE_PREDICTIONS_ONLY',
    assumptions: 'Ideal isolated T-profile, V=1 metric-unit/s, Ta=Td=0.1s; mathematical examples, not machine settings.',
    rows }, null, 2));
}
