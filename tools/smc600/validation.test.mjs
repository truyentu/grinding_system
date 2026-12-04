import test from 'node:test';
import assert from 'node:assert/strict';
import {
  metricLength, tProfile, vectorFeedForDuration, limitVectorFeed, latchProfile,
} from './validation.mjs';

function near(actual, expected, tolerance = 1e-10) {
  assert.ok(Math.abs(actual - expected) <= tolerance * Math.max(1, Math.abs(expected)),
    `${actual} != ${expected}`);
}

test('3-4-12 move distinguishes joint metric from XYZ leader metric', () => {
  near(metricLength([3, 4, 0, 12], 'joint_units'), 13);
  near(metricLength([3, 4, 0, 12], 'xyz_leader'), 5);
});

test('pulse-space hypothesis responds to equiv, joint-space does not', () => {
  near(metricLength([3, 4, 0, 12], 'pulse_space', [1, 1, 1, 1]), 13);
  near(metricLength([3, 4, 0, 12], 'pulse_space', [2, 2, 2, 2]), 26);
  near(metricLength([3, 4, 0, 12], 'joint_units', [2, 2, 2, 2]), 13);
});

test('T profile includes accel/decel rather than using distance divided by feed', () => {
  const p = tProfile(13, 1, 0.1, 0.1);
  near(p.durationS, 13.1);
  near(p.peakSpeed, 1);
  assert.equal(p.shape, 'trapezoidal');
});

test('short path becomes triangular with the configured full-speed acceleration', () => {
  const p = tProfile(0.005, 1, 0.1, 0.1);
  near(p.durationS, Math.sqrt(0.002));
  near(p.peakSpeed, Math.sqrt(0.05));
  assert.equal(p.shape, 'triangular');
});

test('inverse duration is correct for trapezoidal and triangular paths', () => {
  const longFeed = vectorFeedForDuration([3, 4, 0, 12], 'joint_units', 13.1, 0.1, 0.1);
  near(longFeed, 1);
  const shortFeed = vectorFeedForDuration([1, 0, 0, 0], 'joint_units', 0.1, 0.1, 0.1);
  near(shortFeed, 40);
  near(tProfile(1, shortFeed, 0.1, 0.1).durationS, 0.1);
});

test('C-only path cannot be assigned a zero-length XYZ leader feed', () => {
  assert.throws(() => vectorFeedForDuration([0, 0, 0, 12], 'xyz_leader', 2, 0.1, 0.1), /zero metric/);
});

test('C is an unwrapped commanded displacement; no implicit shortest-path rotation', () => {
  near(metricLength([0, 0, 0, 358], 'joint_units'), 358);
  near(metricLength([0, 0, 0, -2], 'joint_units'), 2);
  near(metricLength([-3, -4, 0, -12], 'joint_units'), 13);
});

const limits = {
  delta: [3, 4, 0, 12], metric: 'joint_units', equiv: [1000, 1000, 1000, 1000],
  requestedSpeed: 10, tacc: 0.5, tdec: 0.25,
  maxVelocity: [100, 100, 100, 100],
  maxAcceleration: [100, 100, 100, 100],
  maxDeceleration: [100, 100, 100, 100], pulseHz: [2e6, 2e6, 2e6, 2e6],
};

test('rotary speed cap is converted through the path derivative', () => {
  near(limitVectorFeed({ ...limits, maxVelocity: [100, 100, 100, 2] }), 13 / 6);
});

test('rotary accel and decel caps use their separate time parameters', () => {
  near(limitVectorFeed({ ...limits, maxAcceleration: [100, 100, 100, 1] }), 13 / 24);
  near(limitVectorFeed({ ...limits, maxDeceleration: [100, 100, 100, 1] }), 13 / 48);
});

test('pulse frequency cap uses pulse/unit and physical axis derivative', () => {
  near(limitVectorFeed({ ...limits, pulseHz: [2e6, 2e6, 2e6, 100] }), 13 / 120);
});

test('inactive axes do not lower the vector speed', () => {
  near(limitVectorFeed({ ...limits, maxVelocity: [100, 100, 0.0001, 100] }), 10);
});

test('invalid units, zero accel time and nonfinite input are rejected', () => {
  assert.throws(() => metricLength([1, 2, 3], 'joint_units'), /four/);
  assert.throws(() => metricLength([1, 2, 3, Infinity], 'joint_units'), /finite/);
  assert.throws(() => metricLength([1, 2, 3, 4], 'pulse_space', [1, 1, 0, 1]), /positive/);
  assert.throws(() => tProfile(1, 1, 0, 1), /positive/);
  assert.throws(() => tProfile(-1, 1, 1, 1), /nonnegative/);
  assert.throws(() => metricLength([1, 2, 3, 4], 'auto'), /metric/);
});

test('single-shot is zero in both latch API families', () => {
  for (const family of ['legacy_axis', 'channel_20170308']) {
    const p = latchProfile(family, { mode: 'single', edge: 'falling', source: 'commanded' });
    assert.equal(p.captureModeCode, 0);
    assert.equal(p.edgeCode, 0);
    assert.equal(p.sourceCode, 0);
    assert.equal(p.filter, 0);
  }
});

test('continuous latch enums differ and must not be interchanged', () => {
  const args = { mode: 'continuous', edge: 'rising', source: 'encoder' };
  assert.equal(latchProfile('legacy_axis', args).captureModeCode, 2);
  assert.equal(latchProfile('channel_20170308', args).captureModeCode, 1);
});

test('both-edge is supported only in the documented new latch family', () => {
  const args = { mode: 'single', edge: 'both', source: 'commanded' };
  assert.throws(() => latchProfile('legacy_axis', args), /edge/);
  assert.equal(latchProfile('channel_20170308', args).edgeCode, 2);
});

test('model name is not sufficient to choose latch runtime and unknown options fail', () => {
  const args = { mode: 'single', edge: 'falling', source: 'commanded' };
  assert.throws(() => latchProfile('SMC604-BAS', args), /family/);
  assert.throws(() => latchProfile('auto', args), /family/);
  assert.throws(() => latchProfile('legacy_axis', { ...args, source: 'auto' }), /source/);
  assert.throws(() => latchProfile('legacy_axis', { ...args, mode: 'auto' }), /mode/);
});
