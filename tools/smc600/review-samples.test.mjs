// Static checks only; these do not compile or execute the vendor BASIC dialect.
import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';

const lineUrl = new URL('../../examples/smc600/hmi_line_review.bas', import.meta.url);
const contiUrl = new URL('../../examples/smc600/conti_lookahead_review.bas', import.meta.url);
const active = text => text.split(/\r?\n/).map(x => x.split("'")[0]).join('\n');

test('review samples exit before machine operations by default', async () => {
  for (const url of [lineUrl, contiUrl]) {
    const src = active(await readFile(url, 'utf8'));
    assert.match(src, /ReviewOnly\s*=\s*1/i);
    assert.match(src, /If\s+ReviewOnly\s*=\s*1\s+Then\s*\n\s*Print[^\n]*\n\s*End\s*\n\s*EndIf/i);
    assert.doesNotMatch(src, /SMC(?:WriteSevonPin|SetALMMode|SetPositionUnit|SetEquiv|DefaultSet|HomeMove)\s*\(/i);
  }
});

test('HMI copy uses explicit time-profile API and no legacy context-sensitive motion', async () => {
  const src = active(await readFile(lineUrl, 'utf8'));
  assert.match(src, /SMCSetVectorProfileUnit\(Crd,0,JobFeed,JobTacc,JobTdec,0\)/i);
  assert.doesNotMatch(src, /\b(?:vacc|vdec|mpos|idle|axisstop|rapidstop|base)\b/i);
  assert.match(src, /SMCStopMulticoor\(Crd,/i);
});

test('HMI copy uses commit/ack and distinguishes stopped from completed', async () => {
  const src = active(await readFile(lineUrl, 'utf8'));
  assert.match(src, /RequestSeq=modbus_reg\(200\)/i);
  assert.match(src, /modbus_reg\(201\)=RequestSeq/i);
  assert.match(src, /SMCGetStopReason\(/i);
  assert.match(src, /JobState=5/i);
  assert.doesNotMatch(src, /cmdtemp=modbus_reg\(1\)\s+modbus_reg\(1\)=0/i);
});

test('lookahead copy prefills before start and does not request an S profile', async () => {
  const src = active(await readFile(contiUrl, 'utf8'));
  assert.doesNotMatch(src, /SMCSetVectorSprofile/i);
  assert.ok(src.indexOf('SMCLineUnit(') < src.indexOf('SMCContiStartList('));
  assert.match(src, /SMCGetStopReason\(/i);
  assert.match(src, /SMCContiGetRunState\(/i);
  assert.match(src, /SMCContiRemainSpace\(/i);
});
