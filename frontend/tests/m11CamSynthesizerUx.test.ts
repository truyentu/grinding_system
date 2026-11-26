import assert from "node:assert/strict";
import test from "node:test";

import { CAM_SYNTHESIS_ARTIFACT_KINDS } from "../src/types/sim.ts";
import {
  buildCamSynthesisArtifactUrl,
  normalizeEndfaceSynthesisInputs,
} from "../src/utils/certificationHelpers.ts";
import { parseEmbedQueryParams } from "../src/utils/embedBridge.ts";

test("M11 CAM_SYNTHESIS_ARTIFACT_KINDS exposes nc, smc606, json, markdown, and stl downloads", () => {
  assert.deepEqual(CAM_SYNTHESIS_ARTIFACT_KINDS, [
    "nc",
    "smc606",
    "json",
    "markdown",
    "stl",
  ]);
  assert.equal(
    buildCamSynthesisArtifactUrl("mr_ae20_4axis_grinder", "nc"),
    "/api/machines/mr_ae20_4axis_grinder/cam/latest/nc",
  );
  assert.equal(
    buildCamSynthesisArtifactUrl("custom_5axis_xyzbc_grinder", "smc606"),
    "/api/machines/custom_5axis_xyzbc_grinder/cam/latest/smc606",
  );
});

test("normalizeEndfaceSynthesisInputs clamps multi-pass Rough/Finish/Feed technology parameters safely", () => {
  const norm = normalizeEndfaceSynthesisInputs({
    roughPassesRaw: "2",
    finishPassesRaw: "1",
    cutFeedRaw: "240",
    sparkOutPassesRaw: "1",
    roughStockRaw: "0.10",
  });
  assert.equal(norm.rough_passes, 2);
  assert.equal(norm.finish_passes, 1);
  assert.equal(norm.spark_out_passes, 1);
  assert.equal(norm.rough_stock_mm, 0.1);
  assert.equal(norm.cut_feed_mm_min, 240);
  assert.equal(norm.plunge_feed_mm_min, 120);

  // Fallback & clamping on malformed / extreme inputs
  const clamped = normalizeEndfaceSynthesisInputs({
    roughPassesRaw: "-5",
    finishPassesRaw: "0",
    cutFeedRaw: "abc",
  });
  assert.equal(clamped.rough_passes, 0);
  assert.equal(clamped.finish_passes, 1);
  assert.equal(clamped.cut_feed_mm_min, 240);
  assert.equal(clamped.plunge_feed_mm_min, 120);
});

test("?embed=true chrome-less behavior remains 100% intact with M11 CAM synthesizer additions", () => {
  const embed = parseEmbedQueryParams(
    "?embed=true&machine=mr_ae20_4axis_grinder&camera=ISO_FRONT_RIGHT&hud=minimal",
  );
  assert.equal(embed.embed, true);
  assert.equal(embed.machine, "mr_ae20_4axis_grinder");
  assert.equal(embed.camera, "ISO_FRONT_RIGHT");
  assert.equal(embed.hud, "minimal");
});
