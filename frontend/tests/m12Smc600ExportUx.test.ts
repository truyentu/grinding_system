import assert from "node:assert/strict";
import test from "node:test";

import {
  CAM_SYNTHESIS_ARTIFACT_KINDS,
  SMC600_PACKAGE_ARTIFACT_KINDS,
} from "../src/types/sim.ts";
import {
  buildCamSynthesisArtifactUrl,
  buildSmc600PackageArtifactUrl,
  formatSmc600PackageBadge,
  isSmc600PackageReadyForExport,
} from "../src/utils/certificationHelpers.ts";
import { parseEmbedQueryParams } from "../src/utils/embedBridge.ts";

test("M12 SMC600_PACKAGE_ARTIFACT_KINDS exposes bas, hmi_recipe, bench_sil_json, and bench_sil_md without breaking M11 kinds", () => {
  assert.deepEqual(CAM_SYNTHESIS_ARTIFACT_KINDS, [
    "nc",
    "smc606",
    "json",
    "markdown",
    "stl",
  ]);
  assert.deepEqual(SMC600_PACKAGE_ARTIFACT_KINDS, [
    "bas",
    "hmi_recipe",
    "bench_sil_json",
    "bench_sil_md",
  ]);
  assert.equal(
    buildSmc600PackageArtifactUrl("mr_ae20_4axis_grinder", "bas"),
    "/api/machines/mr_ae20_4axis_grinder/cam/latest/bas",
  );
  assert.equal(
    buildSmc600PackageArtifactUrl("mr_ae20_4axis_grinder", "hmi_recipe"),
    "/api/machines/mr_ae20_4axis_grinder/cam/latest/hmi_recipe",
  );
  assert.equal(
    buildSmc600PackageArtifactUrl("custom_5axis_xyzbc_grinder", "bench_sil_md"),
    "/api/machines/custom_5axis_xyzbc_grinder/cam/latest/bench_sil_md",
  );
  assert.equal(
    buildCamSynthesisArtifactUrl("mr_ae20_4axis_grinder", "bench_sil_json"),
    "/api/machines/mr_ae20_4axis_grinder/cam/latest/bench_sil_json",
  );
});

test("isSmc600PackageReadyForExport and formatSmc600PackageBadge enforce grinder + PASS + ReviewOnly=1 + 9/9 SIL Bench Cases", () => {
  const pkgPass = {
    controller_family: "SMC604-BAS" as const,
    review_only: 1 as const,
    allow_live_hardware: false as const,
    hardware_connected: false as const,
    latch_family: "channel_20170308" as const,
    basic_sha256: "abc123",
    static_audit_pass: true,
    sdk_export_count: 1014,
    verified_smc_symbol_count: 16,
    hmi_total_steps: 48,
    bench_sil_status: "SIL_SIMULATED_PASS" as const,
    bench_sil_passed_cases: 9,
    bench_sil_total_cases: 9,
  };

  assert.equal(isSmc600PackageReadyForExport("grinder", "PASS", pkgPass), true);
  assert.equal(isSmc600PackageReadyForExport("grinder", "FAIL", pkgPass), false);
  assert.equal(
    isSmc600PackageReadyForExport("pressbrake", "PASS", pkgPass),
    false,
  );
  assert.equal(isSmc600PackageReadyForExport("grinder", "PASS", null), false);

  const badge = formatSmc600PackageBadge(pkgPass);
  assert.match(badge, /SMC600 BASIC \(ReviewOnly=1\) \+ 9\/9 SIL Bench Cases/);
});

test("?embed=true chrome-less behavior remains 100% intact with M12 SMC600 export additions", () => {
  const embed = parseEmbedQueryParams(
    "?embed=true&machine=custom_5axis_xyzbc_grinder&camera=FRONT_OPERATOR&hud=none",
  );
  assert.equal(embed.embed, true);
  assert.equal(embed.machine, "custom_5axis_xyzbc_grinder");
  assert.equal(embed.camera, "FRONT_OPERATOR");
  assert.equal(embed.hud, "none");
});
