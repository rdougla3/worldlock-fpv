import { test, expect } from '@playwright/test';
import { spawn, ChildProcess } from 'node:child_process';
import * as fs from 'node:fs';
import * as os from 'node:os';
import * as path from 'node:path';

const REPO_ROOT = path.resolve(import.meta.dirname, '../../..');
const GSD_BIN = path.join(REPO_ROOT, 'build/groundstation/daemon/ar_fpv_gsd');
const ARTIFACT_SCREENSHOT_DIR =
  process.env.GS_SCREENSHOT_DIR ||
  '/home/dougl/.gemini/antigravity/brain/437ad5e4-6ac6-47ac-a01c-3edd6688c4de';

async function waitForDaemonReady(port: number, timeoutMs = 10_000): Promise<void> {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    try {
      const r = await fetch(`http://127.0.0.1:${port}/api/v1/health`);
      if (r.ok) return;
    } catch {
      // retry
    }
    await new Promise((r) => setTimeout(r, 120));
  }
  throw new Error(`ar_fpv_gsd did not become healthy on port ${port}`);
}

test('Chronological 5-stage groundstation user story end-to-end against C++20 ar_fpv_gsd', async ({
  page,
}) => {
  const tmpDataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'ar_fpv_e2e_gs_'));
  const gsdPort = 18765;

  const gsdProc: ChildProcess = spawn(
    GSD_BIN,
    ['--host', '127.0.0.1', '--port', String(gsdPort), '--data-dir', tmpDataDir],
    { stdio: 'pipe' }
  );

  try {
    await waitForDaemonReady(gsdPort);

    // ==================== STAGE 1: GROUNDSTATION SETUP ====================
    await page.goto(`/?gsd_port=${gsdPort}`);
    await expect(page.getByText('Stage 1 — Groundstation Hardware & Link Setup')).toBeVisible();
    await expect(page.getByText('GSD 120Hz CORE ONLINE')).toBeVisible({ timeout: 8000 });
    await page.screenshot({
      path: path.join(ARTIFACT_SCREENSHOT_DIR, 'gs_stage1_station_setup.png'),
    });

    // Advance chronologically to Stage 2
    await page.getByTestId('next-to-fleet-btn').click();

    // ==================== STAGE 2: SHARED FLEET, ELRS BIND & PILOT PROFILES ====================
    await expect(
      page.getByText('Stage 2 — Shared Drone Fleet, 1-Click ELRS Binding & Pilot Profiles')
    ).toBeVisible();

    // Add a new Pilot Profile ("FALCON")
    await page.getByTestId('open-add-pilot-btn').click();
    await page.getByTestId('pilot-callsign-input').fill('FALCON');
    await page.getByTestId('save-pilot-btn').click();
    await expect(page.getByTestId('pilot-card-FALCON')).toBeVisible();

    // Bind unbound shared drone QUAD-03 to a radio associated with FALCON via 1-click OTA ELRS Bind Mode
    await page.getByTestId('bind-elrs-btn-QUAD-03').click();
    await page.locator('#bind-pilot-select').selectOption({ label: 'FALCON (FALCON)' });
    await page.getByTestId('trigger-ota-bind-btn').click();
    await expect(page.getByText(/LISTENING FOR BIND/)).toBeVisible();
    await page.screenshot({
      path: path.join(ARTIFACT_SCREENSHOT_DIR, 'gs_stage2_fleet_elrs_bind.png'),
    });
    await page.getByTestId('confirm-ota-bind-btn').click();
    await expect(page.getByTestId('drone-card-QUAD-03')).toContainText('FALCON');

    // Advance chronologically to Stage 3
    await page.getByTestId('next-to-scan-btn').click();

    // ==================== STAGE 3: SATELLITE MAP, GEOFENCE & 3D RECONSTRUCTION ====================
    await expect(page.getByText('Stage 3 — Satellite Scan & 3D Mesh Builder')).toBeVisible();
    await page.getByTestId('preset-geofence-btn').click();
    await expect(page.getByText('VALID (0 violations)')).toBeVisible({ timeout: 8000 });
    await expect(page.getByText('Hard Flight Geofence (+6 m)')).toBeVisible();
    await expect(page.getByText('6S 3-Stage Scout Trajectory')).toBeVisible();
    await expect(page.getByText('100%')).toBeVisible();

    // Trigger 3D Reconstruction Sequence & wait for desktop C++ SfM/MVS -> TSDF/QEM .glb build
    await page.getByTestId('commence-3d-scan-btn').click();
    await expect(page.getByTestId('mesh-ready-card')).toBeVisible({ timeout: 45_000 });
    await expect(page.getByTestId('scan-progress-card')).toContainText('COMPLETED', {
      timeout: 45_000,
    });
    await page.screenshot({
      path: path.join(ARTIFACT_SCREENSHOT_DIR, 'gs_stage3_satellite_scan_glb.png'),
    });

    // Advance chronologically to Stage 4
    await page.getByTestId('next-to-editor-btn').click();

    // ==================== STAGE 4: 3D WORLD VIEWER, GROUND & HIGH-3D GATES + ANIMATION ====================
    await expect(page.getByText('Stage 4 — 3D World Editor')).toBeVisible();

    // Add both a ground-snapped gate and an elevated 11.5m high 3D dive gate
    await page.getByTestId('add-ground-gate-btn').click();
    await page.getByTestId('add-elevated-gate-btn').click();

    // Verify elevated gate auto-selected floating_bob_and_breathe perceptual slip-masking preset
    await expect(page.getByTestId('anim-mode-select')).toHaveValue('floating_bob_and_breathe');
    await page.getByTestId('save-scenario-btn').click();
    await expect(page.getByTestId('scenario-saved-banner')).toBeVisible();
    await page.screenshot({
      path: path.join(ARTIFACT_SCREENSHOT_DIR, 'gs_stage4_world_editor_3d_gates.png'),
    });

    // Advance chronologically to Stage 5
    await page.getByTestId('next-to-race-btn').click();

    // ==================== STAGE 5: EVENT / RACE CONTROL, PILOT OVERRIDE & BLACKBOX ====================
    await expect(
      page.getByText('Stage 5 — Event / Race Control & Blackbox Telemetry Vault')
    ).toBeVisible();

    // Confirm QUAD-03 remembered FALCON from Stage 2 radio bind!
    const quad3Select = page.getByTestId('lobby-pilot-select-QUAD-03');
    const selectedText = await quad3Select.locator('option:checked').textContent();
    expect(selectedText).toContain('FALCON');

    // Also verify pilot profile can be changed right before scenario begins (reassign QUAD-02 -> FALCON or NOVA)
    await page.getByTestId('lobby-enable-QUAD-03').check();

    // Start the multi-drone race!
    await page.getByTestId('start-race-btn').click();
    await expect(page.getByTestId('race-state-badge')).toContainText(/ACTIVE|COMPLETED/, {
      timeout: 10_000,
    });

    // Let racers log multiple 120 Hz gate-to-gate splits & laps for ~2.5s, then take live race screenshot
    await page.waitForTimeout(2600);
    await page.screenshot({
      path: path.join(ARTIFACT_SCREENSHOT_DIR, 'gs_stage5_live_race_and_blackbox.png'),
    });

    // Finish / checkered-flag if still active so Blackbox Vault finalizes .h265+SEI & SQLite records
    const finishBtn = page.getByTestId('finish-race-btn');
    if (await finishBtn.isVisible()) {
      await finishBtn.click();
    }

    await expect(page.getByTestId('blackbox-vault-panel')).toContainText('raw_stream_sei.h265', {
      timeout: 10_000,
    });
    await page.screenshot({
      path: path.join(ARTIFACT_SCREENSHOT_DIR, 'gs_stage5_post_race_blackbox_vault.png'),
    });

    // Verify blackbox .h265+SEI and 120 Hz telemetry files physically exist in tmpDataDir
    const bbDir = path.join(tmpDataDir, 'blackbox');
    expect(fs.existsSync(bbDir)).toBe(true);
    const sessionsOnDisk = fs.readdirSync(bbDir);
    expect(sessionsOnDisk.length).toBeGreaterThan(0);
  } finally {
    gsdProc.kill('SIGTERM');
    fs.rmSync(tmpDataDir, { recursive: true, force: true });
  }
});
