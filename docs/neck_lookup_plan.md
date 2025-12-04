# Neck Lookup Table Integration Plan

## 1. Objectives
- Provide a feedforward map from desired `(pitch, roll)` (in degrees) to servo ticks `(servo2, servo3)`.
- Preserve existing PID loops for fine correction while improving response to large setpoint jumps.
- Store calibration data on the SD-card-backed filesystem once, reuse on boot, and fall back to PID-only if the file is missing or invalid.

## 2. Coordinate System & Grid
- Pitch range: `[-25°, +25°]`, step size `1°` \=> 51 samples.
- Roll range: `[-18°, +18°]`, step size `1°` \=> 37 samples.
- Grid indexing: row = pitch index (ascending), column = roll index (ascending).
- All inputs and outputs are clamped to the supported range before lookup.

## 3. Binary File Format (`/sdcard/neck/pose_lut.bin`)
| Offset | Field | Size | Notes |
| --- | --- | --- | --- |
| 0 | Magic `'NKTB'` | 4 | ASCII literal.
| 4 | Version | 2 | Start at `0x0001`.
| 6 | Header length | 2 | Bytes from start of file to first entry (fixed to 32 for now) for forward compatibility.
| 8 | Pitch min/step/count | 6 | `int16_t min_deg`, `uint8_t step_deg`, `uint8_t count`.
| 14 | Roll min/step/count | 6 | Same layout as pitch.
| 20 | Reserved | 8 | Zero-filled for future metadata.
| 28 | Table CRC32 | 4 | CRC of all entry bytes (little endian, IEEE 802.3).
| 32 | Entries | `count_pitch * count_roll * sizeof(Entry)` | Stored row-major: iterate pitch first, inside loop roll.

`Entry` layout per grid point:
```
struct Entry {
    uint16_t servo2_ticks;  // 1550-2500
    uint16_t servo3_ticks;  // 1550-2500
    uint16_t flags;         // bit0=valid sample, others reserved
};
```
- All integers are little-endian.
- If `flags & 0x1 == 0`, the entry is considered missing and will be interpolated/skipped during runtime.
- Additional metadata (temperature, timestamp, etc.) can reuse the reserved bytes without changing entry layout.

## 4. Calibration / Scan Routine
1. **Trigger**: expose a CLI/console command (e.g., `neck_scan start`) that spawns a dedicated FreeRTOS task.
2. **Motion order**: nested loops (roll outer, pitch inner). For each roll degree from -18 to +18:
   - Command roll target via PID until stable (|roll| error ≤ 0.5° for ≥2 s).
   - Sweep pitch targets from -25 to +25.
3. **Stability check**: reuse existing logging infrastructure. A point is marked valid when both pitch & roll remain within ±0.5° of the target for 2 s and servo currents stay within limits. Record the latest servo2/servo3 ticks.
4. **Data capture**: fill the in-RAM grid. If stabilization fails within 8 s, mark entry invalid and continue.
5. **Persistence**:
   - After full grid is filled, compute CRC32.
   - Write to temp file `pose_lut.bin.tmp` using `esp_vfs_fat` APIs, flush to disk, then atomically rename to `pose_lut.bin`.
   - Store a sidecar JSON summary (optional) for manual inspection.
6. **Aborting**: if user cancels command, delete temp file and revert to PID-only mode.

## 5. Runtime Loading & Validation
- During `INT_Neck_Control::init` (or a higher-level boot hook), attempt to open `/sdcard/neck/pose_lut.bin`.
- Validate header (magic, version, dimensions, step) and CRC32.
- If valid, load entries into RAM (approx. 51 * 37 * 6 bytes ≈ 11.3 KB) and mark lookup mode `AVAILABLE`.
- If invalid/missing, log warning and stay in `PID_ONLY` mode; no blocking retries.

## 6. Lookup + PID Fusion State Machine
States per axis pair:
1. `PID_ONLY`: default when table absent. Behavior identical to current firmware.
2. `TABLE_FEEDFORWARD`: when table is available and a new target pose arrives.
   - Clamp target to grid bounds.
   - Locate four surrounding nodes, check `flags`. If any node missing, fall back to `PID_ONLY` for that command.
   - Perform bilinear interpolation on servo ticks to obtain `(servo2_ff, servo3_ff)`.
   - Command servos immediately to the interpolated ticks (fast step) and latch state `PID_SETTLE`.
3. `PID_SETTLE`: allow PID loop to run normally but bias its integrator to zero around the new position. After measured pose enters ±0.8° of target for 0.5 s, transition back to `PID_READY` (an alias of `TABLE_FEEDFORWARD` waiting for next jump).
4. `ERROR`: triggered if lookup data fails CRC mid-run; resets to `PID_ONLY` and raises an alert.

Implementation hooks:
- Extend `INT_Neck_Control::Pose` pipeline to accept optional feedforward servo ticks.
- Before PID computation, if feedforward data is present, seed `last_servo2_ticks_` / `last_servo3_ticks_` with these values and reset PID integrators.
- Provide APIs:
  - `bool LoadPoseLookup(const char *path);`
  - `esp_err_t StartPoseCalibrationTask(const CalibrationOptions &opts);`
  - `void EnableLookupFeedforward(bool enable);`

## 7. Integrity & Maintenance
- Each file write includes CRC32 + magic validation to catch corruption.
- Periodic (e.g., weekly) health check task compares current PID steady-state servo ticks with lookup predictions; if deviation > 30 ticks on multiple points, flag table as stale.
- Provide CLI commands:
  - `neck_lut status` — show availability, CRC, timestamp.
  - `neck_lut scan` — run calibration.
  - `neck_lut delete` — remove file and revert to PID-only.

## 8. Next Steps
1. Define calibration task skeleton, CLI entry points, and shared data structures (`PoseLutHeader`, `PoseLutEntry`).
2. Implement SD-card read/write helpers with CRC32 (can reuse ESP-IDF `esp_crc32_le`).
3. Integrate loader into `INT_Neck_Control` and extend control loop with the FSM described above.
4. Provide diagnostics/logging to observe interpolation output vs. PID corrections during testing.
