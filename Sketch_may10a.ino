// ── INCLUDES ──────────────────────────────────────────────────────
#include <Wire.h>           // I2C (built-in)
#include <MPU6050_light.h>  // Absolute angle fusion: pitch & roll
#include <BleMouse.h>       // BLE HID mouse over Bluetooth

// ── PIN DEFINITIONS ───────────────────────────────────────────────
#define PIN_BTN_LEFT   4    // GPIO4  — Left-click  push button
#define PIN_BTN_RIGHT  14    // GPIO14  — Right-click push button
#define PIN_SDA        21   // GPIO21 — I2C Data  (MPU6050 SDA)
#define PIN_SCL        22   // GPIO22 — I2C Clock (MPU6050 SCL)

// ─────────────────────────────────────────────────────────────────
//  LASER TUNING PARAMETERS
//  Adjust these to match your screen and personal preference.
// ─────────────────────────────────────────────────────────────────

// Virtual screen resolution — set to YOUR monitor's resolution
// so the cursor travels edge-to-edge naturally.
static const int VIRT_W = 1920;
static const int VIRT_H = 1080;

// Working tilt angle range (degrees, half-range = ± value).
// Tilting ± this many degrees maps to the FULL screen edge.
// Smaller value  →  more sensitive  (less tilt needed)
// Larger  value  →  less  sensitive  (more tilt needed)
static const float PITCH_RANGE = 6.5f;   // Vertical  tilt  (up / down)
static const float ROLL_RANGE  = 6.5f;   // Horizontal tilt (left / right)

// Exponential smoothing factor for the angle signal.
// Removes hand tremor. Range: 0.05 (very smooth) → 1.0 (raw).
// Lowered to 0.15 for calmer, more stable cursor movement during aiming.
//   Cursor jitters?     → lower value (e.g. 0.10)
//   Cursor feels laggy? → higher value (e.g. 0.35)
static const float SMOOTH = 0.11f;

// Maximum cursor pixels moved per BLE packet.
// Prevents the cursor from flying wildly on sudden jerks.
static const int MAX_DELTA = 100;

// Polling interval in milliseconds. 10 ms = 100 Hz.
// Do not go below 5 ms — MPU6050 update rate limit.
static const uint8_t LOOP_MS = 10;

// ─────────────────────────────────────────────────────────────────

// ── OBJECT INSTANCES ──────────────────────────────────────────────
// BLE device name shown during laptop Bluetooth pairing
BleMouse bleMouse("ESP32 AirMouse", "ESP32-DIY", 100);
MPU6050  mpu(Wire);

// ── STATE ─────────────────────────────────────────────────────────
static float smoothX     = 0.0f;          // Filtered pitch angle
static float smoothY     = 0.0f;          // Filtered roll  angle
static int   prevVirtX   = VIRT_W / 2;   // Virtual cursor X (start at center)
static int   prevVirtY   = VIRT_H / 2;   // Virtual cursor Y (start at center)
static bool  firstFrame  = true;          // Prevents jump on first frame
static bool  prevBtn      = HIGH;         // Debounce state for left button
static bool  prevBtnRight = HIGH;         // Debounce state for right button
static bool  cursorFrozen = false;        // True while either button is held — stops cursor drift

// ── UTILITY: float-precision map ─────────────────────────────────
// Arduino's built-in map() truncates to int — we need float here.
inline float fmap(float x,
                  float in_min,  float in_max,
                  float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// ═════════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("╔═══════════════════════════════╗");
  Serial.println("║  ESP32 AirMouse — Laser Mode  ║");
  Serial.println("╚═══════════════════════════════╝");

  // ── I2C bus ──────────────────────────────────────────────────
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);  // 400 kHz Fast Mode

  // ── MPU6050 initialisation ───────────────────────────────────
  Serial.print("Initialising MPU6050 ... ");
  byte status = mpu.begin();
  uint8_t attempt = 0;

  while (status != 0) {
    attempt++;
    Serial.printf("FAIL (code %d)  attempt %u/10 — check wiring!\n",
                  status, attempt);
    if (attempt >= 10) {
      Serial.println();
      Serial.println("FATAL: MPU6050 not responding.");
      Serial.println("Verify:  VCC→3.3V  GND→GND  SDA→G21  SCL→G22  AD0→GND");
      for (;;) delay(1000);   // halt — no recovery possible
    }
    delay(600);
    status = mpu.begin();
  }
  Serial.println("OK");

  // ── Offset calibration ───────────────────────────────────────
  // The device must be PERFECTLY FLAT and STILL for 3 seconds.
  // This zeros the angle reference so "neutral" = cursor centre.
  Serial.println();
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.println("  CALIBRATION STARTING");
  Serial.println("  Place device FLAT & STILL now.");
  Serial.println("  Do NOT touch it for 3 seconds.");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");

  for (int i = 3; i >= 1; i--) {
    Serial.printf("  Calibrating in %d...\n", i);
    delay(1000);
  }
  mpu.calcOffsets(true, true);   // Calibrate gyro (true) + accel (true)
  Serial.println("  Calibration DONE  ✓");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.println();

  // ── Left-click button ────────────────────────────────────────
  pinMode(PIN_BTN_LEFT,  INPUT_PULLUP);
  Serial.println("Button GPIO4 ready  (internal pull-up ON)  ← Left  click");

  // ── Right-click button ───────────────────────────────────────
  pinMode(PIN_BTN_RIGHT, INPUT_PULLUP);
  Serial.println("Button GPIO14 ready  (internal pull-up ON)  ← Right click");

  // ── BLE Mouse ────────────────────────────────────────────────
  bleMouse.begin();
  Serial.println("BLE advertising as \"ESP32 AirMouse\"");
  Serial.println("→ Open Bluetooth on your laptop and pair now.");
  Serial.println("→ No PIN required.\n");
}

// ═════════════════════════════════════════════════════════════════
void loop() {
  const unsigned long t_start = millis();

  // Always update the complementary filter (keeps angles accurate)
  mpu.update();

  // ── Only send HID data when a host is connected ───────────────
  if (bleMouse.isConnected()) {

    // ────────────────────────────────────────────────────────────
    //  STEP 1 — Read absolute fused angles from MPU6050_light
    //
    //  getAngleX()  =  Pitch  (nose tilts up / down)
    //  getAngleY()  =  Roll   (device tilts left / right)
    //
    //  These are ABSOLUTE angles, not rates.
    //  The accelerometer continuously corrects the gyro,
    //  so they NEVER drift over time.
    // ────────────────────────────────────────────────────────────
    const float rawPitch = mpu.getAngleX();   // degrees, vertical
    const float rawRoll  = mpu.getAngleY();   // degrees, horizontal

    // ────────────────────────────────────────────────────────────
    //  STEP 2 — Exponential low-pass filter
    //
    //  Formula:  smooth = α·raw + (1−α)·prev_smooth
    //  Effect:   dampens tremor / jitter without adding much lag
    // ────────────────────────────────────────────────────────────
    if (firstFrame) {
      // Seed filter with current angle — prevents jump on first frame
      smoothX    = rawPitch;
      smoothY    = rawRoll;
      firstFrame = false;
    } else {
      smoothX = SMOOTH * rawPitch + (1.0f - SMOOTH) * smoothX;
      smoothY = SMOOTH * rawRoll  + (1.0f - SMOOTH) * smoothY;
    }

    // ────────────────────────────────────────────────────────────
    //  STEP 3 — Map filtered angles → virtual screen coordinate
    //
    //  Clamp angle to working range, then linearly map to pixels.
    //
    //  Pitch:  −PITCH_RANGE°  =  top edge   (Y = 0)
    //          +PITCH_RANGE°  =  bottom edge (Y = VIRT_H)
    //
    //  Roll:   −ROLL_RANGE°   =  left edge   (X = 0)
    //          +ROLL_RANGE°   =  right edge  (X = VIRT_W)
    // ────────────────────────────────────────────────────────────
    const float cPitch = constrain(smoothX, -PITCH_RANGE,  PITCH_RANGE);
    const float cRoll  = constrain(smoothY, -ROLL_RANGE,   ROLL_RANGE);

    const int newVirtX = (int) fmap(cRoll,   -ROLL_RANGE,  ROLL_RANGE,  0, VIRT_W);
    const int newVirtY = (int) fmap(cPitch, -PITCH_RANGE, PITCH_RANGE,  0, VIRT_H);

    // ────────────────────────────────────────────────────────────
    //  STEP 4 — Compute delta (relative BLE HID mouse move)
    //
    //  Movement is FROZEN while the button is held down.
    //  This prevents the cursor from drifting during a click.
    //
    //  prevVirtX/Y is NOT updated while frozen, so the cursor
    //  resumes from the exact same pixel after the button is released.
    // ────────────────────────────────────────────────────────────
    if (!cursorFrozen) {
      int dx = newVirtX - prevVirtX;
      int dy = newVirtY - prevVirtY;

      // Safety clamp — prevents huge jumps on sudden large movements
      dx = constrain(dx, -MAX_DELTA, MAX_DELTA);
      dy = constrain(dy, -MAX_DELTA, MAX_DELTA);

      if (dx != 0 || dy != 0) {
        bleMouse.move((int8_t)dx, (int8_t)dy, 0);
      }

      // Only persist virtual position when cursor is free to move
      prevVirtX = newVirtX;
      prevVirtY = newVirtY;
    }
    // When frozen: prevVirtX/Y are NOT updated — cursor resumes from same spot

    // ────────────────────────────────────────────────────────────
    //  STEP 5 — Left-click button (edge-detect, no timer debounce)
    //
    //  INPUT_PULLUP:  not pressed = HIGH,  pressed = LOW
    //  We detect falling edge  → press,  rising edge → release
    //
    //  On PRESS:   cursorFrozen = true  — cursor is pinned in place.
    //  On RELEASE: cursorFrozen = false — smooth filter is re-seeded
    //              to the current raw angle so no lurch occurs when
    //              the cursor resumes movement.
    // ────────────────────────────────────────────────────────────
    const bool curBtn = digitalRead(PIN_BTN_LEFT);

    if (curBtn == LOW && prevBtn == HIGH) {
      cursorFrozen = true;                    // ← LOCK cursor position
      bleMouse.press(MOUSE_LEFT);
      Serial.println("[CLICK] LEFT  press   — cursor FROZEN");

    } else if (curBtn == HIGH && prevBtn == LOW) {
      bleMouse.release(MOUSE_LEFT);
      cursorFrozen = false;                   // ← UNLOCK cursor position

      // Re-seed the smooth filter to the current live angle.
      // This prevents angle-accumulation from causing a lurch
      // the moment the cursor resumes movement after the click.
      smoothX   = mpu.getAngleX();
      smoothY   = mpu.getAngleY();
      prevVirtX = (int) fmap(constrain(smoothY, -ROLL_RANGE,  ROLL_RANGE),
                             -ROLL_RANGE,  ROLL_RANGE,  0, VIRT_W);
      prevVirtY = (int) fmap(constrain(smoothX, -PITCH_RANGE, PITCH_RANGE),
                             -PITCH_RANGE, PITCH_RANGE, 0, VIRT_H);

      Serial.println("[CLICK] LEFT  release — cursor RESUMED");
    }
    prevBtn = curBtn;

    // ────────────────────────────────────────────────────────────
    //  STEP 6 — Right-click button (same edge-detect pattern)
    //
    //  Wired identically to the left button on GPIO5.
    //  Cursor is frozen while held — same stable-click behaviour.
    // ────────────────────────────────────────────────────────────
    const bool curBtnRight = digitalRead(PIN_BTN_RIGHT);

    if (curBtnRight == LOW && prevBtnRight == HIGH) {
      cursorFrozen = true;                    // ← LOCK cursor position
      bleMouse.press(MOUSE_RIGHT);
      Serial.println("[CLICK] RIGHT press   — cursor FROZEN");

    } else if (curBtnRight == HIGH && prevBtnRight == LOW) {
      bleMouse.release(MOUSE_RIGHT);
      cursorFrozen = false;                   // ← UNLOCK cursor position

      // Re-seed filter so cursor resumes without a lurch
      smoothX   = mpu.getAngleX();
      smoothY   = mpu.getAngleY();
      prevVirtX = (int) fmap(constrain(smoothY, -ROLL_RANGE,  ROLL_RANGE),
                             -ROLL_RANGE,  ROLL_RANGE,  0, VIRT_W);
      prevVirtY = (int) fmap(constrain(smoothX, -PITCH_RANGE, PITCH_RANGE),
                             -PITCH_RANGE, PITCH_RANGE, 0, VIRT_H);

      Serial.println("[CLICK] RIGHT release — cursor RESUMED");
    }
    prevBtnRight = curBtnRight;

    // ── Serial debug (uncomment to monitor live values) ──────────
    // Serial.printf(
    //   "Pitch:%7.2f  Roll:%7.2f  |  sX:%7.2f  sY:%7.2f"
    //   "  |  vX:%4d  vY:%4d  |  frozen:%d\n",
    //   rawPitch, rawRoll, smoothX, smoothY,
    //   newVirtX, newVirtY, (int)cursorFrozen);

  } else {
    // ── Waiting for BLE connection ────────────────────────────
    firstFrame    = true;           // Reset so no angle-jump on reconnect
    cursorFrozen  = false;          // Ensure freeze state is cleared
    prevBtn       = HIGH;           // Reset left-click debounce state
    prevBtnRight  = HIGH;           // Reset right-click debounce state
    prevVirtX     = VIRT_W / 2;
    prevVirtY     = VIRT_H / 2;

    static unsigned long lastMsg = 0;
    if (millis() - lastMsg > 2500) {
      Serial.println("Waiting for BLE host connection ...");
      lastMsg = millis();
    }
  }

  // ── Fixed-rate loop: maintain LOOP_MS interval ────────────────
  const unsigned long elapsed = millis() - t_start;
  if (elapsed < LOOP_MS) delay(LOOP_MS - elapsed);
}
