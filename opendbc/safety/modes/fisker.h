#ifndef SAFETY_MODES_FISKER_H
#define SAFETY_MODES_FISKER_H

#include "opendbc/safety/declarations.h"

// Fisker Ocean — angle steering control, AUTOSAR "Short SecOC" on the
// actuator commands. Panda enforces signal-level bounds and rate limits; it does
// NOT validate the SecOC MAC (the car gateway does that, and the key lives in
// userspace). Panda validates counters + frequency + actuator limits.
//
// Buses: ADASBUS = bus 0.
//   TX  0x1D0  ADAS_LatCtrl_SteerAnReq    steering angle (SecOC)
//   TX  0x1C0  ADAS_LatCtrl activation    plain E2E, lateral activation/status
//   TX  0x52A  ICC settings spoof         bus 2 (to ADAS); plain E2E — see below
//   TX  0x5D0  0x1D0 candidates           bus 1, buffered for fisker_fwd_modify, never sent
//   TX  0x521  0x121 candidates           bus 1, Autospeed only (see below), never sent
//   RX  0x115  wheel speeds -> vehicle_moving
//   RX  0x318  vehicle speed + brake pedal
//   RX  0x1C2  EPS steering angle
//   RX  0x1C4  EPS driver torque
//   RX  0x313  ADAS ACC state (cruise engaged) — cam-side (bus 2)


// ICC_0x52A (ICC feature settings, 200 ms): openpilot reads the ICC's frame on bus 0 and
// re-sends it to the ADAS module on bus 2 with byte 4 overridden to enable ACC, keeping
// the ICC's own AliveCounter. The ICC's original is blocked bus 0 -> bus 2 only while
// openpilot's copies are flowing; if openpilot stops (crash, disabled), forwarding
// resumes so ADAS never actually loses 0x52A — just the "ACC enabled" overrides.
// 500 ms = 2.5 missed 200 ms cycles.
#define FISKER_ICC_RELAY_TIMEOUT_US 500000U

// The relay, candidate and hide windows: an event opens one, and it's open while its flag is set and its last event is
// under timeout_us old. Judged by timestamps alone, the 32-bit microsecond timer, which wraps every 71.6 min, would
// reopen it for timeout_us at every wrap (blocking the OEM's 0x1C0/0x1D0 or 0x52A, or reviving stale candidates), so
// fisker_close_windows shuts the flag of every window that has run out. It runs on each wheel-speed frame (0x115,
// 100 Hz) rather than in every hook: checking every window at the top of each hook made the panda about twice as slow
// per candidate and 1.3 times per forwarded frame (benkayuk, 63e71ca4). Both safety copies run it at the same safety_ts.
static void fisker_window_close(bool *open, uint32_t last, uint32_t timeout_us) {
  if (*open && (safety_get_ts_elapsed(safety_ts, last) >= timeout_us)) {
    *open = false;
  }
}

static bool fisker_window_open(bool open, uint32_t last, uint32_t timeout_us) {
  return open && (safety_get_ts_elapsed(safety_ts, last) < timeout_us);
}

static bool fisker_icc_relay_active(void) {
  return fisker_window_open(safety.fisker.icc_settings_active, safety.fisker.icc_settings_tx_last, FISKER_ICC_RELAY_TIMEOUT_US);
}

// ICC_0x35B (SVS view requests + BSD/DOW/APA/park-assist settings, ~5 Hz): openpilot re-sends
// the ICC's frame on bus 2 with ICC_0x35B_OVERRIDES applied. Same time-based relay as 0x52A,
// but seeded idle: this relay is optional (only runs when overrides are configured), so the
// OEM's own 0x35B flows through until openpilot actually starts emitting its copies.

static bool fisker_icc_0x35b_relay_active(void) {
  // Only block the OEM's 0x35B once openpilot has actually started sending its own copies
  // (seen flag), and only within the timeout since the last one. Without the seen gate a
  // zero-seeded timestamp would read as "recent" right after init and wrongly block.
  return fisker_window_open(safety.fisker.icc_0x35b_tx_seen, safety.fisker.icc_0x35b_tx_last, FISKER_ICC_RELAY_TIMEOUT_US);
}

// (EPS_0x1C2 spoof panda plumbing was removed again after on-vehicle testing showed
// the spoofed byte-6 override doesn't quiet the OEM ADAS "LKA not available" alerts
// in MADS/Both — probably because ADAS cross-references other EPS signals we don't
// touch (0x1C4 torque, 0x475 mode). The Python-side helper + E2E data_id are kept
// as-is in fiskercan.py for easy revival once we have reason to try again with a
// multi-signal spoof. See the commented block at the spoof call site in carcontroller.py.)

// Lateral TX relay: while openpilot is injecting 0x1D0/0x1C0, panda blocks OEM's own
// 0x1D0/0x1C0 from reaching the EPS (bus 2 → bus 0) so the EPS is fed from exactly one
// source. The timestamp is refreshed on every injected frame, so the relay stays active
// as long as we TX at 100 Hz (plus the short post-disengage fade). TIMEOUT sets how long
// after our LAST frame the OEM stream resumes to the EPS — i.e. the disengage handoff
// gap. It was 500 ms, which left the EPS unfed for up to ~500 ms after the fade ended
// (OEM blocked the whole time) and could fault it on the gap. 60 ms = 6 control ticks:
// long enough to ride out normal TX jitter during engagement (we never miss 6 ticks in
// a row on the CAN-locked 100 Hz loop), short enough that OEM resumes almost immediately
// after we stop — our counter is OEM's exact continuation, so OEM picks up at our_last+N
// for a tiny N, never a backward/duplicate value (on-vehicle 2026-10-19 user request).
#define FISKER_LAT_RELAY_TIMEOUT_US 60000U

static bool fisker_lat_relay_active(void) {
  return fisker_window_open(safety.fisker.lat_tx_active, safety.fisker.lat_tx_last, FISKER_LAT_RELAY_TIMEOUT_US);
}

// ---- 0x1D0 candidate substitution (race-free SecOC handover) --------------------
// The SecOC MAC lives in userspace, so panda can't re-stamp 0x1D0. But the SecOC
// counter/MAC collision at the OEM→openpilot handover is a hard race in Python
// (our first frame vs OEM's identical next frame). We fix it entirely in panda WITHOUT
// crypto: openpilot ships a small WINDOW of fully-stamped 0x1D0 payloads each tick as
// 0x5D0 on the unused bus 1 (the "candidate pool"). Panda buffers them keyed by the
// on-wire counter+reset-flag (byte 4). Then, instead of forwarding OEM's own bus-2
// 0x1D0 to the EPS, panda SUBSTITUTES our candidate that matches OEM's current byte 4
// (fisker_fwd_modify). Result: the EPS receives exactly one valid frame per OEM frame,
// on OEM's own counter, carrying our angle — so there is no duplicate/backward value at
// engage OR disengage, regardless of timing (proven in sim 2026-10-19). If no matching
// fresh candidate exists we emit nothing that frame (benign 1-frame gap), never a wrong
// counter. "Armed" = we received a candidate recently; stop sending → OEM resumes.
//
// Candidates are matched on byte 4 AND the E2E AliveCounter (byte 1 low nibble). Near the
// end of each GW reset window openpilot pre-stamps the first counters of the NEXT window,
// so the EPS keeps getting frames while the host is still catching up with OEM's counter
// restart. Which alive value those frames need depends on whether OEM's window ends on
// counter 100, 101 or 102, so openpilot sends one variant per possible end and panda keeps
// several per wire counter, emitting only the one whose alive matches OEM's frame.
#define FISKER_LAT_CANDIDATE_ADDR 0x5D0U
#define FISKER_CAND_FRESH_US   60000U   // a buffered candidate is usable this long
#define FISKER_CAND_ARM_US     60000U   // substitution armed while candidates keep arriving

#define FISKER_CAND_SLOTS      4U       // alive-counter variants kept per wire counter

typedef struct {
  uint32_t rx_ts;    // when captured
  uint8_t data[8];
  uint8_t byte4;     // on-wire counter+reset-flag this candidate was stamped for
  uint8_t alive;     // E2E AliveCounter this candidate was stamped for
  bool ok;           // passed its actuator check at capture (0x1D0: steer_angle_cmd_checks)
  bool used;         // slot holds a candidate
} FiskerCandidate;

// Keyed by wire counter = (byte4 >> 2) & 0x3F, then one slot per alive variant. At 8 KB together the pools don't
// fit the 2 KB MPU region that holds both safety copies, so unlike the rest of Fisker's state they aren't kept per
// copy: both copies share them. That's sound because storing is idempotent (the second copy finds the slot the
// first one filled and writes the same bytes, with the same safety_ts) and finding only reads, so both copies
// always see the same pools. What the pools don't get is the copies' cross-check.
static FiskerCandidate fisker_cand_pool[64][FISKER_CAND_SLOTS];        // 0x1D0 candidates
static FiskerCandidate fisker_accel_cand_pool[64][FISKER_CAND_SLOTS];  // 0x121 candidates (Autospeed)

// E2E AliveCounter, byte 1 low nibble on both 0x1D0 and 0x121
static uint8_t fisker_get_alive(const uint8_t *data) {
  return data[1] & 0x0FU;
}

static bool fisker_cand_fresh(const FiskerCandidate *c) {
  return c->used && (safety_get_ts_elapsed(safety_ts, c->rx_ts) < FISKER_CAND_FRESH_US);
}

// The slot for a new candidate: the one already holding the same byte 4 + alive, else an
// empty or stale one, else the oldest. (fisker_close_windows empties stale slots, so a candidate
// never outlives the timer's wrap.)
static FiskerCandidate *fisker_cand_slot(FiskerCandidate pool[64][FISKER_CAND_SLOTS], uint8_t byte4, uint8_t alive) {
  FiskerCandidate *slots = pool[(byte4 >> 2) & 0x3FU];
  FiskerCandidate *pick = NULL;
  for (uint32_t i = 0U; i < FISKER_CAND_SLOTS; i++) {
    if (slots[i].used && (slots[i].byte4 == byte4) && (slots[i].alive == alive)) {
      pick = &slots[i];
      break;
    }
  }
  if (pick == NULL) {
    for (uint32_t i = 0U; i < FISKER_CAND_SLOTS; i++) {
      if (!fisker_cand_fresh(&slots[i])) {
        pick = &slots[i];
        break;
      }
    }
  }
  if (pick == NULL) {
    pick = &slots[0];
    for (uint32_t i = 1U; i < FISKER_CAND_SLOTS; i++) {
      if (safety_get_ts_elapsed(safety_ts, slots[i].rx_ts) > safety_get_ts_elapsed(safety_ts, pick->rx_ts)) {
        pick = &slots[i];
      }
    }
  }
  return pick;
}

// Buffer one candidate frame in its pool.
static FiskerCandidate *fisker_cand_store(FiskerCandidate pool[64][FISKER_CAND_SLOTS], const CANPacket_t *msg, bool ok) {
  FiskerCandidate *c = fisker_cand_slot(pool, msg->data[4], fisker_get_alive(msg->data));
  for (int i = 0; i < 8; i++) {
    c->data[i] = msg->data[i];
  }
  c->byte4 = msg->data[4];
  c->alive = fisker_get_alive(msg->data);
  c->rx_ts = safety_ts;
  c->ok = ok;
  c->used = true;
  return c;
}

// The fresh candidate stamped for exactly this OEM frame: the FULL byte 4 (wire counter AND
// reset flag), so a candidate from the wrong GW-reset window is never emitted, and the alive
// counter, so the receiver's E2E sequence continues OEM's. NULL if there is none.
static const FiskerCandidate *fisker_cand_find(FiskerCandidate pool[64][FISKER_CAND_SLOTS], const CANPacket_t *oem) {
  const FiskerCandidate *slots = pool[(oem->data[4] >> 2) & 0x3FU];
  const FiskerCandidate *c = NULL;
  for (uint32_t i = 0U; i < FISKER_CAND_SLOTS; i++) {
    if (fisker_cand_fresh(&slots[i]) && (slots[i].byte4 == oem->data[4]) &&
        (slots[i].alive == fisker_get_alive(oem->data))) {
      c = &slots[i];
      break;
    }
  }
  return c;
}

// Empty a pool, so no candidate survives into the next time openpilot arms it.
static void fisker_cand_clear(FiskerCandidate pool[64][FISKER_CAND_SLOTS]) {
  for (uint32_t w = 0U; w < 64U; w++) {
    for (uint32_t i = 0U; i < FISKER_CAND_SLOTS; i++) {
      pool[w][i].used = false;
    }
  }
}

// Substitution stays armed while openpilot keeps sending candidates; the pool is emptied when it disarms.
static void fisker_pool_disarm(FiskerCandidate pool[64][FISKER_CAND_SLOTS], bool *armed, uint32_t last_rx) {
  bool was_armed = *armed;
  fisker_window_close(armed, last_rx, FISKER_CAND_ARM_US);
  if (was_armed && !*armed) {
    fisker_cand_clear(pool);
  }
}

static bool fisker_cand_armed(void) {
  return fisker_window_open(safety.fisker.cand_armed, safety.fisker.cand_last_rx, FISKER_CAND_ARM_US);
}

// Steering: raw CAN at 0.0625 deg/LSB, offset -780 deg. Raw 12480 == 0 deg.
#define FISKER_ANGLE_ZERO_CAN 12480
#define FISKER_MAX_ANGLE_CAN 9600   // 600 deg * 16 CAN/deg

// Accel: raw CAN at 0.0004882 m/s^2/LSB, offset -16 m/s^2. raw = (accel + 16) / 0.0004882
#define FISKER_ACCEL_MAX      35846  // +1.5 m/s^2 (CarControllerParams.ACCEL_MAX)
#define FISKER_ACCEL_MIN      25604  // -3.5 m/s^2 (CarControllerParams.ACCEL_MIN)


// Cruise sources. Cars with ACC coded run the ADAS module's full ACC (ADAS_0x313, bus 2);
// cars without it (ACC not coded) only have the VCU's basic hold-speed cruise
// (VCU_0x358, bus 0) — the source jos-technion's original port used. Both share the
// same enum (0=Off 1=Init 2=Standby 3=Active 4=Override 9/10=Failure; ADAS adds the
// standstill states 5/6/11). The VCU one only engages with FISKER_PARAM_SP_VCU_BASIC_CRUISE
// (the FiskerBasicCruise toggle); without it 0x358 isn't even an rx check.

static bool fisker_cc_engaged(int cc_state, bool adas) {
  bool engaged = (cc_state == 3) || (cc_state == 4);
  if (adas) {
    engaged = engaged || (cc_state == 5) || (cc_state == 6) || (cc_state == 11);
  }
  return engaged;
}

static void fisker_update_cruise(void) {
  bool engaged = fisker_cc_engaged(safety.fisker.adas_cc_state, true);
  if (safety_setup.fisker.vcu_basic_cruise) {
    engaged = engaged || fisker_cc_engaged(safety.fisker.vcu_cc_state, false);
  }
  pcm_cruise_check(engaged);
}

// ---- Autospeed: sunnypilot's acceleration in place of the car's own ACC request (0x121, bus 2 -> VCU) ----
// With FISKER_FLAG_AUTOSPEED (the FiskerAutospeed toggle, from benkayuk's port) sunnypilot does the longitudinal
// control, but the car's own ACC (the "Hydra") keeps running underneath: it still sends its 0x117/0x118 status and
// AEB frames and its own 0x121, so the VCU and ESP only ever hear one sender. The Hydra's ACC brakes and accelerates
// through 0x121 alone (route 00000015). Like steering, openpilot ships a window of fully-stamped 0x121 payloads as
// 0x521 on bus 1 (buffered, never sent), and fisker_fwd_modify swaps the one matching the Hydra's counters in for the
// Hydra's own frame on its way to the VCU, only when ALL of these hold:
//  * ACC Active (ADAS_Sts_ACC_ICC 3, not Override) or in its standstill wait (5) or go prompt (11), and controls
//    allowed. In the wait the ADAS holds the car and needs the driver to move off, but still reports longitudinal
//    control active to the VCU (ADAS_LgtCtrl_Sts 3), so Autospeed moves off itself
//  * both frames ADAS_LgtCtrl_AccelVld Valid
//  * the Hydra has not asked for AEB, brake pre-fill, a brake jerk or HBA on 0x118 in the last second: in an
//    emergency the car's own request always goes through
//  * the Hydra is not braking hard (below -1.5 m/s^2) and more than 0.3 m/s^2 harder than the candidate: Autospeed
//    never brakes less than the car's own ACC when it brakes hard (the ACC switched itself off when it asked -3.5
//    for a nearly stopped car while Autospeed was still at -2.7)
//  * the candidate is within FISKER_ACCEL_MIN..FISKER_ACCEL_MAX (-3.5..+1.5 m/s^2), checked when it's stored
//  * it is at most 0.1 m/s^2 (10 m/s^3) away from the last value forwarded, or from the last candidate forwarded
//    within 250 ms, so a missed frame resumes where it left off
// Otherwise the Hydra's own frame goes through untouched, as it does with the toggle off.
#define FISKER_ACCEL_CANDIDATE_ADDR  0x521U
#define FISKER_ACCEL_STEP            205      //  0.1 m/s^2 per 10 ms frame
#define FISKER_ACCEL_RESUME_US       250000U
#define FISKER_EMERGENCY_HOLD_US     1000000U
#define FISKER_ACCEL_HARD_BRAKE      29701    // -1.5 m/s^2
#define FISKER_ACCEL_BRAKE_MARGIN    615      //  0.3 m/s^2
#define FISKER_ACC_STATE_ACTIVE      3
#define FISKER_ACC_STATE_STANDSTILL  5        // the ADAS's standstill wait: it holds, and won't move off itself
#define FISKER_ACC_STATE_GO_PROMPT   11       // Standstill_GoNotification: still holding, asking the driver to move off

static int fisker_get_accel(const uint8_t *data) {
  return (data[2] << 8) | data[3];          // ADAS_LgtCtrl_AccelReq 23|16
}

static bool fisker_accel_valid(const uint8_t *data) {
  return ((data[1] >> 4) & 0x03U) == 1U;     // ADAS_LgtCtrl_AccelVld 13|2: 1 = Valid
}

// ADAS_0x118 (Hydra -> ESP): any AEB, brake pre-fill, brake jerk or hydraulic brake assist request opens the
// emergency window, in which the Hydra's own 0x121 always goes through (shut by fisker_close_windows)
static void fisker_track_emergency(const CANPacket_t *msg) {
  bool hba = (msg->data[3] & 0x07U) != 0U;               // ADAS_HBAReq 26|3
  bool jerk = (msg->data[4] & 0x03U) == 1U;              // ADAS_JerkReq 33|2
  bool prefill = ((msg->data[4] >> 4) & 0x03U) == 1U;    // ADAS_BrkPrefillReq 37|2
  bool aeb = (msg->data[5] & 0x0FU) != 0U;               // ADAS_AEB_ActvTyp 43|4
  if (hba || jerk || prefill || aeb) {
    safety.fisker.emergency_last = safety_ts;
    safety.fisker.emergency_active = true;
  }
}

static bool fisker_accel_step_ok(int accel, int ref) {
  return (accel >= (ref - FISKER_ACCEL_STEP)) && (accel <= (ref + FISKER_ACCEL_STEP));
}

static void fisker_autospeed_modify(CANPacket_t *to_send) {
  int hydra_accel = fisker_get_accel(to_send->data);
  int emitted = hydra_accel;
  int state = safety.fisker.adas_cc_state;
  bool acc_on = (state == FISKER_ACC_STATE_ACTIVE) || (state == FISKER_ACC_STATE_STANDSTILL) || (state == FISKER_ACC_STATE_GO_PROMPT);
  bool armed = fisker_window_open(safety.fisker.accel_cand_armed, safety.fisker.accel_cand_last_rx, FISKER_CAND_ARM_US);
  bool emergency = fisker_window_open(safety.fisker.emergency_active, safety.fisker.emergency_last, FISKER_EMERGENCY_HOLD_US);
  if (armed && safety.controls_allowed && acc_on && fisker_accel_valid(to_send->data) && !emergency) {
    const FiskerCandidate *c = fisker_cand_find(fisker_accel_cand_pool, to_send);
    if ((c != NULL) && c->ok) {
      int accel = fisker_get_accel(c->data);
      bool hydra_brakes_harder = (hydra_accel < FISKER_ACCEL_HARD_BRAKE) && (hydra_accel < (accel - FISKER_ACCEL_BRAKE_MARGIN));
      // accel_sub_seen: a substitution within FISKER_ACCEL_RESUME_US (the window shuts after it)
      bool step_ok = fisker_accel_step_ok(accel, safety.fisker.accel_last_fwd) ||
                     (fisker_window_open(safety.fisker.accel_sub_seen, safety.fisker.accel_last_sub_ts, FISKER_ACCEL_RESUME_US) &&
                      fisker_accel_step_ok(accel, safety.fisker.accel_last_sub));
      if (!hydra_brakes_harder && step_ok) {
        for (int i = 0; i < 8; i++) {
          to_send->data[i] = c->data[i];
        }
        emitted = accel;
        safety.fisker.accel_last_sub = accel;
        safety.fisker.accel_last_sub_ts = safety_ts;
        safety.fisker.accel_sub_seen = true;
      }
    }
  }
  safety.fisker.accel_last_fwd = emitted;
}

// ---- ADAS dash warning filter (0x317, bus 2 -> cluster) ----------------------------
// With ACC unlocked by the 0x52A spoof, every ACC switch-off (North, brake, gas) passes
// through ADAS_Sts_ACC_ICC 10 (Failure_irreversible) for 20-40 ms on its way to Standby, and
// ACC sits in 9/10 the whole time the car is out of a forward gear. Each time, the ADAS
// lights the cluster's yellow ADAS fault telltale (ADAS_SysFltWarnReq=1) for ~50 ms and
// shows "ACC fault" (ADAS_IDS_WarnTxtReq=7) with the fault chime, sometimes 5-6 s later
// (2026-10-28 drive). None of it is a real fault: ACC is back in Standby straight away.
// fisker_fwd_modify clears just those values on their way to the cluster while the episode
// is "hideable": ACC failed for under FISKER_ACC_FAIL_TRANSIENT_US, or the car is out of a
// forward gear. A failure that persists in D, a critical fault (SysFltWarnReq=2) and every
// other ADAS warning still reach the cluster unchanged. So does a failure ACC goes into straight
// from engaged (Active, Override, the standstill holds): that is ACC switching itself off, not
// the blip a switch-off passes through after Deactivation (7/8). Route 000000fa (Dec 22) went
// 3 -> 10 -> 7 -> 2 in a curve and its "ACC fault" text and chime were hidden, so nothing told
// the driver.
#define FISKER_ACC_FAIL_TRANSIENT_US  1000000U   // ACC failure longer than this in D is real
#define FISKER_ACC_TELLTALE_HIDE_US   1000000U   // telltale trails the failure by ~50 ms
#define FISKER_ACC_TEXT_HIDE_US      10000000U   // "ACC fault" text can follow up to ~6.3 s later
#define FISKER_ACC_FAULT_TEXT         7U         // ADAS_IDS_WarnTxtReq ACC_fault
#define FISKER_ADAS_FAULT_CHIME       3U         // ADAS_ChimeReq Fault_chime
#define FISKER_0x317_DATA_ID          205U       // E2E DataID of ADAS_0x317

static void fisker_update_acc_fault_filter(bool from_engaged) {
  uint32_t now = safety_ts;
  bool failing = (safety.fisker.adas_cc_state == 9) || (safety.fisker.adas_cc_state == 10);
  // Like carstate's debounce, the failure clock restarts outside a forward gear so the tail
  // after shifting back to D isn't counted as a persistent failure.
  if ((failing && !safety.fisker.acc_failing) || !safety.fisker.gear_forward) {
    safety.fisker.acc_fail_start = now;
    safety.fisker.acc_fail_long = false;
  }
  safety.fisker.acc_failing = failing;
  // latched, so the timer's wrap can't make a long failure look transient again; a failure straight
  // from engaged is ACC switching itself off, real from the start
  if (failing && (from_engaged || (safety_get_ts_elapsed(now, safety.fisker.acc_fail_start) >= FISKER_ACC_FAIL_TRANSIENT_US))) {
    safety.fisker.acc_fail_long = true;
  }
  bool transient = failing && !safety.fisker.acc_fail_long;
  if (!safety.fisker.gear_forward || transient) {
    safety.fisker.acc_fault_hideable = true;
    safety.fisker.acc_fault_hide_last = now;
  } else if (failing) {
    // a real ACC failure: let everything through, including a text we were already hiding
    safety.fisker.acc_fault_hideable = false;
    safety.fisker.acc_fault_text_hiding = false;
  } else {
  }
}

static bool fisker_acc_fault_hide_active(uint32_t window_us) {
  // window_us is at most FISKER_ACC_TEXT_HIDE_US, after which fisker_close_windows shuts the episode
  return safety.fisker.acc_fault_hideable && (safety_get_ts_elapsed(safety_ts, safety.fisker.acc_fault_hide_last) < window_us);
}

static uint8_t fisker_crc8_j1850(uint8_t data_id, const uint8_t *data, int len) {
  uint8_t crc = data_id;
  for (int i = 0; i < 8; i++) {
    crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1) ^ 0x1DU) : (uint8_t)(crc << 1);
  }
  for (int j = 0; j < len; j++) {
    crc ^= data[j];
    for (int i = 0; i < 8; i++) {
      crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1) ^ 0x1DU) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

// ---- Blind-spot dropout tracker (ADAS_0x314, bus 2 -> car) ---------------------------------
// A rear corner radar drops out for ~2 s at a time (CMRR_RL DTC "MRR - E2E Validation Error"),
// taking BSD (ADAS_BSDSts 4=Error), DOW (ADAS_DOW_Sts 4=Off_fault) and LCA (ADAS_LCA_Sts 7=Error)
// down with it, several times a minute in D and in P (2026-11-13 routes 09 and 0b). Each time the
// ADAS lights the yellow ADAS fault telltale (ADAS_SysFltWarnReq=1) for the dropout and shows
// "BSM/ELKA system fault" (ADAS_IDS_WarnTxtReq=13) with the fault chime, the text staying up ~3 s
// after it. The dash warning filter below hides those while the dropout is transient (under
// FISKER_BSD_FAIL_TRANSIENT_US). A dropout that persists shows its text and telltale again, and
// ADAS_0x314 itself reaches the car unchanged.
#define FISKER_BSD_FAIL_TRANSIENT_US  20000000U  // a dropout longer than this is real
#define FISKER_BSD_TELLTALE_HIDE_US    1000000U  // the telltale clears with the dropout
#define FISKER_BSD_TEXT_HIDE_US        5000000U  // the text can start after the dropout ends
#define FISKER_BSD_FAULT_TEXT          13U       // ADAS_IDS_WarnTxtReq BSM_ELKA_System_fault

static void fisker_update_bsd_filter(const CANPacket_t *msg) {
  uint32_t now = safety_ts;
  uint8_t lca = (msg->data[3] >> 3) & 0x0FU;  // ADAS_LCA_Sts 30|4
  uint8_t dow = (msg->data[5] >> 3) & 0x07U;  // ADAS_DOW_Sts 45|3
  uint8_t bsd = msg->data[6] & 0x07U;         // ADAS_BSDSts 50|3
  bool failing = (bsd == 4U) || (dow == 4U) || (lca == 7U);
  if (failing && !safety.fisker.bsd_failing) {
    safety.fisker.bsd_fail_start = now;
    safety.fisker.bsd_fail_long = false;
  }
  safety.fisker.bsd_failing = failing;
  // latched, so the timer's wrap can't make a long dropout look transient again
  if (failing && (safety_get_ts_elapsed(now, safety.fisker.bsd_fail_start) >= FISKER_BSD_FAIL_TRANSIENT_US)) {
    safety.fisker.bsd_fail_long = true;
  }
  if (failing && !safety.fisker.bsd_fail_long) {
    safety.fisker.bsd_hideable = true;
    safety.fisker.bsd_hide_last = now;
  } else if (failing) {
    // a real dropout: let its warnings through, including a text we were already hiding
    safety.fisker.bsd_hideable = false;
    safety.fisker.bsd_text_hiding = false;
  } else {
  }
}

static bool fisker_bsd_hide_active(uint32_t window_us) {
  // window_us is at most FISKER_BSD_TEXT_HIDE_US, after which fisker_close_windows shuts the dropout
  return safety.fisker.bsd_hideable && (safety_get_ts_elapsed(safety_ts, safety.fisker.bsd_hide_last) < window_us);
}

static void fisker_filter_dash_warnings(CANPacket_t *to_send) {
  uint8_t chime = (to_send->data[2] >> 3) & 0x1FU;   // ADAS_ChimeReq 23|5
  uint8_t text = to_send->data[3] & 0x3FU;           // ADAS_IDS_WarnTxtReq 29|6
  uint8_t telltale = (to_send->data[5] >> 6) & 0x03U;  // ADAS_SysFltWarnReq 47|2
  bool modified = false;

  if (text != FISKER_ACC_FAULT_TEXT) {
    safety.fisker.acc_fault_text_hiding = false;
  } else if (fisker_acc_fault_hide_active(FISKER_ACC_TEXT_HIDE_US)) {
    safety.fisker.acc_fault_text_hiding = true;
  } else {
  }
  if (text != FISKER_BSD_FAULT_TEXT) {
    safety.fisker.bsd_text_hiding = false;
  } else if (fisker_bsd_hide_active(FISKER_BSD_TEXT_HIDE_US)) {
    safety.fisker.bsd_text_hiding = true;
  } else {
  }
  if (safety.fisker.acc_fault_text_hiding || safety.fisker.bsd_text_hiding) {
    to_send->data[3] &= 0xC0U;
    modified = true;
  }
  if ((telltale == 1U) && (fisker_acc_fault_hide_active(FISKER_ACC_TELLTALE_HIDE_US) ||
                           fisker_bsd_hide_active(FISKER_BSD_TELLTALE_HIDE_US))) {
    to_send->data[5] &= 0x3FU;
    modified = true;
  }
  // the fault chime only goes with a warning we hid
  if (modified && (chime == FISKER_ADAS_FAULT_CHIME)) {
    to_send->data[2] &= 0x07U;
  }
  if (modified) {
    to_send->data[0] = fisker_crc8_j1850(FISKER_0x317_DATA_ID, &to_send->data[1], 7);
  }
}

// ---- LKA "warning only" telltale filter (0x31A, bus 2 -> cluster) --------------------------
// openpilot's 0x52A copy sets ICC_LKASetting to Warning_only (values.ICC_0x52A_OVERRIDES) so the
// ADAS never steers, only openpilot does. The ADAS then lights the amber LKA telltale
// (ADAS_ELKA_TelltaleReq 2, ELKA_LKA_Fault_Degraded), exactly as when the driver picks Warning only
// on the head unit (2026-11-13 route 00000012). fisker_fwd_modify clears that request while the
// ADAS is getting our copy with Warning_only and its LKA reports no error (ADAS_LKASts 8). A real
// LKA error and every other telltale reach the cluster unchanged.
#define FISKER_LKA_SETTING_WARNING_ONLY  1U
#define FISKER_LKA_STS_ERROR             8U       // ADAS_LKASts LKA_Error
#define FISKER_ELKA_TELLTALE_DEGRADED    2U       // ADAS_ELKA_TelltaleReq ELKA_LKA_Fault_Degraded
#define FISKER_0x31A_DATA_ID             55U      // E2E DataID of ADAS_0x31A
#define FISKER_LKA_SETTING_UNKNOWN       0xFFU

static void fisker_filter_lka_telltale(CANPacket_t *to_send) {
  uint8_t telltale = (to_send->data[7] >> 6) & 0x03U;  // ADAS_ELKA_TelltaleReq 63|2
  if ((telltale == FISKER_ELKA_TELLTALE_DEGRADED) && fisker_icc_relay_active() &&
      (safety.fisker.icc_lka_setting_sent == FISKER_LKA_SETTING_WARNING_ONLY) && (safety.fisker.lka_sts != FISKER_LKA_STS_ERROR)) {
    to_send->data[7] &= 0x3FU;
    to_send->data[0] = fisker_crc8_j1850(FISKER_0x31A_DATA_ID, &to_send->data[1], 7);
  }
}

// ---- East = "all off" while ACC and steering are engaged (0x514, bus 0 -> ADAS) ----------
// MFS_RiBtnEast engages ACC (and, through sunnypilot, steering) from Standby, but the car
// ignores it while ACC is engaged (route 00000028, 2 Nov 2026). North cancels ACC back to
// Standby. A press of East that starts while cruise is engaged AND sunnypilot's MADS is
// engaged (heartbeat) reaches the ADAS as a North press for as long as it is held, which
// cancels ACC; carstate reports it as the MADS button, so sunnypilot turns steering off.
// With ACC engaged but MADS off, East passes untouched (the car ignores it) and sunnypilot
// adds steering. Decided once per press, at its start.
#define FISKER_0x514_DATA_ID  0xC5U

static bool fisker_east_to_cancel(CANPacket_t *to_send) {
  bool east = ((to_send->data[4] >> 4) & 0x03U) != 0U;   // MFS_RiBtnEast 37|2
  if (east && !safety.fisker.east_prev) {
    safety.fisker.east_as_cancel = safety.cruise_engaged_prev && safety.heartbeat_engaged_mads;
  } else if (!east) {
    safety.fisker.east_as_cancel = false;
  } else {
  }
  safety.fisker.east_prev = east;
  if (safety.fisker.east_as_cancel) {
    to_send->data[4] &= 0xCFU;                                            // East released
    to_send->data[3] = (uint8_t)((to_send->data[3] & 0x9FU) | 0x20U);     // MFS_RiBtnNorth 30|2 = 1 (Pressed)
  }
  return safety.fisker.east_as_cancel;
}

// ---- South: the long press is sunnypilot's steering toggle, not the car's (0x514) ----------
// A short press of MFS_RiBtnSouth is the ADAS's follow-distance (time gap) button; it steps
// the gap ~100 ms into the press (route 00000028, 2 Nov 2026). A long press is sunnypilot's
// MADS toggle, but it starts as a short press, so it changed the gap as well. The ADAS now
// sees South only once the press has ended without turning long: the same number of
// Pressed frames, replayed right after release. A long press never reaches the ADAS. The
// gap still changes on a short press, just after release instead of during it. With Autospeed
// the short press is sunnypilot's following distance instead (carstate), and never reaches the
// ADAS either.
#define FISKER_SOUTH_MAX_FRAMES  10U   // replay cap (0x514 is 20 Hz; a tap is 1-3 frames)

static bool fisker_hold_south(CANPacket_t *to_send) {
  uint8_t south = to_send->data[4] & 0x03U;                // MFS_RiBtnSouth 33|2
  bool modified = false;
  if (south != 0U) {
    safety.fisker.south_replay = 0U;
    if ((south == 1U) && !safety.fisker.south_long) {
      if (safety.fisker.south_held < FISKER_SOUTH_MAX_FRAMES) {
        safety.fisker.south_held++;
      }
    } else {
      safety.fisker.south_long = true;
    }
    to_send->data[4] &= 0xFCU;
    modified = true;
  } else {
    if (!safety.fisker.south_long && (safety.fisker.south_held > 0U) && !safety_setup.fisker.autospeed) {
      safety.fisker.south_replay = safety.fisker.south_held;
    }
    safety.fisker.south_held = 0U;
    safety.fisker.south_long = false;
    if (safety.fisker.south_replay > 0U) {
      safety.fisker.south_replay--;
      to_send->data[4] |= 0x01U;
      modified = true;
    }
  }
  return modified;
}

// ---- ADASIS META fix-up (0x362, ICC bus 0 -> ADAS) ---------------------------------------
// The ADAS takes the unit of the speed-limit signs its camera reads from the head unit's map
// metadata, ICC_MetaSpdUnits. On UK cars the ICC sends that message blank (unit km/h, country
// 0, region 0, traffic on the right, map provider N/A; 2026-10-28 drive), so with auto speed on
// a 30 mph sign set ACC to 30 km/h (20 mph on the cluster) and ADAS_SpeedLimitUnit read KPH.
// fisker_fwd_modify rewrites these fields on their way to the ADAS, per the user's settings
// (FiskerSpeedLimitUnit, FiskerTrafficSide, FiskerCountryCode params -> current_safety_param_sp,
// applied at the next safety init). 0x362 has no E2E, so nothing needs re-stamping.
#define FISKER_META_UNIT_FOLLOW_DASH  0U   // ICC_DispVehSpdUnit (0x531), once one has been seen
#define FISKER_META_UNIT_MPH          1U
#define FISKER_META_UNIT_KMH          2U
#define FISKER_META_UNIT_PASSTHROUGH  3U
#define FISKER_META_SIDE_PASSTHROUGH  0U
#define FISKER_META_SIDE_LEFT         1U
#define FISKER_META_SIDE_RIGHT        2U
#define FISKER_UNIT_UNKNOWN 0xFFU

static void fisker_fixup_adasis_meta(CANPacket_t *to_send) {
  uint8_t unit = FISKER_UNIT_UNKNOWN;
  if (safety_setup.fisker.meta_unit_mode == FISKER_META_UNIT_FOLLOW_DASH) {
    unit = safety.fisker.dash_unit;
  } else if (safety_setup.fisker.meta_unit_mode == FISKER_META_UNIT_MPH) {
    unit = 1U;
  } else if (safety_setup.fisker.meta_unit_mode == FISKER_META_UNIT_KMH) {
    unit = 0U;
  } else {
  }
  if (unit == 1U) {
    to_send->data[7] |= 0x10U;                   // ICC_MetaSpdUnits 60|1: 1=mph
  } else if (unit == 0U) {
    to_send->data[7] &= (uint8_t)~0x10U;
  } else {
  }
  if (safety_setup.fisker.meta_side == FISKER_META_SIDE_LEFT) {
    to_send->data[4] &= 0x7FU;                   // ICC_MetaDrvSide 39|1: 0=left
  } else if (safety_setup.fisker.meta_side == FISKER_META_SIDE_RIGHT) {
    to_send->data[4] |= 0x80U;
  } else {
  }
  if (safety_setup.fisker.meta_country != 0U) {               // ICC_MetaCountryCode 1|10: byte 0 bits 1-0, byte 1
    to_send->data[0] = (uint8_t)((to_send->data[0] & 0xFCU) | ((safety_setup.fisker.meta_country >> 8) & 0x03U));
    to_send->data[1] = (uint8_t)(safety_setup.fisker.meta_country & 0xFFU);
  }
}

// ---- Right roller press = set ACC to the current speed (0x514, bus 0 -> ADAS) -----------------
// The Hydra reads a press of the right roller (MFS_RiRollPress) as "confirm the suggested speed",
// which does nothing with auto set speed. The roller itself steps the set speed: 1 unit = 1, 2 units
// = to the next multiple of 5, counted when the value changes; the set speed (ADAS_0x31C) shows a
// step ~150 ms later (2026-12-05 route a5). A press that starts with ACC Active or Override, and both
// the set speed and the dash speed (ICC_0x531) between 30 and 140 km/h (20 and 87 mph), reaches the
// ADAS as roller steps from the set speed to that dash speed instead: one step, then frames without,
// until the set speed has moved or FISKER_SET_STEP_WAIT frames went by; 2 units while 5 or more to
// go, else 1. The driver's own roller or buttons, ACC leaving Active/Override, reaching the speed,
// FISKER_SET_MAX_STEPS steps or FISKER_SET_MAX_FRAMES frames end it. The press never reaches the ADAS.
#define FISKER_SET_STEP_WAIT   8U     // 0x514 frames (20 Hz)
#define FISKER_SET_MAX_STEPS   30U
#define FISKER_SET_MAX_FRAMES  100U   // 5 s

static bool fisker_set_speed_ok(uint8_t speed) {
  bool mph = safety.fisker.dash_unit == 1U;
  uint8_t lo = mph ? 20U : 30U;
  uint8_t hi = mph ? 87U : 140U;
  return (speed >= lo) && (speed <= hi);
}

static bool fisker_press_to_set_current(CANPacket_t *to_send) {
  uint8_t up = to_send->data[5] & 0x07U;              // MFS_RiRollUp 42|3
  uint8_t dn = (to_send->data[5] >> 3) & 0x07U;       // MFS_RiRollDwn 45|3
  uint8_t press = (to_send->data[5] >> 6) & 0x03U;    // MFS_RiRollPress 47|2: 1=Pressed
  bool buttons = (((to_send->data[3] >> 5) & 0x03U) != 0U) || ((to_send->data[4] & 0x3FU) != 0U);  // North, South/West/East
  bool acc_on = fisker_cc_engaged(safety.fisker.adas_cc_state, false);
  bool modified = false;

  if ((press == 1U) && !safety.fisker.press_prev && acc_on && (up == 0U) && (dn == 0U) &&
      fisker_set_speed_ok(safety.fisker.set_speed) && fisker_set_speed_ok(safety.fisker.dash_speed)) {
    safety.fisker.press_ours = true;
    safety.fisker.set_target = safety.fisker.dash_speed;
    safety.fisker.set_frames = 0U;
    safety.fisker.set_steps = 0U;
    safety.fisker.set_wait = FISKER_SET_STEP_WAIT;
    safety.fisker.set_from = 0U;
    safety.fisker.set_stepped = false;
  }
  safety.fisker.press_prev = press != 0U;
  if (press == 0U) {
    safety.fisker.press_ours = false;
  } else if (safety.fisker.press_ours) {
    to_send->data[5] &= 0x3FU;
    modified = true;
  } else {
  }

  if (safety.fisker.set_target != 0U) {
    bool driver = (up != 0U) || (dn != 0U) || buttons;
    safety.fisker.set_frames++;
    if (driver || !acc_on || !fisker_set_speed_ok(safety.fisker.set_speed) || (safety.fisker.set_speed == safety.fisker.set_target) ||
        (safety.fisker.set_steps >= FISKER_SET_MAX_STEPS) || (safety.fisker.set_frames > FISKER_SET_MAX_FRAMES)) {
      safety.fisker.set_target = 0U;
      safety.fisker.set_stepped = false;
    } else if (!safety.fisker.set_stepped && ((safety.fisker.set_speed != safety.fisker.set_from) || (safety.fisker.set_wait >= FISKER_SET_STEP_WAIT))) {
      int diff = (int)safety.fisker.set_target - (int)safety.fisker.set_speed;
      uint8_t units = ((diff >= 5) || (diff <= -5)) ? 2U : 1U;
      if (diff > 0) {
        to_send->data[5] = (uint8_t)((to_send->data[5] & 0xF8U) | units);
      } else {
        to_send->data[5] = (uint8_t)((to_send->data[5] & 0xC7U) | (uint8_t)(units << 3));
      }
      safety.fisker.set_steps++;
      safety.fisker.set_from = safety.fisker.set_speed;
      safety.fisker.set_wait = 0U;
      safety.fisker.set_stepped = true;
      modified = true;
    } else {
      safety.fisker.set_stepped = false;
      safety.fisker.set_wait++;   // a step at FISKER_SET_STEP_WAIT resets it
    }
  }
  return modified;
}

static void fisker_fixup_mfs(CANPacket_t *to_send) {
  // the roller first: it reads the driver's own buttons, before East/South are rewritten
  bool modified = fisker_press_to_set_current(to_send);
  modified = fisker_east_to_cancel(to_send) || modified;
  modified = fisker_hold_south(to_send) || modified;
  if (modified) {
    to_send->data[0] = fisker_crc8_j1850(FISKER_0x514_DATA_ID, &to_send->data[1], 7);
  }
}

// Shut every window that has run out (see fisker_window_close), and empty the stale candidates of one wire counter of
// each pool (all 64 every 0.64 s). Run on each wheel-speed frame (0x115, 100 Hz).
static void fisker_close_windows(void) {
  fisker_window_close(&safety.fisker.icc_settings_active, safety.fisker.icc_settings_tx_last, FISKER_ICC_RELAY_TIMEOUT_US);
  fisker_window_close(&safety.fisker.icc_0x35b_tx_seen, safety.fisker.icc_0x35b_tx_last, FISKER_ICC_RELAY_TIMEOUT_US);
  fisker_window_close(&safety.fisker.lat_tx_active, safety.fisker.lat_tx_last, FISKER_LAT_RELAY_TIMEOUT_US);
  fisker_pool_disarm(fisker_cand_pool, &safety.fisker.cand_armed, safety.fisker.cand_last_rx);
  fisker_pool_disarm(fisker_accel_cand_pool, &safety.fisker.accel_cand_armed, safety.fisker.accel_cand_last_rx);
  fisker_window_close(&safety.fisker.accel_sub_seen, safety.fisker.accel_last_sub_ts, FISKER_ACCEL_RESUME_US);
  fisker_window_close(&safety.fisker.emergency_active, safety.fisker.emergency_last, FISKER_EMERGENCY_HOLD_US);
  fisker_window_close(&safety.fisker.acc_fault_hideable, safety.fisker.acc_fault_hide_last, FISKER_ACC_TEXT_HIDE_US);
  fisker_window_close(&safety.fisker.bsd_hideable, safety.fisker.bsd_hide_last, FISKER_BSD_TEXT_HIDE_US);
  uint32_t w = safety.fisker.sweep_row;
  for (uint32_t i = 0U; i < FISKER_CAND_SLOTS; i++) {
    if (!fisker_cand_fresh(&fisker_cand_pool[w][i])) {
      fisker_cand_pool[w][i].used = false;
    }
    if (!fisker_cand_fresh(&fisker_accel_cand_pool[w][i])) {
      fisker_accel_cand_pool[w][i].used = false;
    }
  }
  safety.fisker.sweep_row = (uint8_t)((w + 1U) & 0x3FU);
}

static void fisker_rx_hook(const CANPacket_t *msg) {
  if ((msg->bus == 0U) && (msg->addr == 0x115U)) {
    fisker_close_windows();
  }
  if (msg->bus == 0U) {
    // EPS_0x1C2: measured steering wheel angle (BE 16-bit @ start 23 -> bytes 2,3).
    if (msg->addr == 0x1C2U) {
      int raw = (msg->data[2] << 8) | msg->data[3];
      update_sample(&safety.angle_meas, raw - FISKER_ANGLE_ZERO_CAN);

      // While openpilot is NOT injecting steering (OEM 0x1D0 passing through to the EPS),
      // keep the angle rate-limiter's baseline tracking the measured wheel angle. The
      // generic reset in steer_angle_cmd_checks only fires when controls aren't allowed,
      // but on this port cruise (controls_allowed) stays on through the not-steering
      // window, so without this desired_angle_last freezes at the last commanded value.
      // At re-engage the rate check would then crawl from that stale value and reject
      // every candidate for ~10 frames — the EPS sees the gap and aborts (observed
      // on-vehicle 2026-10-25: engage bursts of dropped frames with controlsAllowed=True
      // and a tiny commanded-vs-measured gap). Syncing to measured whenever we're not
      // armed makes the first re-engage command land within one frame's rate limit.
      if (!fisker_cand_armed()) {
        safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -FISKER_MAX_ANGLE_CAN, FISKER_MAX_ANGLE_CAN);
      }
    }

    // EPS_0x1C4: driver steering torque magnitude (BE 12-bit @ start 23 -> bytes 2, hi-nibble 3).
    if (msg->addr == 0x1C4U) {
      int torque = (msg->data[2] << 4) | (msg->data[3] >> 4);
      update_sample(&safety.torque_driver, torque);
    }

    // ESP_0x318: vehicle speed (BE 16-bit @ start 47 -> bytes 5,6, 0.1 km/h) + brake pedal.
    if (msg->addr == 0x318U) {
      float speed = ((msg->data[5] << 8) | msg->data[6]) * 0.1f * KPH_TO_MS;
      UPDATE_VEHICLE_SPEED(speed);
      safety.brake_pressed = ((msg->data[1] >> 6) & 0x1U) != 0U;  // ESP_BrkPedlSts @ bit 14
    }

    // ESP_0x115: front-right wheel speed (BE 14-bit @ start 21) -> vehicle_moving.
    if (msg->addr == 0x115U) {
      int whl_rf = ((msg->data[1] & 0x3FU) << 8) | msg->data[2];
      safety.vehicle_moving = whl_rf > 0;
    }

    // VCU_0x358: VCU basic cruise state (VCU_Sts_CC_ICC, 4-bit @ start 35 -> data[4]
    // low nibble). The only cruise on cars without ACC coded; only an rx check (so only
    // reaching this hook) with FISKER_PARAM_SP_VCU_BASIC_CRUISE.
    if (msg->addr == 0x358U) {
      safety.fisker.vcu_cc_state = msg->data[4] & 0x0FU;
      fisker_update_cruise();
    }

    // MFS_0x514: MFSS steering-wheel buttons. MFS_RiBtnSouth (2-bit @ start 33, big-endian
    // -> byte 4 bits 0,1) is sunnypilot's MADS engage/disengage toggle. Values are
    // 0=No_Pressed, 1=Pressed(short), 2=Long_Press, 3=Reserved. We ONLY treat the long
    // press as the MADS trigger — short press is consumed by the car for the ACC
    // follow-distance adjustment, so firing MADS on it would clash. Openpilot's carstate
    // uses the same long-press-only predicate for the ButtonType.lkas edge, keeping the
    // two sides in lockstep.
    if (msg->addr == 0x514U) {
      int rbs = msg->data[4] & 0x03U;
      safety.mads_button_press = (rbs == 2) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    }
  }

  // ADAS_0x313 lives on bus 2 (cam side). We read cruise-engaged state from the
  // ADAS module itself instead of the VCU basic-CC path — now that the ICC_0x52A
  // spoof forces ICCACCFuncTyp=2, ADAS enters full ACC mode and is the authoritative
  // source. ADAS_Sts_ACC_ICC is a 4-bit signal @ start bit 35 (big-endian) → the
  // low nibble of data[4] (byte 4 covers bits 32..39 in Motorola numbering; a 4-bit
  // field with MSB at 35 spans bits 35..32).
  //
  // ADAS_Sts_ACC_ICC enum: 0=ACC_Off, 1=Init, 2=Standby, 3=Active, 4=Override,
  //   5=Standstill_active, 6=Standstill_wait, 7=Deactivation_brake,
  //   8=Deactivation_other, 9=Failure_reversible, 10=Failure_irreversible,
  //   11=Standstill_GoNotification.
  // Treat every state where the ACC controller is commanding the car as engaged:
  // Active(3), Override(4), and the three Standstill_* holds (5, 6, 11).
  //
  // acc_main_on is intentionally NOT set from either cruise state on fisker (the
  // full 2-step-ACC rationale applies to both sources: RiBtnNorth → cc_state 0→2 must not falling-edge MADS, and brake → 3→2
  // must not disengage MADS while steering_mode_on_brake=Remain Active).
  if (msg->bus == 2U) {
    if (msg->addr == 0x313U) {
      bool was_engaged = fisker_cc_engaged(safety.fisker.adas_cc_state, true);
      safety.fisker.adas_cc_state = msg->data[4] & 0x0FU;
      fisker_update_cruise();
      fisker_update_acc_fault_filter(was_engaged);
    }
  }
}


// Steering angle limits (mirror CarControllerParams.ANGLE_LIMITS in values.py). The
// upstream AngleSteeringLimits struct in this openpilot release is minimal — the
// tizi-era fields (max_angle_error, angle_error_min_speed, angle_is_curvature,
// enforce_angle_error, inactive_angle_is_zero) were dropped from the C struct when
// angle-error enforcement moved into the VM-based limits path. Fisker's carcontroller
// still uses the non-VM apply_std_steer_angle_limits, so the 5 fields below are all
// that apply.
static bool fisker_tx_hook(const CANPacket_t *msg) {
  static const AngleSteeringLimits FISKER_STEERING_LIMITS = {
    .max_angle = FISKER_MAX_ANGLE_CAN,  // 600 deg * 16 CAN/deg
    .angle_deg_to_can = 16.0f,     // 1 / 0.0625
    .angle_rate_up_lookup = {
      {0., 5., 25.},
      {2.5, 1.5, 0.2}
    },
    .angle_rate_down_lookup = {
      {0., 5., 25.},
      {5.0, 2.0, 0.3}
    },
  };

  bool tx = true;

  // Steering angle command (0x1D0). 0x1D0 carries no explicit enable bit, so the
  // steer-active state is derived from (controls_allowed || controls_allowed_lateral) —
  // openpilot only transmits this frame when it intends to steer, and the MADS gate
  // opens the lateral path even without cruise engaged.
  if (msg->addr == 0x1D0U) {
    int raw_angle = (msg->data[2] << 8) | msg->data[3];
    int desired_angle = raw_angle - FISKER_ANGLE_ZERO_CAN;

    if (steer_angle_cmd_checks(desired_angle, safety.controls_allowed || safety.controls_allowed_lateral, FISKER_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // Lateral-control activation (0x1C0). Angle actuation is gated by 0x1D0's checks; also
  // only permit declaring the lateral request ACTIVE while lateral is authorized (either
  // by cruise or by MADS).
  // ADAS_LatCtrl_Req @ 31|2 -> data[3] bits 7..6 (0=Not_active, 1=Angle_request_active).
  if (msg->addr == 0x1C0U) {
    int lat_req = (msg->data[3] >> 6) & 0x03U;
    if ((lat_req != 0) && !(safety.controls_allowed || safety.controls_allowed_lateral)) {
      tx = false;
    }
  }

  // 0x1D0 candidate pool (0x5D0 on bus 1). Each candidate is a fully-stamped 0x1D0
  // payload for the counter in its byte 4. Validate the angle with the SAME limits as a
  // direct 0x1D0 (panda's actuator-rate safety must still hold — the angle reaches the
  // EPS via fisker_fwd_modify, not a normal TX), then buffer it keyed by wire counter.
  // Bus 1 is NOT unused here: it is the mid-range radar's private link, which we only
  // receive. So once buffered, the candidate is REJECTED (tx = false) and never reaches
  // the wire — fisker_fwd_modify is the only consumer. The cost is one rejected-frame
  // echo per candidate in the host's can stream. A candidate whose angle fails the check
  // is buffered with ok=false and will be skipped (gap), never emitted.
  if ((msg->addr == FISKER_LAT_CANDIDATE_ADDR) && (msg->bus == 1U)) {
    int raw_angle = (msg->data[2] << 8) | msg->data[3];
    int desired_angle = raw_angle - FISKER_ANGLE_ZERO_CAN;
    bool angle_ok = !steer_angle_cmd_checks(desired_angle, safety.controls_allowed || safety.controls_allowed_lateral, FISKER_STEERING_LIMITS);
    const FiskerCandidate *c = fisker_cand_store(fisker_cand_pool, msg, angle_ok);
    safety.fisker.cand_last_rx = c->rx_ts;
    safety.fisker.cand_armed = true;
    // Candidates keep the lateral relay fresh too (they mean "we're steering"), so OEM's
    // 0x1C0 stays blocked bus 2 -> bus 0 while we inject our own 0x1C0.
    safety.fisker.lat_tx_last = c->rx_ts;
    safety.fisker.lat_tx_active = true;
    tx = false;  // panda-internal: never transmit onto the radar link
  }

  // 0x121 candidate pool for Autospeed (0x521 on bus 1; only in the TX list with the Autospeed
  // flag). Buffered and rejected like 0x5D0; fisker_autospeed_modify does the checks against the
  // Hydra's own frame.
  if ((msg->addr == FISKER_ACCEL_CANDIDATE_ADDR) && (msg->bus == 1U)) {
    int cand_accel = fisker_get_accel(msg->data);
    bool accel_ok = fisker_accel_valid(msg->data) && (cand_accel >= FISKER_ACCEL_MIN) && (cand_accel <= FISKER_ACCEL_MAX);
    const FiskerCandidate *c = fisker_cand_store(fisker_accel_cand_pool, msg, accel_ok);
    safety.fisker.accel_cand_last_rx = c->rx_ts;
    safety.fisker.accel_cand_armed = true;
    tx = false;
  }

  // ICC settings spoof (0x52A, bus 2): record the TX timestamp so the fwd_hook knows
  // whether the ICC's own 0x52A should still be blocked bus 0 -> bus 2.
  if ((msg->addr == 0x52AU) && (msg->bus == 2U)) {
    safety.fisker.icc_settings_tx_last = safety_ts;
    safety.fisker.icc_settings_active = true;
    safety.fisker.icc_lka_setting_sent = msg->data[2] & 0x03U;  // ICC_LKASetting 17|2
  }
  // ICC_0x35B settings relay (bus 2): record the TX timestamp so the fwd_hook knows
  // whether the ICC's own 0x35B should still be blocked bus 0 -> bus 2.
  if ((msg->addr == 0x35BU) && (msg->bus == 2U)) {
    safety.fisker.icc_0x35b_tx_last = safety_ts;
    safety.fisker.icc_0x35b_tx_seen = true;
  }
  // Lateral activation (0x1C0, bus 0): record the TX timestamp so the fwd_hook keeps
  // blocking OEM 0x1C0 bus 2 → bus 0 across the engaged window and the fade. (0x1D0 is
  // now handled by the candidate pool above, not a direct bus-0 TX.)
  if ((msg->addr == 0x1C0U) && (msg->bus == 0U)) {
    safety.fisker.lat_tx_last = safety_ts;
    safety.fisker.lat_tx_active = true;
  }

  return tx;
}

// Substitute OEM's bus-2 0x1D0 with our matching candidate just before it is forwarded to
// the EPS on bus 0. See the candidate-pool comment above. Returns false to DROP the
// forward (benign one-frame gap) when armed but no fresh matching candidate exists.
static bool fisker_fwd_modify(CANPacket_t *to_send) {
  bool emit = true;
  // VCU_0x214 (bus 0 -> ADAS) is read here rather than as an rx check, so the dash filter
  // adds no liveness requirement on it. VCU_GearSig 27|4: 4=D 6=E 7=S.
  if ((to_send->addr == 0x214U) && (to_send->bus == 0U)) {
    uint8_t gear = to_send->data[3] & 0x0FU;
    safety.fisker.gear_forward = (gear == 4U) || (gear == 6U) || (gear == 7U);
    fisker_update_acc_fault_filter(false);
  }
  if ((to_send->addr == 0x317U) && (to_send->bus == 2U)) {
    fisker_filter_dash_warnings(to_send);
  }
  if ((to_send->addr == 0x314U) && (to_send->bus == 2U)) {
    safety.fisker.lka_sts = (to_send->data[2] >> 4) & 0x0FU;  // ADAS_LKASts 23|4
    fisker_update_bsd_filter(to_send);
  }
  if ((to_send->addr == 0x31AU) && (to_send->bus == 2U)) {
    fisker_filter_lka_telltale(to_send);
  }
  // ICC_0x531 (bus 0 -> ADAS): the dash unit, for the 0x362 fix-up, and the dash speed (ICC_DispVehSpd 47|8)
  // for the roller press. ICC_DispVehSpdUnit 48|1.
  if ((to_send->addr == 0x531U) && (to_send->bus == 0U)) {
    safety.fisker.dash_unit = to_send->data[6] & 0x01U;
    safety.fisker.dash_speed = to_send->data[5];
  }
  // ADAS_0x31C (bus 2 -> cluster): the ACC set speed, for the roller press. ADAS_AccTrgSpdDisp 23|8.
  if ((to_send->addr == 0x31CU) && (to_send->bus == 2U)) {
    safety.fisker.set_speed = to_send->data[2];
  }
  if ((to_send->addr == 0x362U) && (to_send->bus == 0U)) {
    fisker_fixup_adasis_meta(to_send);
  }
  if ((to_send->addr == 0x514U) && (to_send->bus == 0U)) {
    fisker_fixup_mfs(to_send);
  }
  if ((to_send->addr == 0x1D0U) && (to_send->bus == 2U) && fisker_cand_armed()) {
    // worst case is a one-frame gap, never a bad MAC or counter
    const FiskerCandidate *c = fisker_cand_find(fisker_cand_pool, to_send);
    if ((c != NULL) && c->ok) {
      for (int i = 0; i < 8; i++) {
        to_send->data[i] = c->data[i];
      }
    } else {
      emit = false;  // armed but nothing valid to send this frame -> gap
    }
  }
  if ((to_send->addr == 0x118U) && (to_send->bus == 2U)) {
    fisker_track_emergency(to_send);
  }
  if ((to_send->addr == 0x121U) && (to_send->bus == 2U) && safety_setup.fisker.autospeed) {
    fisker_autospeed_modify(to_send);
  }
  return emit;
}


static safety_config fisker_init(uint16_t param) {
  // Forwarding intercept: the OEM ADAS module stays alive on bus 2 and its status/HUD
  // frames are forwarded to the car, so openpilot only injects the command it replaces.
  // disable_static_blocking lets fisker_fwd_hook forward the OEM's 0x1D0 when disengaged
  // and block it only while openpilot steers; check_relay still guards against the OEM's
  // steering leaking onto bus 0.
  // 0x52A goes to the ADAS module on bus 2. No check_relay: a relay malfunction stops
  // ALL forwarding, and bus 2 presence isn't reliable evidence of one — fisker_fwd_hook
  // blocks the OEM original via a time-based relay instead.
  static const CanMsg FISKER_TX_MSGS[] = {
    {0x1D0, 0, 8, .check_relay = true, .disable_static_blocking = true},    // steering angle (fwd path; see fisker_fwd_modify)
    {0x5D0, 1, 8, .check_relay = false},                                    // 0x1D0 candidate pool (buffered, then rejected: never sent on bus 1)
    {0x1C0, 0, 8, .check_relay = true, .disable_static_blocking = true},    // lateral activation
    {0x52A, 2, 8, .check_relay = false},                                    // ICC settings spoof (bus 2)
    {0x35B, 2, 8, .check_relay = false},                                    // ICC SVS/BSD/APA settings (bus 2)
  };
  static const CanMsg FISKER_AUTOSPEED_TX_MSGS[] = {
    {0x1D0, 0, 8, .check_relay = true, .disable_static_blocking = true},    // steering angle (fwd path; see fisker_fwd_modify)
    {0x5D0, 1, 8, .check_relay = false},                                    // 0x1D0 candidate pool (buffered, then rejected: never sent on bus 1)
    {0x521, 1, 8, .check_relay = false},                                    // 0x121 candidate pool (Autospeed; same)
    {0x1C0, 0, 8, .check_relay = true, .disable_static_blocking = true},    // lateral activation
    {0x52A, 2, 8, .check_relay = false},                                    // ICC settings spoof (bus 2)
    {0x35B, 2, 8, .check_relay = false},                                    // ICC SVS/BSD/APA settings (bus 2)
  };

  // ADAS_0x313 on bus 2 (cam side) is the ADAS ACC state (ADAS_Sts_ACC_ICC), the cruise source since we
  // spoof ICC_0x52A into ADAS ACC mode. MFS_0x514 (MFSS buttons) carries MFS_RiBtnSouth, the MADS trigger.
  // The safety framework gates rx_hook execution on rx_checks membership, so both must be here for
  // pcm_cruise_check and mads_button_press to fire.
  #define FISKER_COMMON_RX_CHECKS \
    {.msg = {{0x115, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* wheel speeds */ \
    {.msg = {{0x318, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* speed + brake */ \
    {.msg = {{0x1C2, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* steering angle */ \
    {.msg = {{0x1C4, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* driver torque */ \
    {.msg = {{0x313, 2, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* ADAS ACC state */ \
    {.msg = {{0x514, 0, 8,  20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* MFSS buttons */

  // Autospeed: sunnypilot's acceleration in place of the car's own ACC request (bit 0, 1 = the old alpha
  // longitudinal that sent its own 0x121/0x117/0x118 next to the car's ACC module, is no longer used)
  const uint16_t FISKER_FLAG_AUTOSPEED = 4;
  safety_setup.fisker.autospeed = GET_FLAG(param, FISKER_FLAG_AUTOSPEED);
  const uint16_t FISKER_PARAM_SP_VCU_BASIC_CRUISE = 1;
  safety_setup.fisker.vcu_basic_cruise = GET_FLAG(safety_setup.current_safety_param_sp, FISKER_PARAM_SP_VCU_BASIC_CRUISE);
  // ADASIS META fix-up: bits 1-2 speed-limit unit, bits 3-4 traffic side, bits 5-14 country
  safety_setup.fisker.meta_unit_mode = (uint8_t)((safety_setup.current_safety_param_sp >> 1) & 0x03U);
  safety_setup.fisker.meta_side = (uint8_t)((safety_setup.current_safety_param_sp >> 3) & 0x03U);
  safety_setup.fisker.meta_country = (uint16_t)((safety_setup.current_safety_param_sp >> 5) & 0x3FFU);
  safety.fisker.dash_unit = FISKER_UNIT_UNKNOWN;
  safety.fisker.adas_cc_state = 0;
  safety.fisker.gear_forward = true;
  safety.fisker.acc_failing = false;
  safety.fisker.acc_fail_start = 0U;
  safety.fisker.acc_fault_hideable = false;
  safety.fisker.acc_fault_hide_last = 0U;
  safety.fisker.acc_fault_text_hiding = false;
  safety.fisker.bsd_failing = false;
  safety.fisker.bsd_fail_start = 0U;
  safety.fisker.bsd_hideable = false;
  safety.fisker.bsd_hide_last = 0U;
  safety.fisker.bsd_text_hiding = false;
  safety.fisker.icc_lka_setting_sent = FISKER_LKA_SETTING_UNKNOWN;
  safety.fisker.lka_sts = 0U;
  safety.fisker.east_prev = false;
  safety.fisker.east_as_cancel = false;
  safety.fisker.south_held = 0U;
  safety.fisker.south_long = false;
  safety.fisker.south_replay = 0U;
  safety.fisker.set_speed = 0U;
  safety.fisker.dash_speed = 0U;
  safety.fisker.press_prev = false;
  safety.fisker.press_ours = false;
  safety.fisker.set_target = 0U;
  safety.fisker.set_frames = 0U;
  safety.fisker.set_steps = 0U;
  safety.fisker.set_wait = 0U;
  safety.fisker.set_from = 0U;
  safety.fisker.set_stepped = false;
  // No candidates carry over from a previous safety mode init.
  safety.fisker.cand_last_rx = 0U;
  safety.fisker.cand_armed = false;
  safety.fisker.accel_cand_last_rx = 0U;
  safety.fisker.accel_cand_armed = false;
  fisker_cand_clear(fisker_cand_pool);
  fisker_cand_clear(fisker_accel_cand_pool);
  // until the Hydra's first frame, nothing can pass the step check
  safety.fisker.accel_last_fwd = FISKER_ACCEL_MAX + (2 * FISKER_ACCEL_STEP);
  safety.fisker.accel_last_sub = FISKER_ACCEL_MAX;
  safety.fisker.accel_last_sub_ts = 0U;
  safety.fisker.accel_sub_seen = false;
  safety.fisker.emergency_last = 0U;
  safety.fisker.emergency_active = false;
  safety.fisker.sweep_row = 0U;
  safety.fisker.vcu_cc_state = 0;

  // Initialize the ICC relay tracker. Seeding to "now" opens its window immediately so
  // the OEM's first bus-0 frame can't race openpilot's spoof — openpilot is already
  // pushing 0x52A spoofs by the time safety mode starts.
  safety.fisker.icc_settings_tx_last = safety_ts;
  safety.fisker.icc_settings_active = true;
  // Optional ICC_0x35B relay stays idle at init — the OEM's own 0x35B flows until
  // openpilot actually starts sending its overridden copy.
  safety.fisker.icc_0x35b_tx_last = 0U;
  safety.fisker.icc_0x35b_tx_seen = false;
  // Lateral relay stays idle at init — carcontroller only starts TXing lateral
  // when MADS engages, and we want OEM 0x1D0/0x1C0 to flow through until then.
  safety.fisker.lat_tx_last = 0U;
  safety.fisker.lat_tx_active = false;

  safety_config ret;
  if (safety_setup.fisker.vcu_basic_cruise) {
    // With FiskerBasicCruise the VCU's basic cruise also engages (cars without ACC coded).
    static const RxCheck fisker_vcu_cruise_rx_checks[] = {
      FISKER_COMMON_RX_CHECKS
      // VCU_0x358: VCU basic cruise state — the cruise source on cars without ACC coded.
      {.msg = {{0x358, 0, 8,  10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // VCU basic CC state
    };
    // cppcheck-suppress knownConditionTrueFalse
    if (safety_setup.fisker.autospeed) {
      ret = BUILD_SAFETY_CFG(fisker_vcu_cruise_rx_checks, FISKER_AUTOSPEED_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(fisker_vcu_cruise_rx_checks, FISKER_TX_MSGS);
    }
  } else {
    static const RxCheck fisker_rx_checks[] = {
      FISKER_COMMON_RX_CHECKS
    };
    // cppcheck-suppress knownConditionTrueFalse
    if (safety_setup.fisker.autospeed) {
      ret = BUILD_SAFETY_CFG(fisker_rx_checks, FISKER_AUTOSPEED_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(fisker_rx_checks, FISKER_TX_MSGS);
    }
  }
  return ret;
}

static bool fisker_fwd_hook(int bus_num, int addr) {
  // Forwarding intercept: keep the OEM ADAS module (bus 2) alive by forwarding all
  // traffic between it and the vehicle (bus 0), so the car stays fault-free. Only steal
  // the steering command — block the OEM's 0x1D0 (bus 2 -> vehicle) while openpilot is
  // actively steering; openpilot injects its own on bus 0. When disengaged the OEM's
  // 0x1D0 is forwarded so the EPS keeps receiving a steering frame.
  bool block_msg = false;
  if (bus_num == 2) {
    // Steering angle (0x1D0) + lateral activation (0x1C0): time-based relay. OEM's
    // bus-2 → bus-0 stream is blocked while openpilot has TX'd its own in the last
    // 500 ms. That window covers both the live MADS engagement AND the post-disengage
    // fade (carcontroller keeps TXing Req=0 for FADE_TICKS so the EPS transitions
    // Active→Available on our terms, not from an OEM command surprise). If openpilot
    // crashes mid-engagement, the window naturally expires and OEM resumes.
    // 0x1C0 (lateral activation): time-based relay as before — openpilot sends its own
    // 0x1C0 directly on bus 0, so block OEM's while we're engaged.
    if ((addr == 0x1C0) && fisker_lat_relay_active()) {
      block_msg = true;
    }
    // 0x1D0 is NOT blocked here: it must reach the forward path so fisker_fwd_modify can
    // substitute our candidate (when armed) or pass OEM's through (when disarmed). The
    // modify hook drops it when armed-but-no-candidate, so OEM's raw 0x1D0 never reaches
    // the EPS during engagement.
  }
  if (bus_num == 0) {
    // ICC settings spoof (0x52A, ICC → ADAS/FCM): block the real ICC_0x52A from
    // reaching bus 2 while openpilot is TXing its overridden copy. The spoof is the
    // ENABLE for ACC — ADAS stays at ACC_Off until it sees our overridden byte 4 —
    // so blocking must NOT be gated on controls_allowed (chicken-and-egg: cruise
    // can't enable because the spoof is gated on cruise). Time-based: block only
    // while openpilot has recently sent one of its own copies. If openpilot stops,
    // the ICC's original resumes flowing to ADAS cleanly.
    if ((addr == 0x52A) && fisker_icc_relay_active()) {
      block_msg = true;
    }
    // ICC_0x35B (ICC -> ADAS): block the OEM's own 0x35B whenever openpilot has recently
    // emitted its overridden copy on bus 2. Idle (not blocking) until op's first TX.
    if ((addr == 0x35B) && fisker_icc_0x35b_relay_active()) {
      block_msg = true;
    }
    // Keep openpilot's injected actuator frames OFF the OEM ADAS module's bus.
    // ADAS_0x1D0/0x1C0 are authored BY
    // the ADAS module; in stock operation they only ever travel ADAS(bus2) ->
    // vehicle(bus0). openpilot injects its own copies on bus 0 to drive the EPS/VCU
    // directly. Panda's default bus0->bus2 forwarding reflects those injections back
    // to the OEM ADAS, which then sees a SECOND sender of its own message IDs and
    // logs a DTC — observed on-vehicle 2026-10-19 as ADAS_Sts_ACC_ICC going to the
    // fault state and staying there until an ignition cycle. Blocking is safe
    // UNCONDITIONALLY: nothing on bus 0 legitimately originates these IDs, so the
    // only bus0->bus2 copy that ever exists is openpilot's own injection. (EPS_*,
    // VCU_*, wheel-speed etc. still forward bus0->bus2 normally so the ADAS keeps
    // sensing vehicle state.)
    if ((addr == 0x1D0) || (addr == 0x1C0)) {
      block_msg = true;
    }
    // (EPS_0x1C2 block disabled — see fiskercan.py / carcontroller.py comments.)
  }
  return block_msg;
}

static const safety_hooks fisker_hooks = {
  .init = fisker_init,
  .rx = fisker_rx_hook,
  .tx = fisker_tx_hook,
  .fwd = fisker_fwd_hook,
  .fwd_modify = fisker_fwd_modify,
};

#endif  // SAFETY_MODES_FISKER_H
