#ifndef SAFETY_MODES_HYUNDAI_H
#define SAFETY_MODES_HYUNDAI_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/hyundai_common.h"

#define HYUNDAI_LIMITS(steer, rate_up, rate_down) { \
  .max_torque = (steer), \
  .max_rate_up = (rate_up), \
  .max_rate_down = (rate_down), \
  .max_rt_delta = 112, \
  .driver_torque_allowance = 50, \
  .driver_torque_multiplier = 2, \
  .type = TorqueDriverLimited, \
   /* the EPS faults when the steering angle is above a certain threshold for too long. to prevent this, */ \
   /* we allow setting CF_Lkas_ActToi bit to 0 while maintaining the requested torque value for two consecutive frames */ \
  .min_valid_request_frames = 89, \
  .max_invalid_request_frames = 2, \
  .min_valid_request_rt_interval = 810000,  /* 810ms; a ~10% buffer on cutting every 90 frames */ \
  .has_steer_req_tolerance = true, \
}

static const LongitudinalLimits HYUNDAI_LONG_LIMITS = {
  .max_accel = 200,   // 1/100 m/s2
  .min_accel = -350,  // 1/100 m/s2
};

#define HYUNDAI_COMMON_TX_MSGS(scc_bus) \
  {0x340, 0,       8, .check_relay = true},   /* LKAS11 Bus 0                              */ \
  {0x4F1, (scc_bus), 4, .check_relay = false},  /* CLU11 Bus 0 (radar-SCC) or 2 (camera-SCC) */ \
  {0x485, 0,       4, .check_relay = true},   /* LFAHDA_MFC Bus 0                          */ \

#define HYUNDAI_SCC_TX_MSGS \
  {0x420, 0,       8, .check_relay = true},   /* SCC11 Bus 0       */ \
  {0x421, 0,       8, .check_relay = true},   /* SCC12 Bus 0       */ \
  {0x50A, 0,       8, .check_relay = true},   /* SCC13 Bus 0       */ \
  {0x389, 0,       8, .check_relay = true},   /* SCC14 Bus 0       */ \

#define HYUNDAI_LONG_COMMON_TX_MSGS(scc_bus) \
  HYUNDAI_COMMON_TX_MSGS(scc_bus) \
  HYUNDAI_SCC_TX_MSGS \
  {0x4A2, 0,       2, .check_relay = false},  /* FRT_RADAR11 Bus 0 */ \

#define HYUNDAI_COMMON_RX_CHECKS                                                                                                       \
  {.msg = {{0x260, 0, 8, 100U, .max_counter = 3U, .ignore_quality_flag = true},                                                         \
           {0x371, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }}},                  \
  {.msg = {{0x251, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},            \
  {.msg = {{0x4F1, 0, 4, 50U, .ignore_checksum = true, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},                \

// WHL_SPD11 and TCS13
#define HYUNDAI_WHL_SPD_TCS_RX_CHECKS                                                                                                  \
  {.msg = {{0x386, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},                                        \
  {.msg = {{0x394, 0, 8, 100U, .max_counter = 7U, .ignore_quality_flag = true}, { 0 }, { 0 }}},                                         \

// older hyundai models have no counters and checksums on WHL_SPD11 and TCS13
#define HYUNDAI_LEGACY_WHL_SPD_TCS_RX_CHECKS                                                                                           \
  {.msg = {{0x386, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},           \
  {.msg = {{0x394, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},           \

#define HYUNDAI_SCC12_ADDR_CHECK(scc_bus)                                                                            \
  {.msg = {{0x421, (scc_bus), 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

#define HYUNDAI_FCEV_GAS_ADDR_CHECK \
  {.msg = {{0x91,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

static const CanMsg HYUNDAI_TX_MSGS[] = {
  HYUNDAI_COMMON_TX_MSGS(0)
};

static uint8_t hyundai_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if (msg->addr == 0x260U) {
    cnt = (msg->data[7] >> 4) & 0x3U;
  }
  if (msg->addr == 0x386U) {
    cnt = ((msg->data[3] >> 6) << 2) | (msg->data[1] >> 6);
  }
  if (msg->addr == 0x394U) {
    cnt = (msg->data[1] >> 5) & 0x7U;
  }
  if (msg->addr == 0x421U) {
    cnt = msg->data[7] & 0xFU;
  }
  if (msg->addr == 0x4F1U) {
    cnt = (msg->data[3] >> 4) & 0xFU;
  }
  return cnt;
}

static uint32_t hyundai_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == 0x260U) {
    chksum = msg->data[7] & 0xFU;
  }
  if (msg->addr == 0x386U) {
    chksum = ((msg->data[7] >> 6) << 2) | (msg->data[5] >> 6);
  }
  if (msg->addr == 0x394U) {
    chksum = msg->data[6] & 0xFU;
  }
  if (msg->addr == 0x421U) {
    chksum = msg->data[7] >> 4;
  }
  return chksum;
}

static uint32_t hyundai_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == 0x386U) {
    // count the bits
    for (int i = 0; i < 8; i++) {
      uint8_t b = msg->data[i];
      // exclude checksum and counter, the top two bits of odd bytes
      const int bit_count = ((i % 2) == 0) ? 8 : 6;
      for (int j = 0; j < bit_count; j++) {
        chksum += (b >> (uint8_t)j) & 1U;
      }
    }
    chksum = (chksum ^ 9U) & 15U;
  } else {
    // sum of nibbles
    for (int i = 0; i < 8; i++) {
      if ((msg->addr == 0x394U) && (i == 7)) {
        continue;  // exclude
      }
      uint8_t b = msg->data[i];
      if (((msg->addr == 0x260U) && (i == 7)) || ((msg->addr == 0x394U) && (i == 6)) || ((msg->addr == 0x421U) && (i == 7))) {
        b &= (msg->addr == 0x421U) ? 0x0FU : 0xF0U;  // remove checksum
      }
      chksum += (b % 16U) + (b / 16U);
    }
    chksum = (16U - (chksum %  16U)) % 16U;
  }

  return chksum;
}

// calc_slip_factor(VM), steer ratio and wheelbase of HYUNDAI_SONATA
static const AngleSteeringParams HYUNDAI_SPAS_PARAMS = {
  .slip_factor = -0.0009086035572501771f,
  .steer_ratio = 15.2605f,
  .wheelbase = 2.84f,
};

// WhiskersPilot, TEST VERSION ONLY: parking steering messages (SPAS11) that steer the 2020 Sonata to an angle. Never merge it into a version for driving.
// State 7 (cancel) may always be sent, so the power steering can let go at any time. The states that ask for steering (3 to 5) need a power steering that
// said it is ready (2 to 5) and a driver who doesn't turn the wheel, and then either
// - driving: in Drive, controls allowed, below the speed cap, and the angle within the limits for sideways acceleration and jerk that angle cars have, or
// - parked: the lever in Park, no wheel turning, a foot on the brake and controls off. The angle starts at the wheel's and moves in small steps.
//   With the option to straighten the wheel (HyundaiSafetyFlags.SPAS_STRAIGHTEN) it needs no foot on the brake while the engine runs, but then only toward the
//   middle: never further out than the wheel already is, or than STRAIGHT, as the tires turn the wheel back by about 32 degrees when it is let go
static bool hyundai_spas_tx_allowed(const CANPacket_t *msg) {
  const uint32_t MAX_AGE = 200000U;  // us
  const int MAX_ANGLE_STEP = 25;     // 0.1 deg per message, 125 deg/s
  // 205 deg/s for corners at low speed, where a driver does 200 to 360 and the car came out of the turn too late with 125. Only in Drive
  const int MAX_QUICK_STEP = 41;
  const float QUICK_BELOW = 7.2f;    // m/s by the fastest of the last samples, 16 mph. From 19 mph on the limit for jerk is lower than 125 deg/s anyway
  const int MAX_IDLE_ERROR = 100;    // 0.1 deg
  const int MAX_AHEAD = 300;         // 0.1 deg from the wheel: a wheel that was held must not jump. Parked it was never more than 4.3 deg behind
  // All 6 samples, about 0.06 s. Without a hand the turning wheel itself read 134 for that long, a hand 282 (recordings). openpilot lets go at 150
  const int DRIVER_TORQUE = 200;
  const int STRAIGHT = 450;          // 0.1 deg to either side
  const uint32_t ENGINE_RUNS = 1600U;  // 0.25 rpm, 400 rpm. It idles at 740 to 800

  const AngleSteeringLimits SPAS_LIMITS = {
    .max_angle = 4500,  // short of the lock, about 474 deg
    .angle_deg_to_can = 10.f,
    .frequency = 50U,
  };
  const uint8_t state = msg->data[0] & 0xFU;
  const int angle = to_signed(GET_BYTES_LE(msg, 1, 2), 16);
  bool allowed = false;

  if (state == 7U) {
    allowed = true;
    safety.hyundai_spas_steers = false;
    safety.hyundai_spas_asked = state;
    safety.hyundai_false_speed_goes_on = false;
    safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -SPAS_LIMITS.max_angle, SPAS_LIMITS.max_angle);
  } else if (state <= 5U) {
    const bool fresh = !safety.safety_rx_checks_invalid && (safety_get_ts_elapsed(safety_ts, safety.hyundai_park_ts) < MAX_AGE) &&
                       (safety_get_ts_elapsed(safety_ts, safety.hyundai_angle_ts) < MAX_AGE);
    const bool hand = (safety.torque_driver.min > DRIVER_TORQUE) || (safety.torque_driver.max < -DRIVER_TORQUE);
    // after a cancel (7) it only gets ready again when it is told 3
    const bool ready = ((safety.hyundai_mdps_state >= 2U) && (safety.hyundai_mdps_state <= 5U)) || ((state == 3U) && (safety.hyundai_mdps_state == 7U));
    const bool inward = !safety_max_limit_check(angle, safety_max_int(safety.angle_meas.max, STRAIGHT), safety_min_int(safety.angle_meas.min, -STRAIGHT));
    const bool engine_runs = (safety_get_ts_elapsed(safety_ts, safety.hyundai_ems366_ts) < MAX_AGE) &&
                             (((safety.hyundai_ems366[0] >> 8) & 0xFFFFU) > ENGINE_RUNS);
    const bool straightens = safety_setup.hyundai_spas_straighten && inward && engine_runs;
    const bool parked = safety.hyundai_in_park && !safety.vehicle_moving && (safety.brake_pressed || straightens) && !safety.controls_allowed &&
                        !safety.lateral_only;
    const bool slow_enough = (safety_setup.hyundai_spas_speed_cap <= 0.f) || (vehicle_speed_ms(safety.vehicle_speed.max) < safety_setup.hyundai_spas_speed_cap);
    const bool goes_on = safety_get_ts_elapsed(safety_ts, safety.hyundai_spas_ts) < MAX_AGE;
    const int last = safety.hyundai_spas_angle;
    const bool near_wheel = !safety_max_limit_check(angle, safety.angle_meas.max + MAX_IDLE_ERROR, safety.angle_meas.min - MAX_IDLE_ERROR);
    const bool at_wheel = !safety_max_limit_check(angle, safety.angle_meas.max + MAX_ANGLE_STEP, safety.angle_meas.min - MAX_ANGLE_STEP);
    const bool quick = safety.hyundai_in_drive && (vehicle_speed_ms(safety.vehicle_speed.max) < QUICK_BELOW);
    const int max_step = quick ? MAX_QUICK_STEP : MAX_ANGLE_STEP;
    const bool small_step = at_wheel || (goes_on && !safety_max_limit_check(angle, last + max_step, last - max_step));
    const bool in_range = !safety_max_limit_check(angle, SPAS_LIMITS.max_angle, -SPAS_LIMITS.max_angle) &&
                          !safety_max_limit_check(angle, safety.angle_meas.max + MAX_AHEAD, safety.angle_meas.min - MAX_AHEAD);

    if (state <= 2U) {
      allowed = fresh && near_wheel;
      safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -SPAS_LIMITS.max_angle, SPAS_LIMITS.max_angle);
    } else if (fresh && ready && !hand && small_step && in_range) {
      if (parked) {
        allowed = true;
      } else {
        if (!goes_on) {
          safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -SPAS_LIMITS.max_angle, SPAS_LIMITS.max_angle);
        }
        allowed = safety.hyundai_in_drive && slow_enough && !steer_angle_cmd_checks_vm(angle, true, SPAS_LIMITS, HYUNDAI_SPAS_PARAMS);
      }
    } else {
      // not now
    }

    if (allowed) {
      safety.hyundai_spas_angle = angle;
      safety.hyundai_spas_ts = safety_ts;
      safety.hyundai_spas_steers = state >= 3U;
      safety.hyundai_spas_asked = state;
    }
  } else {
    // no such state in use
  }
  return allowed;
}

// the wheel's angle, the least of the last 6 samples (0.06 s) on the side it is turned to, or 0
static int hyundai_wheel_angle(void) {
  return safety_max_int(safety.angle_meas.min, 0) + safety_min_int(safety.angle_meas.max, 0);
}

// WhiskersPilot: when the power steering leaves the angle (state 5) by itself in a turn, torque may begin at a limited value instead of at 0, once.
// From 0 it needs 0.8 to 1 s to hold a bend, and the car runs up to 1.2 m wide meanwhile (simulated).
// Here the power steering's message says so: SPAS11 asked for 5 until now, and it was at 5 before. A 7 or anything else from openpilot is no such case
static void hyundai_mdps_state_check(uint8_t state) {
  const bool asked = (safety.hyundai_spas_asked == 5U) && (safety_get_ts_elapsed(safety_ts, safety.hyundai_spas_ts) < 100000U);
  if (state == 5U) {
    safety.hyundai_torque_may_begin = false;
  } else if ((safety.hyundai_mdps_state == 5U) && asked) {
    safety.hyundai_torque_may_begin = true;
    safety.hyundai_torque_begin_angle = hyundai_wheel_angle();
    safety.hyundai_torque_begin_ts = safety_ts;
  } else {
    // it was somewhere else before, or was told to leave
  }
  safety.hyundai_mdps_state = state;
}

// Only for the first torque within 0.2 s, without a hand or the brake, and toward the side the wheel is turned to. It never begins with more than 85 % of what
// holds the wheel where it was (2.96 m/s^2 sideways at 384), nor more than 300 of 384: it replaces a part of the force that was there a moment ago and can't
// turn the wheel further. All of the usual limits apply to this message too, and the torque rises from there as slowly as ever
static bool hyundai_torque_begins(int desired_torque) {
  const int MAX_BEGIN = 300;
  const float TORQUE_PER_ACCEL = 0.85f * 384.0f / 2.96f;  // per m/s^2 sideways
  const int HAND = 150;

  const bool fresh = !safety.safety_rx_checks_invalid && (safety_get_ts_elapsed(safety_ts, safety.hyundai_park_ts) < 200000U) &&
                     (safety_get_ts_elapsed(safety_ts, safety.hyundai_angle_ts) < 200000U);
  const bool in_time = safety.hyundai_torque_may_begin && (safety_get_ts_elapsed(safety_ts, safety.hyundai_torque_begin_ts) < 200000U);
  const bool hand = (safety.torque_driver.min > HAND) || (safety.torque_driver.max < -HAND);
  const int now = hyundai_wheel_angle();

  const float speed = vehicle_speed_ms(safety.vehicle_speed.min);
  const float angle_per_curvature = get_angle_from_curvature(1.0f, get_curvature_factor(speed, HYUNDAI_SPAS_PARAMS), HYUNDAI_SPAS_PARAMS);
  const float accel = (float)safety.hyundai_torque_begin_angle * 0.1f / angle_per_curvature * speed * speed;
  const int limit = safety_clamp_int((int)(accel * TORQUE_PER_ACCEL), -MAX_BEGIN, MAX_BEGIN);
  const int highest = (now > 0) ? safety_max_int(limit, 0) : 0;  // the wheel is still turned to that side
  const int lowest = (now < 0) ? safety_min_int(limit, 0) : 0;
  const bool in_range = !safety_max_limit_check(desired_torque, highest, lowest);

  // without controls allowed the usual checks refuse every torque
  return fresh && in_time && !hand && in_range && safety.hyundai_in_drive && !safety.brake_pressed && !safety.lateral_only;
}

// WhiskersPilot: 0 km/h in the engine computer's speed message (0x366), for the power steering, which takes parking steering messages at no other speed.
// The DBC names only the power steering as its reader. Only for steering by angle on a drive: in Drive, rolling, controls allowed, no foot on the brake, and
// SPAS11 that asks for steering was let through just now, or is about to be: 0.5 s for the handshake, and only after a pause in the false speeds.
// The real sender uses the same address, so both at once would be an error on the bus: one false message right after each real one, long before the next.
// It is a copy of a real one but for the speed, and never sent faster than SPAS11 may steer. The limits for the angle go by the wheels' speed (0x386), which is never faked
//
// openpilot only sends the first one. From then on panda answers each real one itself (hyundai_reply_hook), within a fraction of a millisecond instead of 6 to 10:
// on the drives of 2026-12-31 the power steering heard the real speed for most of the time, and let go of the angle after 0.1 s at most. It ends with a state 7,
// with anything that the first one needs too, and 0.2 s after the last SPAS11, if openpilot has died.
//
// If openpilot's first one says 1 km/h, panda's answers do too, but only while the power steering is at 5 (steering by angle). It was never seen to begin at
// more than 0, and has gone on at a true 1 to 6 km/h for 15 s. That is to find out whether its check of a standing car at 41 km/h and more looks for exactly 0
static bool hyundai_false_speed_now(void) {
  const bool fresh = !safety.safety_rx_checks_invalid && (safety_get_ts_elapsed(safety_ts, safety.hyundai_park_ts) < 200000U);
  const bool slow_enough = (safety_setup.hyundai_spas_speed_cap <= 0.f) || (vehicle_speed_ms(safety.vehicle_speed.max) < safety_setup.hyundai_spas_speed_cap);
  const bool driving = slow_enough && safety.hyundai_in_drive && safety.vehicle_moving && safety.controls_allowed && !safety.brake_pressed && !safety.lateral_only;

  if (safety_get_ts_elapsed(safety_ts, safety.hyundai_false_speed_ts) > 50000U) {
    safety.hyundai_false_speed_begin = safety_ts;
  }
  safety.hyundai_false_speed_ts = safety_ts;
  const bool begins = safety_get_ts_elapsed(safety_ts, safety.hyundai_false_speed_begin) < 500000U;
  const bool steers = safety.hyundai_spas_steers && (safety_get_ts_elapsed(safety_ts, safety.hyundai_spas_ts) < 200000U);
  return fresh && driving && (begins || steers);
}

static bool hyundai_false_speed_allowed(const CANPacket_t *msg) {
  const bool now = hyundai_false_speed_now();

  // one of the last four, as they come in bunches. Real ones never start with four zeros
  const uint32_t start = GET_BYTES_LE(msg, 0, 4);
  const uint32_t rest = msg->data[4] | ((uint32_t)msg->data[6] << 8);
  bool copied = false;
  for (int i = 0; i < 4; i++) {
    copied |= (start != 0U) && (safety.hyundai_ems366[i] == start) && (safety.hyundai_ems366_rest[i] == rest);
  }

  const bool in_time = !safety.hyundai_ems366_answered && (safety_get_ts_elapsed(safety_ts, safety.hyundai_ems366_ts) < 8000U);
  const bool allowed = now && copied && in_time && (msg->data[5] <= 1U);
  if (allowed) {
    safety.hyundai_false_speed_one = msg->data[5] == 1U;
    safety.hyundai_ems366_answered = true;
    safety.hyundai_false_speed_goes_on = true;
  }
  return allowed;
}

// WhiskersPilot, opt-in and only together with 1 km/h: panda leaves out every 9th or 19th answer, so that the power steering reads the real speed at a steady
// rate. To find out whether that, or the 1, keeps away its fault after 5 s at 41 km/h and more. Only while it steers by angle on a straight road at 25 mph and
// more, with the wheel within 10 degrees of the middle: it might let go. Anything else begins the count anew. Without the flag every real one is answered
static bool hyundai_real_speed_passes(void) {
  const uint32_t EVERY_9TH = 4096U;    // in the alternative experience, as Hyundai's safety parameter has no free bit
  const uint32_t EVERY_19TH = 8192U;
  const int MIDDLE = 100;              // 0.1 degrees
  const float FROM = 11.176f;          // m/s, 25 mph

  const uint32_t flags = (uint32_t)safety_setup.alternative_experience;
  const uint8_t every = GET_FLAG(flags, EVERY_9TH) ? 9U : (GET_FLAG(flags, EVERY_19TH) ? 19U : 0U);
  const bool straight = !safety_max_limit_check(safety.angle_meas.max, MIDDLE, -MIDDLE) && !safety_max_limit_check(safety.angle_meas.min, MIDDLE, -MIDDLE);
  const bool counts = (every != 0U) && safety.hyundai_false_speed_one && (safety.hyundai_mdps_state == 5U) && straight &&
                      (vehicle_speed_ms(safety.vehicle_speed.min) >= FROM);

  bool passes = false;
  if (counts) {
    safety.hyundai_real_speed_count += 1U;
    passes = safety.hyundai_real_speed_count >= every;
  }
  if (!counts || passes) {
    safety.hyundai_real_speed_count = 0U;
  }
  return passes;
}

static bool hyundai_reply_hook(const CANPacket_t *msg, CANPacket_t *reply) {
  bool replies = false;
  if (safety.hyundai_false_speed_goes_on && msg_matches(msg, 0x366U, 0U)) {
    // after a pause openpilot has to begin again, or the time for the handshake would start anew
    const bool no_pause = safety_get_ts_elapsed(safety_ts, safety.hyundai_false_speed_ts) <= 50000U;
    safety.hyundai_false_speed_goes_on = hyundai_false_speed_now() && no_pause;
    replies = safety.hyundai_false_speed_goes_on && (GET_BYTES_LE(msg, 0, 4) != 0U);
    if (replies) {
      // also if it is left out: openpilot must not fill the gap. The time for a pause goes on, as that goes by the real ones
      safety.hyundai_ems366_answered = true;
      replies = !hyundai_real_speed_passes();
      reply->data[5] = (safety.hyundai_false_speed_one && (safety.hyundai_mdps_state == 5U)) ? 1U : 0U;
    }
  }
  return replies;
}

static void hyundai_rx_hook(const CANPacket_t *msg) {
  // WhiskersPilot: only the parking steering test reads these
  if (safety_setup.hyundai_spas_test) {
    if (msg_matches(msg, 0x2B0U, 0U)) {
      update_sample(&safety.angle_meas, to_signed(GET_BYTES_LE(msg, 0, 2), 16));
      safety.hyundai_angle_ts = safety_ts;
    }
    if (msg_matches(msg, 0x367U, 0U)) {
      safety.hyundai_in_park = (msg->data[4] & 0xFU) == 0U;
      safety.hyundai_in_drive = (msg->data[4] & 0xFU) == 5U;
      safety.hyundai_park_ts = safety_ts;
    }
    if (msg_matches(msg, 0x366U, 0U)) {
      for (int i = 3; i > 0; i--) {
        safety.hyundai_ems366[i] = safety.hyundai_ems366[i - 1];
        safety.hyundai_ems366_rest[i] = safety.hyundai_ems366_rest[i - 1];
      }
      safety.hyundai_ems366[0] = GET_BYTES_LE(msg, 0, 4);
      safety.hyundai_ems366_rest[0] = msg->data[4] | ((uint32_t)msg->data[6] << 8);
      safety.hyundai_ems366_ts = safety_ts;
      safety.hyundai_ems366_answered = false;
    }
    if (msg_matches(msg, 0x381U, 0U)) {
      hyundai_mdps_state_check((uint8_t)((GET_BYTES_LE(msg, 0, 2) >> 7) & 0xFU));
    }
  }

  // SCC12 is on bus 2 for camera-based SCC cars, bus 0 on all others
  if (!safety_setup.hyundai_longitudinal && msg_matches(msg, 0x421U, safety_setup.hyundai_camera_scc ? 2U : 0U)) {
    // 2 bits: 13-14
    bool cruise_engaged = ((GET_BYTES_LE(msg, 0, 4) >> 13) & 0x3U) != 0U;
    hyundai_common_cruise_state_check(cruise_engaged);
  }

  if (msg_matches(msg, 0x251U, 0U)) {
    int torque_driver_new = from_offset(GET_BYTES_LE(msg, 0, 2) & 0x7ffU, 1024);
    // update array of samples
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // ACC steering wheel buttons
  if (msg_matches(msg, 0x4F1U, 0U)) {
    uint8_t cruise_button = msg->data[0] & 0x7U;
    bool main_button = GET_BIT(msg, 3U);
    hyundai_common_cruise_buttons_check(cruise_button, main_button);
  }

  // gas press, different for EV, hybrid, and ICE models
  if (msg_matches(msg, 0x371U, 0U) && safety_setup.hyundai_ev_gas_signal) {
    // Accel_Pedal_Pos: bit 7 of byte 3 and bits 0-6 of byte 4
    safety.gas_pressed = ((msg->data[3] >> 7) | (msg->data[4] & 0x7FU)) != 0U;
  } else if (msg_matches(msg, 0x371U, 0U) && safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = msg->data[7] != 0U;
  } else if (safety_setup.hyundai_fcev_gas_signal && msg_matches(msg, 0x91U, 0U)) {
    safety.gas_pressed = msg->data[6] != 0U;
  } else if (msg_matches(msg, 0x260U, 0U) && !safety_setup.hyundai_ev_gas_signal && !safety_setup.hyundai_hybrid_gas_signal && !safety_setup.hyundai_fcev_gas_signal) {
    safety.gas_pressed = (msg->data[7] >> 6) != 0U;
  } else {
    // not a gas message for this platform
  }

  // sample wheel speed, averaging opposite corners
  if (msg_matches(msg, 0x386U, 0U)) {
    uint32_t front_left_speed = GET_BYTES_LE(msg, 0, 2) & 0x3FFFU;
    uint32_t rear_right_speed = GET_BYTES_LE(msg, 6, 2) & 0x3FFFU;
    safety.vehicle_moving = (front_left_speed > HYUNDAI_STANDSTILL_THRSLD) || (rear_right_speed > HYUNDAI_STANDSTILL_THRSLD);
    // WhiskersPilot: only the limits for steering at low speed read it. 1/32 km/h for each wheel
    UPDATE_VEHICLE_SPEED((float)(front_left_speed + rear_right_speed) / 64.0f * KPH_TO_MS);
  }

  if (msg_matches(msg, 0x394U, 0U)) {
    safety.brake_pressed = ((msg->data[5] >> 5U) & 0x3U) == 0x2U;
  }
}

static bool hyundai_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits HYUNDAI_STEERING_LIMITS = HYUNDAI_LIMITS(384, 3, 7);
  const TorqueSteeringLimits HYUNDAI_STEERING_LIMITS_ALT = HYUNDAI_LIMITS(270, 2, 3);
  const TorqueSteeringLimits HYUNDAI_STEERING_LIMITS_ALT_2 = HYUNDAI_LIMITS(170, 2, 3);

  // WhiskersPilot: opt-in, set by the driver (HyundaiSafetyFlags.LOW_SPEED_TORQUE), for turns and tight bends. Older Hyundai and Kia EPS units were
  // found to fault beyond 409. Everything else, the driver's say included, is as with the usual limits, and so is the torque from 40 mph on
  const TorqueSteeringLimits HYUNDAI_STEERING_LIMITS_LOW_SPEED = {
    .max_torque = 409,
    .dynamic_max_torque = true,
    .max_torque_lookup = {
      {15.0f, 18.0f, 18.0f},
      {409.0f, 384.0f, 384.0f},
    },
    .max_rate_up = 3,
    .max_rate_down = 7,
    .max_rt_delta = 112,
    .driver_torque_allowance = 50,
    .driver_torque_multiplier = 2,
    .type = TorqueDriverLimited,
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,
    .has_steer_req_tolerance = true,
  };

  bool tx = true;

  // FCA11: Block any potential actuation
  if (msg->addr == 0x38DU) {
    uint8_t CR_VSM_DecCmd = msg->data[1];
    bool FCA_CmdAct = GET_BIT(msg, 20U);
    bool CF_VSM_DecCmdAct = GET_BIT(msg, 31U);

    if ((CR_VSM_DecCmd != 0U) || FCA_CmdAct || CF_VSM_DecCmdAct) {
      tx = false;
    }
  }

  // ACCEL: safety check
  if (msg->addr == 0x421U) {
    int desired_accel_raw = from_offset(GET_BYTES_LE(msg, 3, 2) & 0x7FFU, 1023);
    int desired_accel_val = from_offset(GET_BYTES_LE(msg, 4, 2) >> 5, 1023);

    uint8_t aeb_decel_cmd = msg->data[2];
    bool aeb_req = GET_BIT(msg, 54U);
    bool aeb_stop_req = GET_BIT(msg, 55U);

    // WhiskersPilot: opt-in, set by the driver (HyundaiSafetyFlags.STRONG_BRAKING). Everything else is checked as usual
    static const LongitudinalLimits HYUNDAI_LONG_LIMITS_STRONG_BRAKING = {
      .max_accel = 200,   // 1/100 m/s2
      .min_accel = -600,  // 1/100 m/s2
    };
    const LongitudinalLimits limits = safety_setup.hyundai_strong_braking ? HYUNDAI_LONG_LIMITS_STRONG_BRAKING : HYUNDAI_LONG_LIMITS;
    const bool raw_violation = longitudinal_accel_checks(desired_accel_raw, limits);
    const bool val_violation = longitudinal_accel_checks(desired_accel_val, limits);
    bool violation = raw_violation || val_violation;
    if ((aeb_decel_cmd != 0U) || aeb_req || aeb_stop_req) {
      violation = true;
    }

    if (violation) {
      tx = false;
    }
  }

  // LKA STEER: safety check
  if (msg->addr == 0x340U) {
    int desired_torque = from_offset((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x7ffU, 1024);
    bool steer_req = GET_BIT(msg, 27U);

    // WhiskersPilot, TEST VERSION ONLY: never torque and parking steering together
    const bool with_spas = safety_setup.hyundai_spas_test && safety.hyundai_spas_steers && (steer_req || (desired_torque != 0)) &&
                           (safety_get_ts_elapsed(safety_ts, safety.hyundai_spas_ts) < 200000U);

    const TorqueSteeringLimits usual = safety_setup.hyundai_alt_limits_2 ? HYUNDAI_STEERING_LIMITS_ALT_2 :
                                       safety_setup.hyundai_alt_limits ? HYUNDAI_STEERING_LIMITS_ALT :
                                       safety_setup.hyundai_low_speed_torque ? HYUNDAI_STEERING_LIMITS_LOW_SPEED : HYUNDAI_STEERING_LIMITS;

    // WhiskersPilot: opt-in, set by the driver (HyundaiSafetyFlags.LOW_SPEED_TORQUE_RATE). 4 instead of 3 per message is 2.2 m/s^3 sideways on the 2020
    // Sonata, within the 2.5 that opendbc holds every car to. The check over 250 ms keeps its usual share of slack for messages that come in bunches
    const bool faster = safety_setup.hyundai_low_speed_torque_rate && (vehicle_speed_ms(safety.vehicle_speed.min) < 16.0f);
    const TorqueSteeringLimits limits = {
      .max_torque = usual.max_torque,
      .dynamic_max_torque = usual.dynamic_max_torque,
      .max_torque_lookup = usual.max_torque_lookup,
      .max_rate_up = faster ? 4 : usual.max_rate_up,
      .max_rate_down = usual.max_rate_down,
      .max_rt_delta = faster ? 150 : usual.max_rt_delta,
      .driver_torque_allowance = usual.driver_torque_allowance,
      .driver_torque_multiplier = usual.driver_torque_multiplier,
      .type = usual.type,
      .max_torque_error = usual.max_torque_error,
      .min_valid_request_frames = usual.min_valid_request_frames,
      .max_invalid_request_frames = usual.max_invalid_request_frames,
      .min_valid_request_rt_interval = usual.min_valid_request_rt_interval,
      .has_steer_req_tolerance = usual.has_steer_req_tolerance,
    };

    // WhiskersPilot: see hyundai_torque_begins
    if (desired_torque != 0) {
      if (!with_spas && hyundai_torque_begins(desired_torque)) {
        safety.desired_torque_last = desired_torque;
        safety.rt_torque_last = desired_torque;
        safety.ts_torque_check_last = safety_ts;
      }
      safety.hyundai_torque_may_begin = false;
    }

    if (steer_torque_cmd_checks(desired_torque, steer_req, limits)) {
      tx = false;
    }

    if (with_spas) {
      // not sent, so it doesn't count: otherwise it could rise unseen, and begin with all of that after the angle
      tx = false;
      safety.desired_torque_last = 0;
      safety.rt_torque_last = 0;
      safety.ts_torque_check_last = safety_ts;
    }
  }

  // the upper half of SPAS11's first byte is a test mode of the power steering and two unknown bits. openpilot never sets them
  if ((msg->addr == 0x390U) && (((msg->data[0] >> 4) != 0U) || !hyundai_spas_tx_allowed(msg))) {
    tx = false;
  }

  if ((msg->addr == 0x366U) && !hyundai_false_speed_allowed(msg)) {
    tx = false;
  }

  // UDS: Only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if (msg->addr == 0x7D0U) {
    if (GET_BYTES_64_LE(msg, 0, 8) != 0x0000000000803E02ULL) {
      tx = false;
    }
  }

  // BUTTONS: used for resume spamming and cruise cancellation
  if ((msg->addr == 0x4F1U) && !safety_setup.hyundai_longitudinal) {
    uint8_t button = msg->data[0] & 0x7U;

    bool allowed_resume = (button == 1U) && safety.controls_allowed;
    bool allowed_cancel = (button == 4U) && safety.cruise_engaged_prev;
    // WhiskersPilot: opt-in "set speed down", only while the car's cruise is engaged, and never together with the main button
    bool allowed_set = safety_setup.hyundai_set_speed_buttons && (button == 2U) && safety.controls_allowed && safety.cruise_engaged_prev &&
                       !GET_BIT(msg, 3U);
    if (!(allowed_resume || allowed_cancel || allowed_set)) {
      tx = false;
    }
  }

  return tx;
}

static safety_config hyundai_init(uint16_t param) {
  static const CanMsg HYUNDAI_LONG_TX_MSGS[] = {
    HYUNDAI_LONG_COMMON_TX_MSGS(0)
    {0x38D, 0, 8, .check_relay = false},  // FCA11 Bus 0
    {0x483, 0, 8, .check_relay = false},  // FCA12 Bus 0
    {0x7D0, 0, 8, .check_relay = false},  // radar UDS TX addr Bus 0 (for radar disable)
  };

  // WhiskersPilot: an interceptor on the radar holds back its SCC messages while openpilot sends them. The radar keeps running and
  // sends FCA11 and FCA12 itself, so openpilot may neither send those nor talk to the radar's diagnostics, which could turn it off
  static const CanMsg HYUNDAI_RADAR_INTERCEPTOR_LONG_TX_MSGS[] = {
    HYUNDAI_COMMON_TX_MSGS(0)
    HYUNDAI_SCC_TX_MSGS
  };

  // WhiskersPilot, TEST VERSION ONLY: see hyundai_spas_tx_allowed
  static const CanMsg HYUNDAI_SPAS_TEST_TX_MSGS[] = {
    HYUNDAI_LONG_COMMON_TX_MSGS(0)
    {0x38D, 0, 8, .check_relay = false},  // FCA11 Bus 0
    {0x483, 0, 8, .check_relay = false},  // FCA12 Bus 0
    {0x7D0, 0, 8, .check_relay = false},  // radar UDS TX addr Bus 0 (for radar disable)
    {0x390, 0, 7, .check_relay = false},  // SPAS11 Bus 0
    {0x366, 0, 7, .check_relay = false},  // EMS_366 Bus 0, see hyundai_false_speed_allowed
  };

  static const CanMsg HYUNDAI_CAMERA_SCC_TX_MSGS[] = {
    HYUNDAI_COMMON_TX_MSGS(2)
  };

  static const CanMsg HYUNDAI_CAMERA_SCC_LONG_TX_MSGS[] = {
    HYUNDAI_LONG_COMMON_TX_MSGS(2)
  };

  hyundai_common_init(param);
  safety_setup.hyundai_legacy = false;

  // WhiskersPilot, TEST VERSION ONLY. On CAN FD the same bit means something else
  const uint16_t HYUNDAI_PARAM_SPAS_TEST = 32;
  safety_setup.hyundai_spas_test = safety_setup.hyundai_longitudinal && !safety_setup.hyundai_camera_scc && !safety_setup.hyundai_radar_interceptor &&
                                   GET_FLAG(param, HYUNDAI_PARAM_SPAS_TEST);
  // the two bits only mean something else on CAN FD. 13, 27 and 47 mph, or no cap of its own
  const bool spas_cap_low = GET_FLAG(param, 16U);
  const bool spas_cap_high = GET_FLAG(param, 128U);
  safety_setup.hyundai_spas_speed_cap = (spas_cap_low && spas_cap_high) ? 0.f : (spas_cap_high ? 21.0f : (spas_cap_low ? 12.1f : 5.8f));

  // WhiskersPilot: opt-in, the parked car straightens its wheel without a foot on the brake. All 16 bits are in use: with the car's own cruise this one
  // means the set speed buttons, which never go with SPAS11
  safety_setup.hyundai_spas_straighten = safety_setup.hyundai_spas_test && GET_FLAG(param, 4096U);

  // WhiskersPilot: opt-in "steer after braking", only where openpilot controls the speed: the car's own cruise ends on the brake by itself
  const uint16_t HYUNDAI_PARAM_STEER_AFTER_BRAKING = 32768;
  safety.lateral_after_braking_option = safety_setup.hyundai_longitudinal && GET_FLAG(param, HYUNDAI_PARAM_STEER_AFTER_BRAKING);

  safety_config ret;
  if (safety_setup.hyundai_longitudinal) {
    // Use CLU11 (buttons) to manage controls allowed instead of SCC cruise state
    static const RxCheck hyundai_long_rx_checks[] = {
      HYUNDAI_COMMON_RX_CHECKS
      HYUNDAI_WHL_SPD_TCS_RX_CHECKS
    };

    static const RxCheck hyundai_fcev_long_rx_checks[] = {
      HYUNDAI_COMMON_RX_CHECKS
      HYUNDAI_WHL_SPD_TCS_RX_CHECKS
      HYUNDAI_FCEV_GAS_ADDR_CHECK
    };

    // WhiskersPilot, TEST VERSION ONLY: also the wheel's angle, the lever and the power steering's parking state.
    // The 2020 Sonata sends 0x2B0 with 6 bytes, not the 5 of the DBC
    static const RxCheck hyundai_spas_test_rx_checks[] = {
      HYUNDAI_COMMON_RX_CHECKS
      HYUNDAI_WHL_SPD_TCS_RX_CHECKS
      {.msg = {{0x2B0, 0, 6, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{0x367, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{0x366, 0, 7, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{0x381, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };

    if (safety_setup.hyundai_spas_test) {
      SET_RX_CHECKS(hyundai_spas_test_rx_checks, ret);
    } else if (safety_setup.hyundai_fcev_gas_signal) {
      SET_RX_CHECKS(hyundai_fcev_long_rx_checks, ret);
    } else {
      SET_RX_CHECKS(hyundai_long_rx_checks, ret);
    }
    if (safety_setup.hyundai_camera_scc) {
      SET_TX_MSGS(HYUNDAI_CAMERA_SCC_LONG_TX_MSGS, ret);
    } else if (safety_setup.hyundai_radar_interceptor) {
      SET_TX_MSGS(HYUNDAI_RADAR_INTERCEPTOR_LONG_TX_MSGS, ret);
    } else if (safety_setup.hyundai_spas_test) {
      SET_TX_MSGS(HYUNDAI_SPAS_TEST_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HYUNDAI_LONG_TX_MSGS, ret);
    }
  } else if (safety_setup.hyundai_camera_scc) {
    static const RxCheck hyundai_cam_scc_rx_checks[] = {
      HYUNDAI_COMMON_RX_CHECKS
      HYUNDAI_WHL_SPD_TCS_RX_CHECKS
      HYUNDAI_SCC12_ADDR_CHECK(2)
    };

    ret = BUILD_SAFETY_CFG(hyundai_cam_scc_rx_checks, HYUNDAI_CAMERA_SCC_TX_MSGS);
  } else {
    static const RxCheck hyundai_rx_checks[] = {
       HYUNDAI_COMMON_RX_CHECKS
       HYUNDAI_WHL_SPD_TCS_RX_CHECKS
       HYUNDAI_SCC12_ADDR_CHECK(0)
    };

    static const RxCheck hyundai_fcev_rx_checks[] = {
      HYUNDAI_COMMON_RX_CHECKS
      HYUNDAI_WHL_SPD_TCS_RX_CHECKS
      HYUNDAI_SCC12_ADDR_CHECK(0)
      HYUNDAI_FCEV_GAS_ADDR_CHECK
    };

    SET_TX_MSGS(HYUNDAI_TX_MSGS, ret);
    if (safety_setup.hyundai_fcev_gas_signal) {
      SET_RX_CHECKS(hyundai_fcev_rx_checks, ret);
    } else {
      SET_RX_CHECKS(hyundai_rx_checks, ret);
    }
  }
  return ret;
}

static safety_config hyundai_legacy_init(uint16_t param) {
  // older hyundai models have less checks due to missing counters and checksums
  static const RxCheck hyundai_legacy_rx_checks[] = {
    HYUNDAI_COMMON_RX_CHECKS
    HYUNDAI_LEGACY_WHL_SPD_TCS_RX_CHECKS
    HYUNDAI_SCC12_ADDR_CHECK(0)
  };

  hyundai_common_init(param);
  safety_setup.hyundai_legacy = true;
  safety_setup.hyundai_longitudinal = false;
  safety_setup.hyundai_camera_scc = false;
  return BUILD_SAFETY_CFG(hyundai_legacy_rx_checks, HYUNDAI_TX_MSGS);
}

static const safety_hooks hyundai_hooks = {
  .init = hyundai_init,
  .rx = hyundai_rx_hook,
  .tx = hyundai_tx_hook,
  .reply = hyundai_reply_hook,
  .get_counter = hyundai_get_counter,
  .get_checksum = hyundai_get_checksum,
  .compute_checksum = hyundai_compute_checksum,
};

static const safety_hooks hyundai_legacy_hooks = {
  .init = hyundai_legacy_init,
  .rx = hyundai_rx_hook,
  .tx = hyundai_tx_hook,
  .get_counter = hyundai_get_counter,
  .get_checksum = hyundai_get_checksum,
  .compute_checksum = hyundai_compute_checksum,
};

#endif  // SAFETY_MODES_HYUNDAI_H
