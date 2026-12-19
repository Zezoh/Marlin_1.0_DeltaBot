/*
  stepper.cpp - stepper motor driver: executes motion plans using stepper motors
  Part of Grbl

  Copyright (c) 2009-2011 Simen Svale Skogsrud

  Grbl is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Grbl is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Grbl.  If not, see <http://www.gnu.org/licenses/>.
*/

/* The timer calculations of this module informed by the 'RepRap cartesian firmware' by Zack Smith
   and Philipp Tiefenbacher. */

#include "Marlin.h"
#include "stepper.h"
#include "planner.h"
#include "temperature.h"
#include "language.h"
#include "cardreader.h"
#include "speed_lookuptable.h"
#include "fsr_track.h"

//===========================================================================
//============================= public variables ============================
//===========================================================================
block_t *current_block;  // A pointer to the block currently being traced

//===========================================================================
//============================= private variables ===========================
//===========================================================================
// Variables used by the stepper driver interrupt
static unsigned char out_bits;  // The direction bits of the current block
// A block has at most MAX_BLOCK_STEP_EVENTS step events (plan_buffer_line splits longer moves): its counters and counts are
// 16 bit, which on an 8 bit processor takes about half the time of 32 bit ones in every step of the interrupt.
static int16_t counter_x,  // Counter variables for the bresenham line tracer
    counter_y,
    counter_z,
    counter_e;
static int16_t steps_x, steps_y, steps_z, steps_e;  // the current block's steps of each axis
static uint16_t events_total;                       // ... and its step events
volatile static uint16_t step_events_completed;     // The number of step events executed in the current block
static long acceleration_time, deceleration_time;
static unsigned short acc_step_rate;  // needed for deceleration start point
static char step_loops;
static unsigned short OCR1A_nominal;
static unsigned short step_loops_nominal;

volatile long endstops_trigsteps[3] = {0, 0, 0};
static volatile bool endstop_x_hit = false;
static volatile bool endstop_y_hit = false;
static volatile bool endstop_z_hit = false;

static bool old_x_max_endstop = false;
static bool old_y_max_endstop = false;
static bool old_z_max_endstop = false;

static bool check_endstops = true;

// FSR Z probe: while armed, a reading that differs from the reference by the threshold stops the block.
static volatile bool probe_armed = false;
static volatile bool probe_hit = false;
static volatile long probe_ref16 = 0;  // reference x 16, see fsr_track.h
static volatile unsigned char probe_seq = 0;
static volatile unsigned int probe_threshold = 0;
static volatile unsigned int probe_peak = 0;

volatile long count_position[NUM_AXIS] = {0, 0, 0, 0};
volatile signed char count_direction[NUM_AXIS] = {1, 1, 1, 1};

//===========================================================================
//============================= functions ===================================
//===========================================================================

// intRes = intIn1 * intIn2 >> 16
// uses:
// r26 to store 0
// r27 to store the byte 1 of the 24 bit result
#define MultiU16X8toH16(intRes, charIn1, intIn2) \
  asm volatile(                                  \
      "clr r26 \n\t"                             \
      "mul %A1, %B2 \n\t"                        \
      "movw %A0, r0 \n\t"                        \
      "mul %A1, %A2 \n\t"                        \
      "add %A0, r1 \n\t"                         \
      "adc %B0, r26 \n\t"                        \
      "lsr r0 \n\t"                              \
      "adc %A0, r26 \n\t"                        \
      "adc %B0, r26 \n\t"                        \
      "clr r1 \n\t"                              \
      : "=&r"(intRes)                            \
      : "d"(charIn1),                            \
        "d"(intIn2)                              \
      : "r26")

// intRes = longIn1 * longIn2 >> 24
// uses:
// r26 to store 0
// r27 to store the byte 1 of the 48bit result
#define MultiU24X24toH16(intRes, longIn1, longIn2) \
  asm volatile(                                    \
      "clr r26 \n\t"                               \
      "mul %A1, %B2 \n\t"                          \
      "mov r27, r1 \n\t"                           \
      "mul %B1, %C2 \n\t"                          \
      "movw %A0, r0 \n\t"                          \
      "mul %C1, %C2 \n\t"                          \
      "add %B0, r0 \n\t"                           \
      "mul %C1, %B2 \n\t"                          \
      "add %A0, r0 \n\t"                           \
      "adc %B0, r1 \n\t"                           \
      "mul %A1, %C2 \n\t"                          \
      "add r27, r0 \n\t"                           \
      "adc %A0, r1 \n\t"                           \
      "adc %B0, r26 \n\t"                          \
      "mul %B1, %B2 \n\t"                          \
      "add r27, r0 \n\t"                           \
      "adc %A0, r1 \n\t"                           \
      "adc %B0, r26 \n\t"                          \
      "mul %C1, %A2 \n\t"                          \
      "add r27, r0 \n\t"                           \
      "adc %A0, r1 \n\t"                           \
      "adc %B0, r26 \n\t"                          \
      "mul %B1, %A2 \n\t"                          \
      "add r27, r1 \n\t"                           \
      "adc %A0, r26 \n\t"                          \
      "adc %B0, r26 \n\t"                          \
      "lsr r27 \n\t"                               \
      "adc %A0, r26 \n\t"                          \
      "adc %B0, r26 \n\t"                          \
      "clr r1 \n\t"                                \
      : "=&r"(intRes)                              \
      : "d"(longIn1),                              \
        "d"(longIn2)                               \
      : "r26", "r27")

#define ENABLE_STEPPER_DRIVER_INTERRUPT() TIMSK1 |= (1 << OCIE1A)
#define DISABLE_STEPPER_DRIVER_INTERRUPT() TIMSK1 &= ~(1 << OCIE1A)

void checkHitEndstops()
{
  if (endstop_x_hit || endstop_y_hit || endstop_z_hit) {
    SERIAL_ECHO_START;
    SERIAL_ECHOPGM(MSG_ENDSTOPS_HIT);
    if (endstop_x_hit) {
      SERIAL_ECHOPAIR(" X:", (float)endstops_trigsteps[X_AXIS] / axis_steps_per_unit[X_AXIS]);
    }
    if (endstop_y_hit) {
      SERIAL_ECHOPAIR(" Y:", (float)endstops_trigsteps[Y_AXIS] / axis_steps_per_unit[Y_AXIS]);
    }
    if (endstop_z_hit) {
      SERIAL_ECHOPAIR(" Z:", (float)endstops_trigsteps[Z_AXIS] / axis_steps_per_unit[Z_AXIS]);
    }
    SERIAL_ECHOLN("");
    endstops_hit_on_purpose();
  }
}

void endstops_hit_on_purpose()
{
  endstop_x_hit = false;
  endstop_y_hit = false;
  endstop_z_hit = false;
}

void enable_endstops(bool check)
{
  check_endstops = check;
}

// Arm the probe: the reference is the reading now, the threshold is in ADC counts.
void st_probe_arm(unsigned int threshold)
{
  CRITICAL_SECTION_START;
  probe_ref16 = (long)fsr_raw << 4;
  probe_seq = fsr_seq;
  probe_threshold = threshold;
  probe_peak = 0;
  probe_hit = false;
  probe_armed = true;
  CRITICAL_SECTION_END;
}

void st_probe_disarm()
{
  probe_armed = false;
}

bool st_probe_hit() { return probe_hit; }

// Largest deviation from the reference seen since arming (ADC counts)
unsigned int st_probe_peak() { return probe_peak; }

//         __________________________
//        /|                        |\     _________________         ^
//       / |                        | \   /|               |\        |
//      /  |                        |  \ / |               | \       s
//     /   |                        |   |  |               |  \      p
//    /    |                        |   |  |               |   \     e
//   +-----+------------------------+---+--+---------------+----+    e
//   |               BLOCK 1            |      BLOCK 2          |    d
//
//                           time ----->
//
//  The trapezoid is the shape of the speed curve over time. It starts at block->initial_rate, accelerates
//  until block->accelerate_until step events are completed, then keeps going at constant speed until
//  step_events_completed reaches block->decelerate_after, after which it decelerates until the trapezoid
//  generator is reset. The slope of acceleration is calculated with the leib ramp algorithm.

void st_wake_up()
{
  ENABLE_STEPPER_DRIVER_INTERRUPT();
}

// Convert a step rate (steps/s) to a timer interval and set step_loops (steps per interrupt)
FORCE_INLINE unsigned short calc_timer(unsigned short step_rate)
{
  unsigned short timer;
  if (step_rate > MAX_STEP_FREQUENCY) step_rate = MAX_STEP_FREQUENCY;

  if (step_rate > 20000) {  // If steprate > 20kHz >> step 4 times
    step_rate = (step_rate >> 2) & 0x3fff;
    step_loops = 4;
  } else if (step_rate > 10000) {  // If steprate > 10kHz >> step 2 times
    step_rate = (step_rate >> 1) & 0x7fff;
    step_loops = 2;
  } else {
    step_loops = 1;
  }

  if (step_rate < (F_CPU / 500000)) step_rate = (F_CPU / 500000);
  step_rate -= (F_CPU / 500000);  // Correct for minimal speed
  if (step_rate >= (8 * 256)) {   // higher step rate. The fast table covers rows 8..39: lookups always arrive
                                  // here with step_rate in 2048..10000 (see the halving above), so (step_rate>>8)
                                  // minus SPEED_FAST_TABLE_ROW_OFFSET never leaves the 32-row table.
    unsigned short table_address = (unsigned short)&speed_lookuptable_fast[(unsigned char)((step_rate >> 8) - SPEED_FAST_TABLE_ROW_OFFSET)][0];
    unsigned char tmp_step_rate = (step_rate & 0x00ff);
    unsigned short gain = (unsigned short)pgm_read_word_near(table_address + 2);
    MultiU16X8toH16(timer, tmp_step_rate, gain);
    timer = (unsigned short)pgm_read_word_near(table_address) - timer;
  } else {  // lower step rates
    unsigned short table_address = (unsigned short)&speed_lookuptable_slow[0][0];
    table_address += ((step_rate) >> 1) & 0xfffc;
    timer = (unsigned short)pgm_read_word_near(table_address);
    timer -= (((unsigned short)pgm_read_word_near(table_address + 2) * (unsigned char)(step_rate & 0x0007)) >> 3);
  }
  if (timer < 100) timer = 100;  // (20kHz: this should never happen) never print here: this runs in the interrupt
  return timer;
}

// Initializes the trapezoid generator from the current block. Called whenever a new block begins.
FORCE_INLINE void trapezoid_generator_reset()
{
  deceleration_time = 0;
  // step_rate to timer interval
  OCR1A_nominal = calc_timer(current_block->nominal_rate);
  // make a note of the number of step loops required at nominal speed
  step_loops_nominal = step_loops;
  acc_step_rate = current_block->initial_rate;
  acceleration_time = calc_timer(acc_step_rate);
  OCR1A = acceleration_time;
}

// Set the direction pins and the per axis count direction of a new block
FORCE_INLINE void set_directions()
{
  out_bits = current_block->direction_bits;

  if (out_bits & (1 << X_AXIS)) {
    WRITE(X_DIR_PIN, INVERT_X_DIR);
    count_direction[X_AXIS] = -1;
  } else {
    WRITE(X_DIR_PIN, !INVERT_X_DIR);
    count_direction[X_AXIS] = 1;
  }

  if (out_bits & (1 << Y_AXIS)) {
    WRITE(Y_DIR_PIN, INVERT_Y_DIR);
    count_direction[Y_AXIS] = -1;
  } else {
    WRITE(Y_DIR_PIN, !INVERT_Y_DIR);
    count_direction[Y_AXIS] = 1;
  }

  if (out_bits & (1 << Z_AXIS)) {
    WRITE(Z_DIR_PIN, INVERT_Z_DIR);
    count_direction[Z_AXIS] = -1;
  } else {
    WRITE(Z_DIR_PIN, !INVERT_Z_DIR);
    count_direction[Z_AXIS] = 1;
  }

  if (out_bits & (1 << E_AXIS)) {
    REV_E_DIR();
    count_direction[E_AXIS] = -1;
  } else {
    NORM_E_DIR();
    count_direction[E_AXIS] = 1;
  }
}

// Check an endstop. The endstop has to be hit in two interrupts in a row (debounce)
// and the block has to move that axis. Stops the block when hit.
#define CHECK_ENDSTOP(AXIS, axis, MM, mm)                                              \
  if (check_endstops) {                                                                \
    bool endstop = (READ(AXIS##_##MM##_PIN) != AXIS##_##MM##_ENDSTOP_INVERTING);       \
    if (endstop && old_##axis##_##mm##_endstop && (current_block->steps_##axis > 0)) { \
      endstops_trigsteps[AXIS##_AXIS] = count_position[AXIS##_AXIS];                   \
      endstop_##axis##_hit = true;                                                     \
      step_events_completed = events_total;                                            \
    }                                                                                  \
    old_##axis##_##mm##_endstop = endstop;                                             \
  }

// The step pins are written without a critical section: the interrupt is not interrupted itself, and the one-instruction
// write the critical section protects only matters for ports above 0x100 (the Z step pin), where the guard costs
// about 10 cycles and makes the compiler reload every variable from memory after it.
#define STEP_WRITE(IO, v) _WRITE_NC(IO, v)

// Do a step of a motor if its bresenham counter overflows. moved_axis counts the steps of this interrupt (with their
// sign); they are added to count_position once, when the steps of the interrupt are done.
#define STEP_AXIS(AXIS, axis)                               \
  c_##axis += s_##axis;                                     \
  if (c_##axis > 0) {                                       \
    STEP_WRITE(AXIS##_STEP_PIN, !INVERT_##AXIS##_STEP_PIN); \
    c_##axis -= n_total;                                    \
    moved_##axis += dir_##axis;                             \
    STEP_WRITE(AXIS##_STEP_PIN, INVERT_##AXIS##_STEP_PIN);  \
  }

// "The Stepper Driver Interrupt" - This timer interrupt is the workhorse.
// It pops blocks from the block_buffer and executes them by pulsing the stepper pins appropriately.
ISR(TIMER1_COMPA_vect)
{
  // If there is no current block, attempt to pop one from the buffer
  if (current_block == NULL) {
    current_block = plan_get_current_block();  // NULL if the buffer is empty
    if (current_block != NULL) {
      trapezoid_generator_reset();
      events_total = current_block->step_event_count;
      steps_x = current_block->steps_x;
      steps_y = current_block->steps_y;
      steps_z = current_block->steps_z;
      steps_e = current_block->steps_e;
      counter_x = -(int16_t)(events_total >> 1);
      counter_y = counter_x;
      counter_z = counter_x;
      counter_e = counter_x;
      step_events_completed = 0;
      set_directions();
    } else {
      OCR1A = 2000;  // 1kHz.
      return;
    }
  }

  // Check the max endstops while a tower moves up (a delta only has max endstops)
  if (!(out_bits & (1 << X_AXIS))) CHECK_ENDSTOP(X, x, MAX, max)
  if (!(out_bits & (1 << Y_AXIS))) CHECK_ENDSTOP(Y, y, MAX, max)
  if (!(out_bits & (1 << Z_AXIS))) CHECK_ENDSTOP(Z, z, MAX, max)

  if (probe_armed) {
    unsigned int raw = fsr_raw;
    unsigned int ref = fsr_track_reference(probe_ref16);
    unsigned int delta = raw > ref ? raw - ref : ref - raw;
    if (delta > probe_peak) probe_peak = delta;
    if (delta >= probe_threshold) {
      probe_hit = true;
      step_events_completed = events_total;
    } else if (fsr_seq != probe_seq) {  // a new reading, no contact: the reference follows slow drift
      probe_seq = fsr_seq;
      long r = probe_ref16;
      fsr_track_update(r, raw);
      probe_ref16 = r;
    }
  }

  const int8_t dir_x = count_direction[X_AXIS], dir_y = count_direction[Y_AXIS], dir_z = count_direction[Z_AXIS], dir_e = count_direction[E_AXIS];
  int8_t moved_x = 0, moved_y = 0, moved_z = 0, moved_e = 0;
  uint16_t done = step_events_completed;
  // the counters and step counts live in registers for the steps of this interrupt (the compiler does not keep
  // file-scope variables in registers around the writes to the step pins)
  int16_t c_x = counter_x, c_y = counter_y, c_z = counter_z, c_e = counter_e;
  const int16_t s_x = steps_x, s_y = steps_y, s_z = steps_z, s_e = steps_e, n_total = events_total;
  for (int8_t i = 0; i < step_loops; i++) {  // Take multiple steps per interrupt (for high speed moves)
    MSerial.checkRx();                       // Check for serial chars.

    STEP_AXIS(X, x)
    STEP_AXIS(Y, y)
    STEP_AXIS(Z, z)

    c_e += s_e;
    if (c_e > 0) {
      STEP_WRITE(E0_STEP_PIN, !INVERT_E_STEP_PIN);
      c_e -= n_total;
      moved_e += dir_e;
      STEP_WRITE(E0_STEP_PIN, INVERT_E_STEP_PIN);
    }

    done++;
    if (done >= n_total) break;
  }
  step_events_completed = done;
  counter_x = c_x;
  counter_y = c_y;
  counter_z = c_z;
  counter_e = c_e;
  count_position[X_AXIS] += moved_x;
  count_position[Y_AXIS] += moved_y;
  count_position[Z_AXIS] += moved_z;
  count_position[E_AXIS] += moved_e;

  // Calculate the new timer value
  unsigned short timer;
  unsigned short step_rate;
  if (step_events_completed <= (uint16_t)current_block->accelerate_until) {
    MultiU24X24toH16(acc_step_rate, acceleration_time, current_block->acceleration_rate);
    acc_step_rate += current_block->initial_rate;

    // upper limit
    if (acc_step_rate > current_block->nominal_rate)
      acc_step_rate = current_block->nominal_rate;

    // step_rate to timer interval
    timer = calc_timer(acc_step_rate);
    OCR1A = timer;
    acceleration_time += timer;
  } else if (step_events_completed > (uint16_t)current_block->decelerate_after) {
    MultiU24X24toH16(step_rate, deceleration_time, current_block->acceleration_rate);

    if (step_rate > acc_step_rate) {  // Check step_rate stays positive
      step_rate = current_block->final_rate;
    } else {
      step_rate = acc_step_rate - step_rate;  // Decelerate from acceleration end point.
    }

    // lower limit
    if (step_rate < current_block->final_rate)
      step_rate = current_block->final_rate;

    // step_rate to timer interval
    timer = calc_timer(step_rate);
    OCR1A = timer;
    deceleration_time += timer;
  } else {
    OCR1A = OCR1A_nominal;
    // ensure we're running at the correct step rate, even if we just came off an acceleration
    step_loops = step_loops_nominal;
  }

  // If the current block is finished, reset the pointer
  if (step_events_completed >= events_total) {
    current_block = NULL;
    plan_discard_current_block();
  }
}

void st_init()
{
  // Direction pins
  SET_OUTPUT(X_DIR_PIN);
  SET_OUTPUT(Y_DIR_PIN);
  SET_OUTPUT(Z_DIR_PIN);
  SET_OUTPUT(E0_DIR_PIN);

  // Enable pins - steppers default to disabled.
  SET_OUTPUT(X_ENABLE_PIN);
  if (!X_ENABLE_ON) WRITE(X_ENABLE_PIN, HIGH);
  SET_OUTPUT(Y_ENABLE_PIN);
  if (!Y_ENABLE_ON) WRITE(Y_ENABLE_PIN, HIGH);
  SET_OUTPUT(Z_ENABLE_PIN);
  if (!Z_ENABLE_ON) WRITE(Z_ENABLE_PIN, HIGH);
  SET_OUTPUT(E0_ENABLE_PIN);
  if (!E_ENABLE_ON) WRITE(E0_ENABLE_PIN, HIGH);

  // Endstops and pullups
  SET_INPUT(X_MAX_PIN);
  WRITE(X_MAX_PIN, HIGH);
  SET_INPUT(Y_MAX_PIN);
  WRITE(Y_MAX_PIN, HIGH);
  SET_INPUT(Z_MAX_PIN);
  WRITE(Z_MAX_PIN, HIGH);

  // Step pins
  SET_OUTPUT(X_STEP_PIN);
  WRITE(X_STEP_PIN, INVERT_X_STEP_PIN);
  disable_x();
  SET_OUTPUT(Y_STEP_PIN);
  WRITE(Y_STEP_PIN, INVERT_Y_STEP_PIN);
  disable_y();
  SET_OUTPUT(Z_STEP_PIN);
  WRITE(Z_STEP_PIN, INVERT_Z_STEP_PIN);
  disable_z();
  SET_OUTPUT(E0_STEP_PIN);
  WRITE(E0_STEP_PIN, INVERT_E_STEP_PIN);
  disable_e0();

  // waveform generation = 0100 = CTC
  TCCR1B &= ~(1 << WGM13);
  TCCR1B |= (1 << WGM12);
  TCCR1A &= ~(1 << WGM11);
  TCCR1A &= ~(1 << WGM10);

  // output mode = 00 (disconnected)
  TCCR1A &= ~(3 << COM1A0);
  TCCR1A &= ~(3 << COM1B0);

  // Set the timer pre-scaler
  // Generally we use a divider of 8, resulting in a 2MHz timer
  // frequency on a 16MHz MCU. If you are going to change this, be
  // sure to regenerate speed_lookuptable.h with create_speed_lookuptable.py
  TCCR1B = (TCCR1B & ~(0x07 << CS10)) | (2 << CS10);

  OCR1A = 0x4000;
  TCNT1 = 0;
  ENABLE_STEPPER_DRIVER_INTERRUPT();

  enable_endstops(true);  // Start with endstops active. After homing they can be disabled
  sei();
}

// Block until all buffered steps are executed
void st_synchronize()
{
  while (blocks_queued()) {
    manage_heater();
    manage_inactivity();
  }
}

void st_set_position(const long &x, const long &y, const long &z, const long &e)
{
  CRITICAL_SECTION_START;
  count_position[X_AXIS] = x;
  count_position[Y_AXIS] = y;
  count_position[Z_AXIS] = z;
  count_position[E_AXIS] = e;
  CRITICAL_SECTION_END;
}

void st_set_e_position(const long &e)
{
  CRITICAL_SECTION_START;
  count_position[E_AXIS] = e;
  CRITICAL_SECTION_END;
}

long st_get_position(uint8_t axis)
{
  long count_pos;
  CRITICAL_SECTION_START;
  count_pos = count_position[axis];
  CRITICAL_SECTION_END;
  return count_pos;
}

void finishAndDisableSteppers()
{
  st_synchronize();
  disable_x();
  disable_y();
  disable_z();
  disable_e0();
}

void quickStop()
{
  DISABLE_STEPPER_DRIVER_INTERRUPT();
  while (blocks_queued())
    plan_discard_current_block();
  current_block = NULL;
  ENABLE_STEPPER_DRIVER_INTERRUPT();
}
