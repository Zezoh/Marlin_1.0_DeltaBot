// A block has at most MAX_BLOCK_STEP_EVENTS step events (the stepper counts them with 16 bit): a longer move is split,
// without losing or adding a step, and the halves run together as one move.
#include <vector>
#include "Marlin.h"
#include "planner.h"
int extrudemultiply = 100;
float volumetric_multiplier[1] = {1};
int fanSpeed = 0;
uint8_t active_extruder = 0;
void manage_inactivity(bool) {}
void manage_heater() {}
float degHotend(uint8_t) { return 200; }
float degTargetHotend(uint8_t) { return 200; }
void setTargetHotend0(float) {}
void st_wake_up() {}
void st_set_position(const long &, const long &, const long &, const long &) {}
void st_set_e_position(const long &) {}

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static void setup()
{
  for (int i = 0; i < 4; i++) { axis_steps_per_unit[i] = (i == 3) ? 98 : 80; max_feedrate[i] = 180; max_acceleration_units_per_sq_second[i] = 8000; }
  acceleration = 2500; retract_acceleration = 2500; max_xy_jerk = 20; max_z_jerk = 20; max_e_jerk = 5;
  reset_acceleration_rates();
  plan_init();
  plan_set_position(0, 0, 0, 0);
}

int main()
{
  // 1. the homing move: 675 mm on each tower = 54000 step events
  setup();
  plan_buffer_line(675, 675, 675, 0, 40, 0, 0);
  long sx = 0, blocks = 0, biggest = 0;
  for (int i = block_buffer_tail; i != block_buffer_head; i = (i + 1) & (BLOCK_BUFFER_SIZE - 1)) {
    sx += block_buffer[i].steps_x; blocks++;
    if ((long)block_buffer[i].step_event_count > biggest) biggest = block_buffer[i].step_event_count;
  }
  printf("675 mm homing move: %ld blocks, biggest %ld step events, X steps in all blocks %ld (expected %ld)\n", blocks, biggest, sx, lround(675 * 80.0));
  CHECK(biggest <= MAX_BLOCK_STEP_EVENTS, "no block over %d step events (%ld)", MAX_BLOCK_STEP_EVENTS, biggest);
  CHECK(sx == lround(675 * 80.0), "no step is lost or added (%ld)", sx);
  CHECK(blocks >= 2, "the move is split");
  block_t *second = &block_buffer[(block_buffer_tail + 1) & (BLOCK_BUFFER_SIZE - 1)];
  CHECK(second->entry_speed > 0.9f * second->nominal_speed, "the second half is joined to the first (entry %.1f of %.1f mm/s)", second->entry_speed, second->nominal_speed);

  // 2. a long extruder move: 340 mm at 98 steps/mm = 33320 step events
  setup();
  plan_buffer_line(0, 0, 0, 340, 20, 0, 0);
  long se = 0; biggest = 0; blocks = 0;
  for (int i = block_buffer_tail; i != block_buffer_head; i = (i + 1) & (BLOCK_BUFFER_SIZE - 1)) {
    se += block_buffer[i].steps_e; blocks++;
    if ((long)block_buffer[i].step_event_count > biggest) biggest = block_buffer[i].step_event_count;
  }
  printf("340 mm extruder move: %ld blocks, biggest %ld, E steps %ld (expected %ld)\n", blocks, biggest, se, lround(340 * 98.0));
  CHECK(biggest <= MAX_BLOCK_STEP_EVENTS && se == lround(340 * 98.0), "extruder move split exactly");

  // 3. a normal move is not split
  setup();
  plan_buffer_line(10, 10, 10, 0, 40, 0, 0);
  CHECK(((block_buffer_head - block_buffer_tail + BLOCK_BUFFER_SIZE) & (BLOCK_BUFFER_SIZE - 1)) == 1, "a short move stays one block");

  printf(fails ? "planner split: %d FAILED\n" : "planner split: all ok\n", fails);
  return fails != 0;
}
