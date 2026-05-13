#include <math.h>
#include <stdbool.h>

#define G_MPS2 9.80665f

typedef struct {
  float last_pressure_pa;
  int hits;
} freefall_state_t;

typedef struct {
  float accel_g;
  float pressure_delta_pa;
  bool freefall;
} freefall_result_t;

freefall_result_t detect_freefall(freefall_state_t *state, float ax_mps2,
                                  float ay_mps2, float az_mps2,
                                  float pressure_pa) {
  const float FREEFALL_G_THRESHOLD = 0.35f;
  const float PRESSURE_CHANGE_THRESHOLD_PA = 2.0f;
  const int REQUIRED_HITS = 3;

  float accel_mag =
      sqrtf(ax_mps2 * ax_mps2 + ay_mps2 * ay_mps2 + az_mps2 * az_mps2);

  float accel_g = accel_mag / G_MPS2;
  float dp = pressure_pa - state->last_pressure_pa;

  bool low_accel = accel_g < FREEFALL_G_THRESHOLD;

  // Falling downward toward Earth usually means pressure INCREASES.
  bool pressure_indicates_descent = dp > PRESSURE_CHANGE_THRESHOLD_PA;

  bool possible = low_accel && pressure_indicates_descent;

  if (possible) {
    state->hits++;
  } else {
    state->hits = 0;
  }

  state->last_pressure_pa = pressure_pa;

  freefall_result_t result = {.accel_g = accel_g,
                              .pressure_delta_pa = dp,
                              .freefall = state->hits >= REQUIRED_HITS};

  return result;
}