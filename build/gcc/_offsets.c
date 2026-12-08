#include <stddef.h>
#include "DM4310.h"
const unsigned int dbg_offsets[] = {
  offsetof(DM4310_HandleTypeDef, hfdcan),
  offsetof(DM4310_HandleTypeDef, can_id),
  offsetof(DM4310_HandleTypeDef, mode),
  offsetof(DM4310_HandleTypeDef, pos_kp),
  offsetof(DM4310_HandleTypeDef, pos_kd),
  offsetof(DM4310_HandleTypeDef, probe_done),
  offsetof(DM4310_HandleTypeDef, feedback),
  offsetof(DM4310_HandleTypeDef, tx_cnt),
  offsetof(DM4310_HandleTypeDef, err_cnt),
  sizeof(DM4310_HandleTypeDef),
  offsetof(DM4310_Feedback_t, pos_rad),
  offsetof(DM4310_Feedback_t, vel_radps),
  offsetof(DM4310_Feedback_t, torque_nm),
  offsetof(DM4310_Feedback_t, status),
  offsetof(DM4310_Feedback_t, initialized),
  offsetof(DM4310_Feedback_t, rx_cnt),
  offsetof(DM4310_Feedback_t, last_rx_tick),
  sizeof(DM4310_Feedback_t),
};
