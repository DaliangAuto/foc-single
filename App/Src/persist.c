/**
 ******************************************************************************
 * @file    persist.c
 * @brief   [L1/core] Calibration + config persistence in the last flash page
 *          (G473RC). Everything motor-specific the firmware learns lives in
 *          this blob - swap motors, re-learn, done.
 ******************************************************************************
 */
#include "persist.h"
#include "bsp_flash.h"
#include "foc_hall.h"
#include "foc_speed.h"
#include "app_drive.h"
#include "app_throttle.h"
#include "app_pot.h"
#include "motor.h"
#include "foc.h"
#include "protect.h"

#define CAL_MAGIC    0xF0C5CA11u
#define CAL_VERSION  7u
#define CAL_ADDR     0x0803F800u   /* last 2 KB page of 256 KB flash */

typedef struct __attribute__((packed, aligned(8)))
{
  uint32_t magic;
  uint16_t version;
  uint16_t board_side;   /* 0=left 1=right (was unused 'pole_pairs'; old
                          * blobs stored 0 here -> loads as LEFT). No version
                          * bump: same offset/size, calibration survives. */
  float    angle[8];     /* hall state -> electrical angle (rad) */
  uint16_t iz[3];        /* current zero offsets */
  uint16_t pad;
  /* --- v2 config --- */
  float    kp, ki;       /* current-loop gains */
  uint16_t iq_max_ma;    /* drive torque cap */
  uint16_t oc_trip;      /* OC trip counts */
  float    iq_cont;      /* continuous current limit [A] */
  /* --- v3 config --- */
  float    cl_offset;    /* closed-loop hall-angle offset [rad] (calib method) */
  /* --- v4 config (self-commissioned motor params) --- */
  float    r_ohm;        /* measured phase resistance [ohm] */
  float    l_h;          /* measured phase inductance [H]   */
  /* --- v5 config (speed loop + command mapping) --- */
  float    spd_kp;       /* speed-loop gains */
  float    spd_ki;
  uint32_t srcmap;       /* 0 = torque, 1 = speed command mapping */
  /* --- v6 config (input calibration ranges) --- */
  uint16_t thr_amin, thr_amax;   /* analog throttle raw range */
  uint16_t pot_min,  pot_max;    /* potentiometer raw range   */
  /* --- v7 config (RC PWM pulse-width throttle range) --- */
  uint16_t thr_pwmin, thr_pwmax; /* RC servo pulse-width endpoints [us] */
  uint32_t crc;          /* CRC32 over preceding 100 bytes */
} cal_blob_t;            /* 104 bytes = 13 double-words */

#define CAL_CRC_LEN  100u

static uint32_t crc32(const uint8_t *p, uint32_t n)
{
  uint32_t crc = 0xFFFFFFFFu;
  for (uint32_t i = 0; i < n; i++)
  {
    crc ^= p[i];
    for (int b = 0; b < 8; b++)
      crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
  }
  return ~crc;
}

uint8_t Persist_Load(void)
{
  const cal_blob_t *f = (const cal_blob_t *)CAL_ADDR;
  if (f->magic != CAL_MAGIC || f->version != CAL_VERSION) return 0;
  if (crc32((const uint8_t *)f, CAL_CRC_LEN) != f->crc) return 0;

  for (int s = 0; s < 8; s++) g_hall_angle[s] = f->angle[s];
  for (int i = 0; i < 3; i++) g_iz[i] = f->iz[i];
  g_kp = f->kp; g_ki = f->ki;
  g_iq_max_ma = f->iq_max_ma;
  g_oc_trip_cnt = f->oc_trip;
  g_iq_cont = f->iq_cont;
  g_cl_offset_rad = f->cl_offset;
  g_motor_r = f->r_ohm;
  g_motor_l = f->l_h;
  g_spd_kp = f->spd_kp;
  g_spd_ki = f->spd_ki;
  g_srcmap_speed = (uint8_t)(f->srcmap & 1u);
  g_board_side = (uint8_t)(f->board_side & 1u);
  Throttle_SetAnalogRange(f->thr_amin, f->thr_amax);
  Throttle_SetPwmRange(f->thr_pwmin, f->thr_pwmax);
  Pot_SetRange(f->pot_min, f->pot_max);
  Hall_BuildDirTable();          /* direction table follows the loaded map */
  Hall_SetCalibrated(1);
  return 1;
}

uint8_t Persist_Save(void)
{
  cal_blob_t blob = {0};
  blob.magic   = CAL_MAGIC;
  blob.version = CAL_VERSION;
  blob.board_side = g_board_side;
  for (int s = 0; s < 8; s++) blob.angle[s] = g_hall_angle[s];
  for (int i = 0; i < 3; i++) blob.iz[i] = g_iz[i];
  blob.kp = g_kp; blob.ki = g_ki;
  blob.iq_max_ma = g_iq_max_ma;
  blob.oc_trip = g_oc_trip_cnt;
  blob.iq_cont = g_iq_cont;
  blob.cl_offset = g_cl_offset_rad;
  blob.r_ohm = g_motor_r;
  blob.l_h   = g_motor_l;
  blob.spd_kp = g_spd_kp;
  blob.spd_ki = g_spd_ki;
  blob.srcmap = g_srcmap_speed;
  Throttle_GetAnalogRange(&blob.thr_amin, &blob.thr_amax);
  Throttle_GetPwmCal(NULL, &blob.thr_pwmin, &blob.thr_pwmax);
  Pot_GetRange(&blob.pot_min, &blob.pot_max);
  blob.crc = crc32((const uint8_t *)&blob, CAL_CRC_LEN);

  if (!BspFlash_EraseWrite(CAL_ADDR, (const uint64_t *)&blob, sizeof(blob) / 8u))
    return 0;
  return Persist_Load();   /* verify by re-loading */
}
