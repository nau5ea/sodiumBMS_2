/* Decisions of the BMS. No hardware access, so the same code runs in the host tests. */
#ifndef BMS_LOGIC_H
#define BMS_LOGIC_H
#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#define TEMP_INVALID INT16_MIN

enum {
    F_CELL_UV   = 1u << 0,  F_CELL_OV   = 1u << 1,  F_CELL_DEAD = 1u << 2,
    F_TEMP_SENS = 1u << 3,  F_TEMP_CHG  = 1u << 4,  F_TEMP_DSG  = 1u << 5,
    F_OUT_OC    = 1u << 6,  F_AFE_COMM  = 1u << 7,  F_CHG_COMM  = 1u << 8,
    F_AFE_PROT  = 1u << 9,  F_OUT_LOCK  = 1u << 10, F_CHG_FAULT = 1u << 11,
};

typedef struct {
    uint32_t now_ms;
    int16_t  cell_mv[CELLS];
    int16_t  temp_dc[CELLS];        /* 0.1 degC or TEMP_INVALID */
    int32_t  out_ma;
    bool     vbus;                  /* USB supply present and usable */
    bool     afe_ok, chg_ok;        /* fresh, verified data from each chip */
    uint8_t  afe_status_a;          /* BQ76905 Safety Status A */
    uint8_t  afe_status_b;
    bool     chg_fault;
} bms_in_t;

typedef struct {
    uint32_t faults;
    bool     out_on;
    bool     charge_on;
    uint16_t charge_ma;
    uint8_t  balance;               /* bit0 = cell 1 */
    bool     pack_block;            /* force both pack FETs open */
    bool     shutdown;              /* power the board down */
} bms_out_t;

typedef struct {
    bool     uv, ov_stop, t_chg, t_dsg, oc_wait, lock, vbus_last, uv_timing;
    uint8_t  trips;
    uint32_t oc_since, pk_since, oc_time, uv_since, good_since;
    bool     oc_on, pk_on;
} bms_state_t;

void    bms_init(bms_state_t *s);
void    bms_step(bms_state_t *s, const bms_in_t *in, bms_out_t *out);
/* Fast path, call every few ms. Returns true while the load may stay on. */
bool    bms_out_current_ok(bms_state_t *s, int32_t out_ma, uint32_t now_ms);
/* NTC (10k, B25/50 3380) under a 10k pull-up, ratiometric 12-bit reading. */
int16_t ntc_to_dc(uint16_t adc);
#endif
