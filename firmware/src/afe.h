/* BQ76905 battery monitor and protector. */
#ifndef AFE_H
#define AFE_H
#include <stdint.h>
#include <stdbool.h>
#include "config.h"
typedef struct {
    int16_t  cell_mv[CELLS];
    int32_t  pack_ma;               /* + charging, - discharging */
    int16_t  die_c;
    uint16_t status;                /* Battery Status */
    uint8_t  safety_a, safety_b;
} afe_data_t;
#define AFE_ST_POR      (1u << 7)
#define AFE_ST_FET_EN   (1u << 8)
#define AFE_ST_CHG      (1u << 3)
#define AFE_ST_DSG      (1u << 2)

bool afe_configure(void);           /* writes and reads back every setting; FETs stay off */
bool afe_enable_fets(void);
bool afe_block(bool off);           /* force both pack FETs off, or release them */
bool afe_read(afe_data_t *d);
bool afe_balance(uint8_t mask);     /* bit0 = cell 1, repeat within 20 s */
void afe_shutdown(void);
#endif
