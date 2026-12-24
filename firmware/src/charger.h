/* BQ25798 buck-boost charger with power path. */
#ifndef CHARGER_H
#define CHARGER_H
#include <stdint.h>
#include <stdbool.h>
typedef struct {
    int16_t  ibus_ma, ibat_ma;
    uint16_t vbus_mv, vbat_mv, vsys_mv;
    uint8_t  phase;                 /* 0 off 1 trickle 2 pre 3 constant current 4 constant voltage 7 done */
    bool     fault;
    uint8_t  fault0, fault1;
} chg_data_t;
bool charger_configure(void);                               /* three cells, 12.06 V, charging off */
bool charger_input(uint16_t mv, uint16_t ma);               /* what the USB source allows */
bool charger_set(bool on, uint16_t ma);
bool charger_read(chg_data_t *d);                           /* also feeds the charger's watchdog */
#endif
