#include "charger.h"
#include "config.h"
#include "hal.h"

#define ADDR 0x6B
#define VREG_CODE (CHARGE_MV / 10)
#define REG0A 0xA3                              /* CELL = 3S, recharge 200 mV below target after 1 s */
#define REG10 (0x80 | 0x10 | 0x04)              /* input OVP 18 V, watchdog 20 s */

static bool w8(uint8_t r, uint8_t v) { return i2c_write(ADDR, r, &v, 1); }
static bool w16(uint8_t r, uint16_t v) { uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v }; return i2c_write(ADDR, r, b, 2); }
static bool r8(uint8_t r, uint8_t *v) { return i2c_read(ADDR, r, v, 1); }
static bool r16(uint8_t r, uint16_t *v) { uint8_t b[2]; if (!i2c_read(ADDR, r, b, 2)) return false; *v = (uint16_t)(b[0] << 8 | b[1]); return true; }

static bool verify(void)
{
    uint8_t c; uint16_t v;
    return r8(0x0A, &c) && (c >> 6) == 2 && r16(0x01, &v) && (v & 0x7FF) == VREG_CODE;
}

bool charger_configure(void)
{
    uint8_t id;
    io_charge_enable(false);
    if (!r8(0x48, &id) || ((id >> 3) & 7) != 3) return false;
    return w8(0x0F, 0x82) &&                    /* charging off, termination on */
           w8(0x11, 0x00) &&                    /* no D+/D- detection: USB PD decides the input */
           w8(0x0A, REG0A) &&                   /* cell count first: it reloads the voltage limit */
           w16(0x01, VREG_CODE) &&
           w8(0x00, (6000 - 2500) / 250) &&     /* minimum system voltage 6 V */
           w16(0x03, CHARGE_MA / 10) &&
           w8(0x08, 0x03) &&                    /* precharge range not used: firmware lowers the current itself */
           w8(0x09, 0x20 | CHARGE_TERM_MA / 40) && /* a watchdog timeout also stops charging */
           w8(0x10, REG10 | 0x08) &&
           w8(0x14, 0x1E) &&                    /* ILIM_HIZ pin limit active (< 500 mA) until a contract */
           w8(0x16, 0x80) &&                    /* throttle at 100 degC die */
           w8(0x2E, 0x80) &&                    /* ADC on, continuous, 15 bit */
           verify();
}

bool charger_input(uint16_t mv, uint16_t ma)
{
    if (ma > 3300) ma = 3300;
    if (ma < 100) ma = 100;
    bool ok = w16(0x06, ma / 10) && w8(0x05, (uint8_t)(mv * 9u / 1000u));   /* back off at 90 % of nominal */
    return ok && w8(0x14, ma > 500 ? 0x1C : 0x1E);
}

bool charger_set(bool on, uint16_t ma)
{
    if (!on) { io_charge_enable(false); return w8(0x0F, 0x82); }
    if (!verify() || !w16(0x03, ma / 10) || !w8(0x0F, 0xA2)) { io_charge_enable(false); return false; }
    io_charge_enable(true);
    return true;
}

bool charger_read(chg_data_t *d)
{
    uint8_t s[4]; uint16_t v[7];
    if (!w8(0x10, REG10 | 0x08) || !verify()) return false;
    if (!i2c_read(ADDR, 0x1B, s, 4)) return false;
    d->phase = s[1] >> 5;
    bool timer = (s[3] & 0x0E) != 0;
    if (!i2c_read(ADDR, 0x20, s, 2)) return false;
    d->fault0 = s[0]; d->fault1 = s[1];
    d->fault = timer || (s[0] & 0x7F) || (s[1] & 0xC4);
    uint8_t b[14];
    if (!i2c_read(ADDR, 0x31, b, 14)) return false;
    for (int i = 0; i < 7; i++) v[i] = (uint16_t)(b[2 * i] << 8 | b[2 * i + 1]);
    d->ibus_ma = (int16_t)v[0]; d->ibat_ma = (int16_t)v[1]; d->vbus_mv = v[2];
    d->vbat_mv = v[5]; d->vsys_mv = v[6];
    return true;
}
