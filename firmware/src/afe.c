#include "afe.h"
#include "hal.h"

#define ADDR 0x08
enum { SC_EXIT_DEEPSLEEP = 0x000E, SC_SHUTDOWN = 0x0010, SC_FET_ENABLE = 0x0022, SC_CB_ACTIVE = 0x0083,
       SC_SET_CFGUPDATE = 0x0090, SC_EXIT_CFGUPDATE = 0x0092 };
#define ST_CFGUPDATE (1u << 5)

/* data memory: address, size, value (TRM SLUUCI8 chapter 12) */
static const struct { uint16_t addr; uint8_t size; uint16_t val; } cfg[] = {
    { 0x9014, 1, 0x18 },    /* Power Config: no SLEEP, shut down on die overtemperature, balance at half scan rate */
    { 0x9015, 1, 0x0E },    /* REGOUT on, 3.3 V: this is the controller's own supply */
    { 0x9019, 2, 0x0100 },  /* TS pin is only a wake input, no thermistor */
    { 0x901B, 1, CELLS },   /* three cells: VC5-VC4A, VC2-VC1, VC1-VC0 */
    { 0x901E, 1, 0x58 },    /* host may force FETs off, never on; series FETs; FET_EN starts 0 */
    { 0x9024, 1, 0xFC },    /* COV CUV SCD OCD1 OCD2 OCC */
    { 0x9025, 1, 0x03 },    /* internal overtemperature, host watchdog */
    { 0x9026, 1, 0xFF },    /* faults that open the discharge FET */
    { 0x9027, 1, 0xEF },    /* faults that open the charge FET */
    { 0x902B, 1, 20 },      /* look for a broken cell connection every 20 full scans */
    { 0x902D, 1, 4 },       /* host watchdog: 5 s without I2C opens both FETs */
    { 0x902E, 2, CELL_UV_CUTOFF_MV }, { 0x9030, 1, AFE_UV_DELAY_SCANS }, { 0x9031, 1, 3 },  /* recover +200 mV */
    { 0x9032, 2, CELL_OV_CUTOFF_MV }, { 0x9034, 1, AFE_OV_DELAY_SCANS }, { 0x9035, 1, 2 },  /* recover -100 mV */
    { 0x9036, 1, 8 },   { 0x9037, 1, 128 },     /* charge     15 mV = 1.5 A, 177 ms */
    { 0x9038, 1, 13 },  { 0x9039, 1, 150 },     /* discharge1 26 mV = 2.6 A, ~280 ms */
    { 0x903A, 1, 20 },  { 0x903B, 1, 64 },      /* discharge2 40 mV = 4 A, 20 ms */
    { 0x903C, 1, 4 },   { 0x903D, 1, 5 },       /* short      80 mV = 8 A, ~240 us */
    { 0x903F, 1, 5 },                           /* current faults retry after 5 s */
};

static bool sub(uint16_t c)
{
    uint8_t b[2] = { (uint8_t)c, (uint8_t)(c >> 8) };
    return i2c_write(ADDR, 0x3E, b, 2);
}

static bool sub_write(uint16_t c, uint16_t val, int size)
{
    uint8_t b[4] = { (uint8_t)c, (uint8_t)(c >> 8), (uint8_t)val, (uint8_t)(val >> 8) };
    uint8_t sum = 0;
    for (int i = 0; i < 2 + size; i++) sum = (uint8_t)(sum + b[i]);
    uint8_t t[2] = { (uint8_t)~sum, (uint8_t)(size + 4) };
    if (!i2c_write(ADDR, 0x3E, b, 2 + size) || !i2c_write(ADDR, 0x60, t, 2)) return false;
    delay_us(1000);
    return true;
}

static bool sub_read(uint16_t c, uint16_t *val, int size)
{
    uint8_t b[2] = { 0, 0 };
    if (!sub(c)) return false;
    delay_us(1000);
    if (!i2c_read(ADDR, 0x40, b, size)) return false;
    *val = (uint16_t)(b[0] | (size > 1 ? b[1] << 8 : 0));
    return true;
}

static bool status(uint16_t *s)
{
    uint8_t b[2];
    if (!i2c_read(ADDR, 0x12, b, 2)) return false;
    *s = (uint16_t)(b[0] | b[1] << 8);
    return true;
}

static bool wait_status(uint16_t mask, uint16_t want)
{
    uint16_t s;
    for (int i = 0; i < 50; i++) {
        if (status(&s) && (s & mask) == want) return true;
        delay_us(1000);
    }
    return false;
}

bool afe_configure(void)
{
    sub(SC_EXIT_DEEPSLEEP);
    afe_block(true);
    if (!sub(SC_SET_CFGUPDATE) || !wait_status(ST_CFGUPDATE, ST_CFGUPDATE)) return false;
    bool ok = true;
    for (unsigned i = 0; ok && i < sizeof cfg / sizeof cfg[0]; i++) {
        uint16_t v = 0;
        ok = sub_write(cfg[i].addr, cfg[i].val, cfg[i].size) &&
             sub_read(cfg[i].addr, &v, cfg[i].size) && v == cfg[i].val;
        wdt_kick();
    }
    /* On a failure stay in CONFIG_UPDATE: the FETs are off there. The caller tries again. */
    if (!ok) return false;
    return sub(SC_EXIT_CFGUPDATE) && wait_status(ST_CFGUPDATE | AFE_ST_POR, 0);
}

bool afe_enable_fets(void)
{
    uint16_t s;
    if (!status(&s)) return false;
    if (!(s & AFE_ST_FET_EN) && !sub(SC_FET_ENABLE)) return false;      /* the command toggles */
    return afe_block(false) && wait_status(AFE_ST_FET_EN, AFE_ST_FET_EN);
}

bool afe_block(bool off) { uint8_t v = off ? 0x0C : 0; return i2c_write(ADDR, 0x68, &v, 1); }

bool afe_read(afe_data_t *d)
{
    uint8_t b[6], s[4];
    if (!i2c_read(ADDR, 0x14, b, 6)) return false;
    for (int i = 0; i < CELLS; i++) d->cell_mv[i] = (int16_t)(b[2 * i] | b[2 * i + 1] << 8);
    if (!i2c_read(ADDR, 0x02, s, 4)) return false;
    d->safety_a = s[1]; d->safety_b = s[3];
    if (!i2c_read(ADDR, 0x28, b, 2)) return false;
    d->die_c = (int16_t)(b[0] | b[1] << 8);
    if (!i2c_read(ADDR, 0x3A, b, 2)) return false;
    /* factory gain gives mA for a 1 mOhm shunt */
    d->pack_ma = (int32_t)(int16_t)(b[0] | b[1] << 8) * 1000 / SHUNT_UOHM;
    return status(&d->status);
}

bool afe_balance(uint8_t mask) { return sub_write(SC_CB_ACTIVE, (uint16_t)(mask << 1), 1); }

void afe_shutdown(void)
{
    for (int i = 0; i < 3; i++) { sub(SC_SHUTDOWN); delay_us(2000); }   /* third one skips the 10 s wait */
}
