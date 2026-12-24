/* Runs the real main(), afe.c, charger.c, pd.c and bms_logic.c against a model of the board: BQ76905 and
 * BQ25798 register models, three cells, a USB PD charger. The models follow my reading of the datasheets. */
#include "check.h"
#include <setjmp.h>
#include <string.h>
#include <math.h>
#include "hal.h"
#include "config.h"
#include "ucpd.h"
#include "pd.h"
int fw_main(void);

static jmp_buf stop; static double now_us, end_us; static bool was_reset, afe_off;
static bool io_o, io_pre, io_ce, io_sns; static char last_line[400];
/* cells */
static double soc[3], cap_mas; static double load_ma, temp_c[3]; static double ichg, iout, sys_v;
static double vmin_seen, vmax_seen, max_ichg;
static bool ntc_open, charger_runaway, afe_dead, load_ignores_switch;
/* usb */
static double vbus; static int plug; static bool src_pd; static uint8_t q[8][30]; static int ql[8], qn; static int src_id; static double next_caps, rdy_at; static int want_mv;
static double cell_v(int i) { return 1700 + 2400 * soc[i] + (ichg - iout) * 0.03; }

/* --- BQ76905 --- */
static uint8_t mem[0x100], areg[0x70]; static bool cfgu, por, fet_en, fchg, fdsg, cuv, cov; static double uv_t, ov_t, last_i2c; static uint8_t bal;
static uint16_t m16(int a) { return (uint16_t)(mem[a] | mem[a + 1] << 8); }
static void afe_reset(void) { memset(mem, 0, sizeof mem); memset(areg, 0, sizeof areg); cfgu = false; por = true; fet_en = fchg = fdsg = cuv = cov = false; bal = 0; mem[0x15] = 0x0E; }
static void afe_write(uint8_t r, const uint8_t *d, int n)
{
    last_i2c = now_us; memcpy(areg + r, d, (size_t)n);
    if (r == 0x3E && n == 2) {
        int c = d[0] | d[1] << 8;
        if (c == 0x90) { cfgu = true; } if (c == 0x92) { cfgu = false; por = false; }
        if (c == 0x22) fet_en = !fet_en;
        if (c == 0x10) afe_off = true;
        if (c >= 0x9000) { areg[0x40] = mem[c & 255]; areg[0x41] = mem[(c & 255) + 1]; }
    }
    if (r == 0x60) {
        int c = areg[0x3E] | areg[0x3F] << 8, sz = areg[0x61] - 4; uint8_t s = 0;
        for (int i = 0; i < sz + 2; i++) s = (uint8_t)(s + areg[0x3E + i]);
        CHECK((uint8_t)~s == areg[0x60] && sz >= 1 && sz <= 2);
        if (c >= 0x9000) { CHECK(cfgu); for (int i = 0; i < sz; i++) mem[(c & 255) + i] = areg[0x40 + i]; }
        else if (c == 0x83) bal = areg[0x40];
        else CHECK(!"unknown subcommand write");
    }
}
static void afe_read_(uint8_t r, uint8_t *d, int n)
{
    last_i2c = now_us; int v;
    for (int i = 0; i < 3; i++) { v = (int)cell_v(i); areg[0x14 + 2 * i] = (uint8_t)v; areg[0x15 + 2 * i] = (uint8_t)(v >> 8); }
    v = (int)((ichg - iout) * 10); areg[0x3A] = (uint8_t)v; areg[0x3B] = (uint8_t)(v >> 8);     /* 10 mR shunt */
    v = 0; if (cfgu) v |= 1 << 5; if (por) v |= 1 << 7; if (fet_en) v |= 1 << 8; if (fchg) v |= 8; if (fdsg) v |= 4;
    areg[0x12] = (uint8_t)v; areg[0x13] = (uint8_t)(v >> 8); areg[0x03] = (uint8_t)(cuv << 6 | cov << 7); areg[0x05] = 0; areg[0x28] = 25;
    memcpy(d, areg + r, (size_t)n);
}
/* --- BQ25798 --- */
static uint8_t c[0x50];
static void chg_reset(void) { memset(c, 0, sizeof c); c[0x48] = 0x19; c[0x0A] = 0x63; c[1] = 0x03; c[2] = 0x48; c[0x0F] = 0xA2; }
static void chg_write(uint8_t r, const uint8_t *d, int n)
{
    memcpy(c + r, d, (size_t)n); if (r == 0x0F) c[0x0F] = d[0];
    if (r == 0x0A) { int v = (d[0] >> 6) == 2 ? 1260 : 840; c[1] = (uint8_t)(v >> 8); c[2] = (uint8_t)v; }
}
static int c16(int r) { return c[r] << 8 | c[r + 1]; }
static void chg_read(uint8_t r, uint8_t *d, int n)
{
    int on = ichg > 1, ib = vbus > 4000 ? (int)((ichg * (cell_v(0) + cell_v(1) + cell_v(2)) / 0.9 + iout * 0) / vbus) : 0;
    c[0x1C] = (uint8_t)(on ? 3 << 5 : 0); c[0x31] = (uint8_t)(ib >> 8); c[0x32] = (uint8_t)ib; memcpy(d, c + r, (size_t)n);
}
bool i2c_write(uint8_t a, uint8_t r, const uint8_t *d, int n)
{ now_us += 25 * (n + 2); if (a == 8) { if (afe_dead || afe_off) return false; afe_write(r, d, n); return true; } if (a == 0x6B) { chg_write(r, d, n); return true; } return false; }
bool i2c_read(uint8_t a, uint8_t r, uint8_t *d, int n)
{ now_us += 25 * (n + 3); if (a == 8) { if (afe_dead || afe_off) return false; afe_read_(r, d, n); return true; } if (a == 0x6B) { chg_read(r, d, n); return true; } return false; }

/* --- physics, called whenever time moves --- */
static double t_phys;
static void phys(void)
{
    double dt = (now_us - t_phys) / 1000; if (dt < 0.5) return; t_phys = now_us;      /* ms */
    double pack = cell_v(0) + cell_v(1) + cell_v(2), lo = 9e9, hi = 0;
    for (int i = 0; i < 3; i++) { double v = cell_v(i); if (v < lo) lo = v; if (v > hi) hi = v; }
    /* protection from the limits the firmware loaded */
    if (!por && !cfgu) {
        uv_t = lo < m16(0x2E) ? uv_t + dt : 0; ov_t = hi > m16(0x32) ? ov_t + dt : 0;
        if (uv_t > mem[0x30] * 12) cuv = true;
        if (cuv && lo > m16(0x2E) + 200) cuv = false;
        if (ov_t > mem[0x34] * 12) cov = true;
        if (cov && hi < m16(0x32) - 100) cov = false;
    }
    bool hostoff = now_us - last_i2c > 5e6, en = fet_en && !cfgu && !por && !afe_off && !hostoff;
    fdsg = en && !cuv && !(areg[0x68] & 4); fchg = en && !cov && !(areg[0x68] & 8);
    /* usb */
    bool usb = vbus > 4000;
    if ((io_pre || fdsg) && !afe_off) sys_v += (pack - sys_v) * fmin(1, dt / (fdsg ? 1 : 10)); else if (!usb) sys_v *= exp(-dt / 50);
    if (usb && sys_v < 6000) sys_v = 6000;
    bool chon = usb && fchg && (charger_runaway || ((c[0x0F] & 0x20) && io_ce));
    double lim = fmin(c16(3) * 10, usb ? c16(6) * 10 * vbus * 0.9 / pack : 0);
    ichg = chon ? (charger_runaway ? 1000 : fmax(0, fmin(lim, (c16(1) * 10 - pack) * 2 + ichg))) : 0;
    if (chon && !charger_runaway) CHECK((c[0x0A] >> 6) == 2 && c16(1) * 10 <= 12150);
    iout = (io_o || load_ignores_switch) && !usb && fdsg ? load_ma : 0;
    for (int i = 0; i < 3; i++) { soc[i] += (ichg - iout - ((bal >> (i + 1)) & 1 ? 18 : 0)) * dt / 1000 / cap_mas;
        double v = cell_v(i); if (v < vmin_seen) vmin_seen = v; if (v > vmax_seen) vmax_seen = v; }
    if (ichg > max_ichg) max_ichg = ichg;
}
static void tick(double us) { while (us > 0) { double d = us > 500 ? 500 : us; now_us += d; us -= d; phys(); } if (now_us > end_us) longjmp(stop, 1); }

/* --- hal --- */
void hal_init(void) {} void wdt_kick(void) {}
uint32_t millis(void) { tick(300); return (uint32_t)(now_us / 1000); }
uint32_t micros(void) { return (uint32_t)now_us; }
void delay_us(uint32_t us) { tick(us); }
void adc_scan(uint16_t v[AD_N])
{
    tick(250);
    for (int i = 0; i < 3; i++) { double r = 1e4 * exp(3380 * (1 / (temp_c[i] + 273.15) - 1 / 298.15)); v[i] = (uint16_t)(io_sns ? 4095 * r / (r + 1e4) : 0); }
    if (ntc_open) v[1] = 4095;
    v[AD_IOUT] = (uint16_t)(io_o ? load_ma * 4095 / 3300 : 0); v[AD_VBUS] = (uint16_t)(vbus * 15 / 115 * 4095 / 3300); v[AD_VREF] = 1500;
}
uint32_t adc_mv(uint16_t code, uint16_t vref) { (void)vref; return code * 3300u / 4095u; }
void uart_puts(const char *s) { snprintf(last_line, sizeof last_line, "%s", s); if (getenv("V")) printf("%8.1f %s", now_us / 1e6, s); }
void io_out(bool on) { if (on && !io_o) CHECK(vbus > 4000 || sys_v > 5000); io_o = on; } void io_precharge(bool on) { io_pre = on; }
void io_charge_enable(bool on) { io_ce = on; } void io_sense_power(bool on) { io_sns = on; }
void io_led_fault(bool on) { (void)on; } void io_led_charge(bool on) { (void)on; } void io_tcpp_vcc(bool on) { (void)on; } void io_tcpp_db(bool on) { (void)on; }
bool io_tcpp_fault(void) { return false; } bool io_afe_alert(void) { return false; }
void NVIC_SystemReset(void) { was_reset = true; longjmp(stop, 1); }

/* --- USB PD source offering 5/9/12/15/20 V --- */
static bool rx_on;
static void src(int ty, const uint32_t *o, int n)
{ uint16_t h = (uint16_t)(ty | 1 << 6 | 1 << 8 | (src_id++ & 7) << 9 | n << 12); if (qn > 7) return; q[qn][0] = (uint8_t)h; q[qn][1] = (uint8_t)(h >> 8);
  for (int i = 0; i < 4 * n; i++) q[qn][2 + i] = (uint8_t)(o[i / 4] >> 8 * (i % 4));
  ql[qn++] = 2 + 4 * n; }
void ucpd_init(void) {} void ucpd_start(int cc) { CHECK(cc == 2); rx_on = true; qn = 0; next_caps = now_us + 5e4; src_id = 0; } void ucpd_stop(void) { rx_on = false; }
int ucpd_cc(uint8_t *l) { *l = plug ? 3 : 0; return plug ? 2 : 0; }
bool ucpd_hard_reset_seen(void) { return false; }
int ucpd_get(uint8_t *b)
{
    if (!plug || !src_pd || !rx_on) return 0;
    static const uint32_t caps[] = { 100 << 10 | 300, 180 << 10 | 300, 240 << 10 | 250, 300 << 10 | 300, 400 << 10 | 225 };
    if (next_caps && now_us > next_caps) { src(1, caps, 5); next_caps = now_us + 15e4; }
    if (rdy_at && now_us > rdy_at) { vbus = want_mv; rdy_at = 0; src(6, 0, 0); }
    if (!qn) return 0;
    int n = ql[0]; memcpy(b, q[0], 30); memmove(q, q + 1, sizeof q - 30); memmove(ql, ql + 1, sizeof ql - sizeof ql[0]); qn--; return n;
}
bool pd_phy_send(const uint8_t *m, int l)
{
    if (!plug || !src_pd) return false;
    if ((m[0] & 31) == 2 && l == 6) { static const int mv[] = { 0, 5000, 9000, 12000, 15000, 20000 }; int pos = m[5] >> 4; next_caps = 0; want_mv = mv[pos]; src(3, 0, 0); rdy_at = now_us + 1e5;
        CHECK(c16(6) * 10 <= 3000); }
    return true;
}
void pd_phy_hard_reset(void) {}

/* --- scenarios: main() keeps statics, so each scenario runs in its own process --- */
static void setup(double s0, double s1, double s2)
{ afe_reset(); chg_reset(); soc[0] = s0; soc[1] = s1; soc[2] = s2; cap_mas = 60000; for (int i = 0; i < 3; i++) temp_c[i] = 25; vmin_seen = 9e9; }
static bool started;
static void run(double sec);
static void run(double sec)
{   /* main() cannot be resumed after a longjmp: events are scheduled through `ev` instead */
    CHECK(!started); started = true; end_us = now_us + sec * 1e6; if (!setjmp(stop)) fw_main();
}
static void usb(bool pd) { plug = 1; src_pd = pd; vbus = 5000; }
int main(int argc, char **argv)
{
    int k = argc > 1 ? atoi(argv[1]) : 0; const char *name = "?";
    switch (k) {
    case 1: name = "discharge at 1 A down to the 1.9 V cutoff, then power off";
        setup(.40, .35, .45); load_ma = 1000; run(60);
        CHECK(vmin_seen > 1850 && vmin_seen < 1935); CHECK(afe_off); CHECK(!io_o); CHECK(!cuv); break;   /* firmware cuts before the backup */
    case 2: name = "12 V USB PD charge to full with an unbalanced pack";
        setup(.80, .77, .78); usb(true); run(40);
        CHECK(vbus == 12000); CHECK(max_ichg >= 650 && max_ichg <= 760); CHECK(vmax_seen < 4050); CHECK(vmax_seen > 3990); CHECK(!afe_off); CHECK(strstr(last_line, "\"pd_mV\":12000")); break;
    case 3: name = "charger stuck on: the monitor chip opens at 4.05 V";
        setup(.9, .9, .9); usb(true); charger_runaway = true; run(30); CHECK(vmax_seen >= 4050 && vmax_seen < 4090); CHECK(!fchg); break;
    case 4: name = "load that ignores its switch: the monitor chip opens at 1.9 V";
        setup(.2, .2, .2); load_ma = 1000; load_ignores_switch = true; run(20); CHECK(vmin_seen < 1900 && vmin_seen > 1860); CHECK(!fdsg); break;
    case 5: name = "charger without USB PD: 5 V charging";
        setup(.5, .5, .5); usb(false); run(15); CHECK(vbus == 5000 && ichg > 600); break;
    case 6: name = "broken thermistor: nothing flows";
        setup(.5, .5, .5); usb(true); ntc_open = true; run(10); CHECK(!io_o && !io_ce && !fchg && !fdsg && max_ichg == 0 && strstr(last_line, "null")); break;
    case 7: name = "battery monitor missing: nothing flows";
        setup(.5, .5, .5); usb(true); afe_dead = true; run(10); CHECK(!io_o && !io_ce && max_ichg == 0); break;
    case 8: name = "output overload is cut";
        setup(.5, .5, .5); load_ma = 1500; run(30); CHECK(!io_o && strstr(last_line, "\"out\":0")); break;
    case 9: name = "normal discharge, telemetry";
        setup(.6, .6, .6); load_ma = 1000; run(5); CHECK(io_o && fdsg && fchg); CHECK(strstr(last_line, "\"cell_mA\":[-1000,-1000,-1000]")); CHECK(strstr(last_line, "\"faults\":\"0000\"")); printf("   %s", last_line); break;
    case 10: name = "cold cells: no charging, output on";
        setup(.5, .5, .5); usb(true); temp_c[2] = -5; run(10); CHECK(max_ichg == 0 && io_o); break;
    case 11: name = "flat pack revived from USB at reduced current";
        setup(.08, .09, .08); usb(true); cap_mas = 600000; run(6); CHECK(!io_o && ichg > 50 && ichg <= 100); break;
    default: return 2;
    }
    printf("%2d %-62s cells %.0f..%.0f mV  charge max %.0f mA\n", k, name, vmin_seen, vmax_seen, max_ichg);
    DONE("  system");
}
