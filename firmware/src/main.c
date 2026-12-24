/* 3S sodium-ion BMS: main loop.
 *
 * Hard protection (1.900 V / 4.050 V per cell, short circuit, overcurrent) runs inside the BQ76905 and does
 * not depend on this program once afe_configure() has loaded the limits. If this program stops, the
 * BQ76905 opens both pack FETs after 5 s, the BQ25798 stops charging after 20 s and the
 * microcontroller's own watchdog restarts it after 2 s.
 */
#include "hal.h"
#include "afe.h"
#include "charger.h"
#include "bms_logic.h"
#include "ucpd.h"
#include "pd.h"

static bms_state_t bms;
static bms_in_t    in;
static bms_out_t   out;
static afe_data_t  afe;
static chg_data_t  chg;
static pd_t        pd;
static uint8_t     cc_level;
static uint32_t    vbus_mv;
static bool        load_on, pack_on, afe_up, chg_up;

/* ---------- USB ---------- */
static void usb_task(uint32_t now)
{
    static uint8_t  msg[32];
    static bool     attached;
    static uint32_t gone, seen;
    uint8_t lvl;
    int cc = ucpd_cc(&lvl);

    if (!attached) {
        if (cc && vbus_mv > 4000) {
            if (now - seen >= 100) {            /* tCCDebounce 100..200 ms */
                attached = true; gone = now;
                ucpd_start(cc); pd_attach(&pd, now);
            }
        } else seen = now;
        return;
    }
    if (cc) { gone = now; cc_level = lvl; }
    if (now - gone > 50) { attached = false; seen = now; ucpd_stop(); pd_detach(&pd); return; }
    if (pd.state == PD_CONTRACT && vbus_mv < 3600) pd_attach(&pd, now);

    if (ucpd_hard_reset_seen()) pd_hard_reset_rx(&pd, now);
    int n;
    while ((n = ucpd_get(msg)) > 0) pd_rx(&pd, msg, n, now);
    pd_poll(&pd, now);
}

/* Input limit that is allowed right now. */
static void usb_budget(uint16_t *mv, uint16_t *ma)
{
    *mv = 5000; *ma = 400;
    if (pd.state == PD_CONTRACT) {
        *mv = pd.mv; *ma = (uint16_t)(pd.ma * 95u / 100u);
    } else if (pd.state == PD_NO_PD) {
        *ma = cc_level == 3 ? 2850 : cc_level == 2 ? 1400 : 450;
    } else if (pd.state == PD_WAIT_ACCEPT || pd.state == PD_WAIT_READY) {
        *ma = 100;                              /* sink standby while the source changes voltage */
    }
}

/* ---------- telemetry ---------- */
static char line[320]; static int lp;
static void ps(const char *s) { while (*s && lp < (int)sizeof line - 1) line[lp++] = *s++; line[lp] = 0; }
static void pi(int32_t v)
{
    char b[12]; int i = 11; b[11] = 0;
    uint32_t u = v < 0 ? (uint32_t)-v : (uint32_t)v;
    do b[--i] = (char)('0' + u % 10); while (u /= 10);
    if (v < 0) b[--i] = '-';
    ps(b + i);
}
static void px(uint32_t v) { static const char h[] = "0123456789ABCDEF"; char b[2] = { 0, 0 };
    for (int s = 12; s >= 0; s -= 4) { b[0] = h[(v >> s) & 15]; ps(b); } }

static void telemetry(void)
{
    lp = 0;
    ps("{\"cell_mV\":[");  for (int i = 0; i < CELLS; i++) { if (i) ps(","); pi(in.cell_mv[i]); }
    /* The cells are in series: one measured pack current is the current of each cell. */
    ps("],\"cell_mA\":[");  for (int i = 0; i < CELLS; i++) { if (i) ps(","); pi(afe.pack_ma); }
    ps("],\"cell_dC\":[");  for (int i = 0; i < CELLS; i++) { if (i) ps(","); if (in.temp_dc[i] == TEMP_INVALID) ps("null"); else pi(in.temp_dc[i]); }
    ps("],\"in_mV\":");    pi((int32_t)vbus_mv);
    ps(",\"in_mA\":");     pi(chg.ibus_ma);
    ps(",\"out_mA\":");    pi(in.out_ma);
    ps(",\"pd_mV\":");     pi(pd.mv);
    ps(",\"pd_mA\":");     pi(pd.ma);
    ps(",\"chg_phase\":"); pi(chg.phase);
    ps(",\"chg\":");       pi(out.charge_on);
    ps(",\"out\":");       pi(load_on);
    ps(",\"bal\":");       pi(out.balance);
    ps(",\"faults\":\"");  px(out.faults);
    ps("\",\"afe\":\"");   px((uint32_t)afe.safety_a << 8 | afe.safety_b);
    ps("\"}\r\n");
    uart_puts(line);
}

/* ---------- pack ---------- */
static void load(bool on) { load_on = on; io_out(on); }

static void pack_connect(void)
{
    /* Fill the system capacitors through 100 R before the main FETs close. */
    io_precharge(true);
    delay_us(PRECHARGE_MS * 1000u);
    pack_on = afe_enable_fets();
    io_precharge(false);
}

static void bms_task(uint32_t now)
{
    static uint8_t afe_miss, chg_miss, bal_last;
    static uint32_t bal_time, afe_try, connect_try;
    static bool started;

    /* battery monitor */
    if (afe_up) {
        if (afe_read(&afe) && !(afe.status & AFE_ST_POR)) afe_miss = 0;
        else if (++afe_miss >= 3) { afe_up = false; pack_on = false; }
    }
    if (!afe_up && (!started || now - afe_try >= 500)) {
        started = true; afe_try = now;
        load(false); io_charge_enable(false);
        pack_on = false;
        if (afe_configure()) { delay_us(60000); if (afe_read(&afe)) { afe_up = true; afe_miss = 0; } }
    }

    /* charger: its settings are lost whenever it loses all power */
    if (chg_up) { if (charger_read(&chg)) chg_miss = 0; else if (++chg_miss >= 3) chg_up = false; }
    if (!chg_up) { chg.ibus_ma = chg.ibat_ma = 0; chg.phase = 0; if (charger_configure()) { chg_up = true; chg_miss = 0; } }

    in.now_ms = now;
    in.vbus = vbus_mv > 4000;
    in.afe_ok = afe_up && afe_miss == 0;
    if (afe_up && afe_miss && afe_miss < 3) in.afe_ok = true;   /* ride through a single lost transfer */
    in.chg_ok = chg_up;
    in.chg_fault = chg.fault;
    in.afe_status_a = afe.safety_a; in.afe_status_b = afe.safety_b;
    for (int i = 0; i < CELLS; i++) in.cell_mv[i] = afe.cell_mv[i];

    bms_step(&bms, &in, &out);

    if (out.shutdown) {
        load(false); charger_set(false, 0);
        uart_puts("{\"event\":\"flat pack, shutting down\"}\r\n");
        delay_us(50000);
        afe_shutdown();                         /* removes our own 3.3 V */
        delay_us(100000);
        NVIC_SystemReset();                     /* only reached if USB came back meanwhile */
    }

    if (!out.out_on) load(false);
    if (afe_up) {
        if (out.pack_block) { if (pack_on) { afe_block(true); pack_on = false; } }
        else if (!pack_on && (!connect_try || now - connect_try >= 2000)) {   /* spares the pre-charge resistor */
            connect_try = now | 1; pack_connect();
        }
    }
    if (out.out_on && !load_on) load(true);

    uint16_t mv, ma; usb_budget(&mv, &ma);
    /* Repeated every time: the charger changes its own input limits when a supply is plugged in. */
    if (chg_up && !charger_input(mv, ma)) chg_miss++;
    if (chg_up && !charger_set(out.charge_on && pack_on, out.charge_ma)) chg_miss++;

    if (afe_up && (out.balance != bal_last || (out.balance && now - bal_time > 5000))) {
        if (afe_balance(out.balance)) { bal_last = out.balance; bal_time = now; }
    }

    io_led_fault(out.faults != 0);
    io_led_charge(out.charge_on && (chg.phase >= 1 && chg.phase <= 6));
}

static void measure(uint32_t now)
{
    uint16_t a[AD_N];
    adc_scan(a);
    in.out_ma = (int32_t)adc_mv(a[AD_IOUT], a[AD_VREF]);        /* 20 mR x 50 = 1 mV per mA */
    vbus_mv = adc_mv(a[AD_VBUS], a[AD_VREF]) * 115u / 15u;      /* 100k / 15k */
    for (int i = 0; i < CELLS; i++) in.temp_dc[i] = ntc_to_dc(a[AD_NTC1 + i]);
    if (!bms_out_current_ok(&bms, in.out_ma, now)) load(false);
}

int main(void)
{
    hal_init();
    bms_init(&bms);
    pd_init(&pd);

    io_sense_power(true);                       /* thermistor pull-ups and output current amplifier */
    io_tcpp_vcc(true);
    delay_us(2000);
    ucpd_init();                                /* our Rd first ... */
    delay_us(100);
    io_tcpp_db(true);                           /* ... then release the TCPP01 dead-battery Rd */
    delay_us(5000);

    measure(millis());
    uint32_t t_fast = millis(), t_bms = t_fast - 100, t_tel = t_fast;
    uint16_t last_mv = 0, last_ma = 0;
    for (;;) {
        uint32_t now = millis();
        wdt_kick();

        if (now - t_fast >= 2) { t_fast = now; measure(now); }

        usb_task(now);
        uint16_t mv, ma;
        usb_budget(&mv, &ma);
        if (chg_up && (mv != last_mv || ma != last_ma) && charger_input(mv, ma)) { last_mv = mv; last_ma = ma; }
        if (!chg_up) last_ma = 0;               /* send it again after a reconfiguration */

        if (now - t_bms >= 100) { t_bms = now; bms_task(now); }
        if (now - t_tel >= 1000) { t_tel = now; telemetry(); }
    }
}
