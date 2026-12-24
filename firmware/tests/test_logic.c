#include "check.h"
#include "bms_logic.h"
#include <math.h>
static bms_state_t s; static bms_in_t in; static bms_out_t o;
static void fresh(int mv, bool vbus)
{
    bms_init(&s); in = (bms_in_t){ .now_ms = 1000, .vbus = vbus, .afe_ok = true, .chg_ok = true };
    for (int i = 0; i < CELLS; i++) { in.cell_mv[i] = (int16_t)mv; in.temp_dc[i] = 250; }
}
static void step(void) { in.now_ms += 100; bms_step(&s, &in, &o); }
int main(void)
{
    /* thermistor against the beta equation */
    for (int t = -390; t <= 1090; t += 7) {
        double r = 1e4 * exp(3380 * (1 / (t / 10.0 + 273.15) - 1 / 298.15));
        CHECK(fabs((double)ntc_to_dc((uint16_t)lround(4095 * r / (r + 1e4))) - t) < 15);
    }
    CHECK(ntc_to_dc(4095) == TEMP_INVALID); CHECK(ntc_to_dc(0) == TEMP_INVALID);

    /* undervoltage on each single cell: exactly 1.900 V cuts, returns only at 2.100 V */
    for (int c = 0; c < CELLS; c++) {
        fresh(3000, false); step(); CHECK(o.out_on && !o.faults && !o.pack_block);
        in.cell_mv[c] = 1901; step(); CHECK(o.out_on);
        in.cell_mv[c] = 1900; step(); CHECK(!o.out_on && (o.faults & F_CELL_UV));
        in.cell_mv[c] = 2099; step(); CHECK(!o.out_on);
        in.cell_mv[c] = 2100; step(); CHECK(o.out_on);
    }
    /* overvoltage on each single cell */
    for (int c = 0; c < CELLS; c++) {
        fresh(3900, true); step(); CHECK(o.charge_on && o.charge_ma >= 650);
        in.cell_mv[c] = 4039; step(); CHECK(o.charge_on);
        in.cell_mv[c] = 4040; step(); CHECK(!o.charge_on && !(o.faults & F_CELL_OV) && o.out_on);
        in.cell_mv[c] = 4050; step(); CHECK(!o.charge_on && (o.faults & F_CELL_OV) && o.out_on);
        in.cell_mv[c] = 3981; step(); CHECK(!o.charge_on);
        in.cell_mv[c] = 3980; step(); CHECK(o.charge_on);
    }
    /* the monitor chip's own verdict is obeyed */
    fresh(3000, true); in.afe_status_a = 0x40; step(); CHECK(!o.out_on && o.charge_on);
    fresh(3000, true); in.afe_status_a = 0x80; step(); CHECK(!o.charge_on);
    for (int b = 1; b < 0x40; b <<= 1) { fresh(3000, true); in.afe_status_a = (uint8_t)b; step(); CHECK(!o.out_on && !o.charge_on); }

    /* deeply discharged and dead cells */
    fresh(1950, true); step(); CHECK(o.charge_on && o.charge_ma == CHARGE_LOW_MA);
    fresh(3000, true); in.cell_mv[1] = 999; step(); CHECK(!o.charge_on && !o.out_on && (o.faults & F_CELL_DEAD));
    fresh(3000, true); in.cell_mv[2] = -300; step(); CHECK(!o.charge_on && !o.out_on);

    /* temperature of any single cell */
    for (int c = 0; c < CELLS; c++) {
        fresh(3000, true); in.temp_dc[c] = 451; step(); CHECK(!o.charge_on && o.out_on);
        in.temp_dc[c] = 430; step(); CHECK(!o.charge_on);
        in.temp_dc[c] = 420; step(); CHECK(o.charge_on);
        in.temp_dc[c] = -1;  step(); CHECK(!o.charge_on && o.out_on);
        in.temp_dc[c] = 601; step(); CHECK(!o.out_on && o.pack_block);
        fresh(3000, true); in.temp_dc[c] = TEMP_INVALID; step(); CHECK(!o.charge_on && !o.out_on && o.pack_block);
    }
    /* lost chips */
    fresh(3000, true); in.afe_ok = false; step(); CHECK(!o.charge_on && !o.out_on && o.pack_block && !o.balance);
    fresh(3000, true); in.chg_ok = false; step(); CHECK(!o.charge_on && o.out_on);
    fresh(3000, true); in.chg_fault = true; step(); CHECK(!o.charge_on && o.out_on);
    fresh(3000, false); step(); CHECK(!o.charge_on);

    /* output current: 1 A forever, 1.2 A for 200 ms, a short in 10 ms, three trips then locked */
    fresh(3000, false);
    uint32_t t = 0;
    for (; t < 5000; t += 2) CHECK(bms_out_current_ok(&s, 1000, t));
    uint32_t t0 = t; while (bms_out_current_ok(&s, 1200, t)) t += 2; CHECK(t - t0 >= 200 && t - t0 <= 204);
    fresh(3000, false); t = 0; while (bms_out_current_ok(&s, 3000, t)) t += 2; CHECK(t >= 10 && t <= 12);
    in.now_ms = t; step(); CHECK(!o.out_on && (o.faults & F_OUT_OC));
    in.now_ms = t + 4800; step(); CHECK(!o.out_on); in.now_ms = t + 5000; step(); CHECK(o.out_on);
    for (int k = 0; k < 2; k++) { t = in.now_ms; while (bms_out_current_ok(&s, 3000, t)) t += 2; in.now_ms = t; step(); in.now_ms = t + 5000; step(); }
    CHECK(!o.out_on && (o.faults & F_OUT_LOCK)); in.now_ms += 1000000; step(); CHECK(!o.out_on);
    in.vbus = true; step(); CHECK(o.out_on);
    /* the clock wraps after 49 days */
    fresh(3000, false); t = 0xFFFFFFF0u; t0 = t; while (bms_out_current_ok(&s, 1200, t)) t += 2; CHECK(t - t0 >= 200 && t - t0 <= 204);

    /* balancing: only with USB, only high cells, never neighbours */
    int v[] = { 3000, 3699, 3700, 3705, 3712, 3800, 4000 };
    for (int a = 0; a < 7; a++) for (int b = 0; b < 7; b++) for (int c = 0; c < 7; c++) for (int u = 0; u < 2; u++) {
        fresh(0, u); in.cell_mv[0] = (int16_t)v[a]; in.cell_mv[1] = (int16_t)v[b]; in.cell_mv[2] = (int16_t)v[c]; step();
        int m = v[a] < v[b] ? v[a] : v[b]; if (v[c] < m) m = v[c];
        CHECK(!(o.balance & (o.balance << 1)) && o.balance < 8); if (!u) CHECK(!o.balance);
        for (int i = 0; i < 3; i++) if (o.balance >> i & 1) CHECK(in.cell_mv[i] >= 3700 && in.cell_mv[i] - m >= 10);
        int top = v[a] > v[b] ? v[a] : v[b]; if (v[c] > top) top = v[c];
        if (u && top >= 3700 && top - m >= 10) CHECK(o.balance);
    }
    /* flat pack: board switches itself off after 10 s, not with USB */
    fresh(1850, false); step(); CHECK(!o.shutdown); in.now_ms += 9800; step(); CHECK(!o.shutdown); step(); CHECK(o.shutdown);
    fresh(1850, true); step(); in.now_ms += 60000; step(); CHECK(!o.shutdown);
    DONE("logic");
}
