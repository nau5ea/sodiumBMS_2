#include "bms_logic.h"
#include <string.h>

/* 12-bit code at -40, -30 ... +110 degC for R25 = 10k, B = 3380, 10k pull-up */
static const uint16_t ntc_code[] = { 3928, 3802, 3613, 3353, 3024, 2644, 2245, 1857, 1505, 1203, 954, 755, 598, 476, 380, 306 };
#define NTC_N   ((int)(sizeof ntc_code / sizeof ntc_code[0]))

int16_t ntc_to_dc(uint16_t adc)
{
    if (adc > ntc_code[0] || adc < ntc_code[NTC_N - 1])
        return TEMP_INVALID;                    /* open, shorted or absurd */
    int i = 1;
    while (i < NTC_N - 1 && adc < ntc_code[i])
        i++;
    int32_t hi = ntc_code[i - 1], lo = ntc_code[i];
    return (int16_t)(-400 + 100 * (i - 1) + 100 * (hi - adc) / (hi - lo));
}

void bms_init(bms_state_t *s) { memset(s, 0, sizeof *s); }

bool bms_out_current_ok(bms_state_t *s, int32_t ma, uint32_t now)
{
    if (ma > OUT_LIMIT_MA) { if (!s->oc_on) { s->oc_on = true; s->oc_since = now; } } else s->oc_on = false;
    if (ma > OUT_PEAK_MA)  { if (!s->pk_on) { s->pk_on = true; s->pk_since = now; } } else s->pk_on = false;
    if (!s->oc_wait && ((s->oc_on && now - s->oc_since >= OUT_LIMIT_MS) ||
                        (s->pk_on && now - s->pk_since >= OUT_PEAK_MS))) {
        s->oc_wait = true;
        s->oc_time = now;
        s->oc_on = s->pk_on = false;
        if (++s->trips >= OUT_MAX_TRIPS)
            s->lock = true;
    }
    return !s->oc_wait && !s->lock;
}

/* window comparator with hysteresis, true = outside */
static bool outside(bool was, int16_t lo_v, int16_t hi_v, int lo, int hi)
{
    int h = was ? T_HYST : 0;
    return lo_v < lo + h || hi_v > hi - h;
}

void bms_step(bms_state_t *s, const bms_in_t *in, bms_out_t *o)
{
    memset(o, 0, sizeof *o);

    int16_t vmin = INT16_MAX, vmax = INT16_MIN, tmin = INT16_MAX, tmax = INT16_MIN;
    bool tbad = false;
    for (int i = 0; i < CELLS; i++) {
        if (in->cell_mv[i] < vmin) vmin = in->cell_mv[i];
        if (in->cell_mv[i] > vmax) vmax = in->cell_mv[i];
        if (in->temp_dc[i] == TEMP_INVALID) { tbad = true; continue; }
        if (in->temp_dc[i] < tmin) tmin = in->temp_dc[i];
        if (in->temp_dc[i] > tmax) tmax = in->temp_dc[i];
    }

    /* plugging in USB clears a locked output */
    if (in->vbus && !s->vbus_last) { s->lock = false; s->trips = 0; s->oc_wait = false; }
    s->vbus_last = in->vbus;
    if (s->oc_wait && !s->lock && in->now_ms - s->oc_time >= OUT_RETRY_MS) {
        s->oc_wait = false;
        s->good_since = in->now_ms;
    }
    if (s->trips && !s->oc_wait && !s->lock && in->now_ms - s->good_since >= 60000)
        s->trips = 0;                           /* a minute without a trip: forget old ones */
    if (s->oc_wait) o->faults |= F_OUT_OC;
    if (s->lock)    o->faults |= F_OUT_LOCK;

    if (!in->afe_ok) {
        /* No trustworthy cell data: nothing may flow. */
        o->faults |= F_AFE_COMM;
        o->pack_block = true;
        s->uv_timing = false;
        return;
    }

    /* AFE Safety Status A: 7 COV 6 CUV 5 SCD 4 OCD1 3 OCD2 2 OCC 1 latch 0 REGOUT */
    if ((in->afe_status_a & 0x40) || vmin <= CELL_UV_CUTOFF_MV) s->uv = true;
    else if (vmin >= CELL_OUT_ON_MV)                            s->uv = false;
    if ((in->afe_status_a & 0x80) || vmax >= CELL_CHG_STOP_MV)  s->ov_stop = true;
    else if (vmax <= CELL_CHG_RESUME_MV)                        s->ov_stop = false;

    if (s->uv)                                                          o->faults |= F_CELL_UV;
    if ((in->afe_status_a & 0x80) || vmax >= CELL_OV_CUTOFF_MV)         o->faults |= F_CELL_OV;
    if (vmin < CELL_DEAD_MV)                                            o->faults |= F_CELL_DEAD;
    if ((in->afe_status_a & 0x3F) || in->afe_status_b)                  o->faults |= F_AFE_PROT;

    if (tbad) {
        o->faults |= F_TEMP_SENS;
    } else {
        s->t_chg = outside(s->t_chg, tmin, tmax, T_CHG_MIN, T_CHG_MAX);
        s->t_dsg = outside(s->t_dsg, tmin, tmax, T_DSG_MIN, T_DSG_MAX);
        if (s->t_chg) o->faults |= F_TEMP_CHG;
        if (s->t_dsg) o->faults |= F_TEMP_DSG;
    }
    if (!in->chg_ok)   o->faults |= F_CHG_COMM;
    if (in->chg_fault) o->faults |= F_CHG_FAULT;

    o->out_on = !(o->faults & (F_CELL_UV | F_CELL_DEAD | F_TEMP_SENS | F_TEMP_DSG |
                               F_OUT_OC | F_OUT_LOCK | F_AFE_PROT));

    o->charge_on = in->vbus && in->chg_ok && !in->chg_fault && !s->ov_stop &&
                   !(o->faults & (F_CELL_DEAD | F_CELL_OV | F_TEMP_SENS | F_TEMP_CHG | F_AFE_PROT));
    o->charge_ma = o->charge_on ? (vmin < CELL_LOW_MV ? CHARGE_LOW_MA : CHARGE_MA) : 0;

    /* Too hot or too cold even to discharge, or blind on temperature: isolate the pack. */
    o->pack_block = (o->faults & (F_TEMP_SENS | F_TEMP_DSG)) != 0;

    /* Balance only with USB present so it never drains the pack. Highest cells first, never two
       neighbours at once (their shared input resistor would upset both readings). */
    if (in->vbus && !(o->faults & (F_TEMP_SENS | F_TEMP_DSG | F_CELL_DEAD | F_AFE_PROT))) {
        for (int pass = 0; pass < CELLS; pass++) {
            int best = -1;
            for (int i = 0; i < CELLS; i++) {
                uint8_t near = (uint8_t)((1u << i) | (i ? 1u << (i - 1) : 0) | (1u << (i + 1)));
                if ((o->balance & near) || in->cell_mv[i] < BAL_START_MV ||
                    in->cell_mv[i] - vmin < BAL_DELTA_MV)
                    continue;
                if (best < 0 || in->cell_mv[i] > in->cell_mv[best]) best = i;
            }
            if (best < 0) break;
            o->balance |= (uint8_t)(1u << best);
        }
    }

    /* Flat pack and no charger: switch the board off before it drains the cells further. */
    if (s->uv && !in->vbus) {
        if (!s->uv_timing) { s->uv_timing = true; s->uv_since = in->now_ms; }
        o->shutdown = in->now_ms - s->uv_since >= UV_SHUTDOWN_MS;
    } else {
        s->uv_timing = false;
    }
}
