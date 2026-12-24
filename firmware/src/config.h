/* All limits of the 3S sodium-ion BMS in one place. */
#ifndef CONFIG_H
#define CONFIG_H

#define CELLS                   3

/* --- cell limits enforced in hardware by the BQ76905 (it opens the pack FETs by itself) --- */
#define CELL_UV_CUTOFF_MV       1900
#define CELL_OV_CUTOFF_MV       4050
#define AFE_UV_DELAY_SCANS      40      /* one scan is about 12 ms: ~0.5 s */
#define AFE_OV_DELAY_SCANS      20      /* ~0.25 s */

/* --- charging --- */
#define CHARGE_MV               12060   /* 4.02 V per cell, 30 mV below the hard cutoff */
#define CHARGE_MA               750     /* must stay >= 650 */
#define CHARGE_TERM_MA          80
#define CHARGE_LOW_MA           100     /* while any cell is below CELL_LOW_MV */
#define CELL_LOW_MV             2000
#define CELL_DEAD_MV            1000    /* below this a cell is treated as damaged or missing */
#define CELL_CHG_STOP_MV        4040    /* firmware stops charging on any cell ... */
#define CELL_CHG_RESUME_MV      3980    /* ... and resumes when all are below this */

/* --- discharge: load switch --- */
#define CELL_OUT_ON_MV          2100    /* load comes back above this after an undervoltage */
#define OUT_LIMIT_MA            1100    /* rated 1 A total */
#define OUT_LIMIT_MS            200
#define OUT_PEAK_MA             2500
#define OUT_PEAK_MS             10
#define OUT_RETRY_MS            5000
#define OUT_MAX_TRIPS           3       /* then off until USB is plugged or the board restarts */

/* --- temperature, 0.1 degC. CHECK THESE AGAINST THE DATASHEET OF YOUR CELLS --- */
#define T_CHG_MIN               0
#define T_CHG_MAX               450
#define T_DSG_MIN               (-200)
#define T_DSG_MAX               600
#define T_HYST                  30

/* --- balancing: AFE internal FETs, about 18 mA through the 100 R cell resistors --- */
#define BAL_START_MV            3700
#define BAL_DELTA_MV            10

/* --- board --- */
#define SHUNT_UOHM              10000
#define UV_SHUTDOWN_MS          10000   /* flat pack and no USB: power everything down */
#define PRECHARGE_MS            60

/* --- USB PD --- */
#define PD_MAX_MV               12000   /* never request more: board overvoltage trip is ~15 V */
#define PD_MAX_MA               3000

#endif
