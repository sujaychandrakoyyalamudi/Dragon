/*
 * When to start, read, restart and power-cycle the time-of-flight sensors.
 *
 * After power-up each sensor needs its own firmware (86 kB, about 2 s over I2C);
 * then it measures by itself and only has to be read. Two tasks share the work:
 *   - the reader fetches the frames of all sensors that run;
 *   - the starter brings up one sensor at a time.
 * A sensor that fails is started again while the others go on measuring.
 *
 * Nothing here touches hardware or waits. All calls for one dl_tof_t must be
 * made under one lock.
 */
#ifndef DL_TOF_H
#define DL_TOF_H

#include <stdbool.h>
#include <stdint.h>

#include "dragon_link_protocol.h"

/* All times in milliseconds. */
#define DL_TOF_SETTLE_MS 50u    /* from switching the supply on to the first transfer */
#define DL_TOF_FIRST_MS 1000u   /* the first frame has to come within this time */
#define DL_TOF_SILENT_MS 500u   /* a sensor without frames for this long is lost */
#define DL_TOF_PROVEN_MS 10000u /* so long without trouble: earlier failures are forgotten */
#define DL_TOF_LOOK_MS 4u       /* how often to look for a frame that may be ready */
#define DL_TOF_FAULT_MS 100u    /* an overload of the supply that lasts this long: off */
#define DL_TOF_OFF_MS 2000u     /* how long the supply stays off to wake a stuck sensor */
#define DL_TOF_IDLE_MS 500u     /* shortest off time when no sensor was wanted */
#define DL_TOF_STUCK 3u         /* failures in a row after which a sensor counts as stuck */
#define DL_TOF_CYCLES 2u        /* power cycles for stuck sensors before it gives up on that */

typedef enum dl_tof_state {
    DL_TOF_OFF,      /* not wanted */
    DL_TOF_WAITING,  /* for its next start */
    DL_TOF_STARTING, /* the starter is at it */
    DL_TOF_RUNNING
} dl_tof_state_t;

typedef struct dl_tof_sensor {
    uint8_t state;     /* dl_tof_state_t */
    uint8_t failures;  /* in a row */
    bool reading;      /* the reader is at it */
    bool delivering;   /* a frame came since the start */
    bool waited;       /* the last look was too early ... */
    uint32_t early_ms; /* ... and began at this time */
    uint32_t look_ms;  /* when the look under way began */
    uint32_t due_ms;   /* waiting: next start; running: next look */
    uint32_t frame_ms; /* last frame, or the start */
    uint32_t since_ms; /* running since */
    uint32_t starts;   /* for the console: attempts, ... */
    uint32_t frames;   /* ... good frames, ... */
    uint32_t errors;   /* ... failed transfers and damaged frames */
} dl_tof_sensor_t;

typedef struct dl_tof {
    bool has_switch;      /* the board can switch the sensors' supply */
    bool power;           /* what that switch should do */
    uint8_t rate_hz;
    uint8_t rail_trips;   /* overloads in a row */
    uint8_t cycles;       /* power cycles for stuck sensors */
    bool fault;           /* the overload signal at the last look */
    uint32_t fault_ms;    /* since when */
    uint32_t power_ms;    /* when the switch last changed */
    uint32_t pause_ms;    /* how long the supply stays off */
    dl_tof_sensor_t sensor[DL_SENSOR_COUNT];
} dl_tof_t;

void dl_tof_init(dl_tof_t *t, bool has_switch, uint32_t now_ms);

/* Every few milliseconds. wanted: the sensors that should run (bit set). fault:
 * the supply's switch reports an overload. armed: the drone may be flying, so
 * working sensors must not be switched off for the sake of a stuck one. Returns
 * the sensors that have just stopped delivering (bit set). */
uint8_t dl_tof_tick(dl_tof_t *t, uint8_t wanted, uint8_t rate_hz, bool fault, bool armed,
                    uint32_t now_ms);

/* The supply is or was overloaded within the last DL_TOF_PROVEN_MS. */
bool dl_tof_rail_fault(const dl_tof_t *t);

/* Somebody asked for a fresh start of these sensors (bit set). Returns those that
 * have just stopped delivering. */
uint8_t dl_tof_restart(dl_tof_t *t, uint8_t sensors, uint32_t now_ms);

/* The reader: which sensor to look at now, -1 = none. Report the result with
 * dl_tof_looked(). */
int dl_tof_look(dl_tof_t *t, uint32_t now_ms);
typedef enum dl_tof_result { DL_TOF_NOTHING_NEW, DL_TOF_FRAME, DL_TOF_ERROR } dl_tof_result_t;
void dl_tof_looked(dl_tof_t *t, int sensor, dl_tof_result_t result, uint32_t now_ms);

/* The starter: which sensor to start now, -1 = none. Report the result with
 * dl_tof_started(). */
int dl_tof_start(dl_tof_t *t, uint32_t now_ms);
void dl_tof_started(dl_tof_t *t, int sensor, bool ok, uint32_t now_ms);

#endif /* DL_TOF_H */
