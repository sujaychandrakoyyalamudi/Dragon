/* Starting, reading and reviving the time-of-flight sensors, on a simulated clock. */
#include "dl_tof.h"
#include "test.h"

#include <string.h>

enum { N = DL_SENSOR_COUNT };

/* A sensor as seen from the I2C bus. */
typedef struct fake {
    bool plugged;
    bool locked_up;        /* does not start until its supply was off */
    bool measuring;        /* its firmware runs */
    uint32_t next_frame;   /* when the next frame is ready */
    unsigned delivered;
    uint32_t last;         /* time of the last frame that was read */
    uint32_t longest_gap;  /* between two frames that were read */
} fake_t;

static fake_t F[N];
static dl_tof_t T;
static uint32_t now;
static uint8_t wanted, rate;
static uint8_t told; /* what the module knows about `wanted` */
static bool fault, armed;
static uint8_t lost_ever;

/* the starter task */
static int starting = -1;
static uint32_t start_done;
static bool start_ok;
/* the reader task */
static int reading = -1;
static uint32_t read_done;
static dl_tof_result_t read_result;
/* the supply */
static bool power;
static uint32_t power_changed;
static unsigned switched_off;

static void reset(bool has_switch)
{
    memset(F, 0, sizeof(F));
    for (int s = 0; s < N; s++) {
        F[s].plugged = true;
    }
    now = 1000 + rnd_below(5) * 0x3FFFFFFFu; /* the clock may wrap */
    dl_tof_init(&T, has_switch, now);
    wanted = 0x7F;
    told = 0;
    rate = 10;
    fault = armed = false;
    starting = reading = -1;
    power = T.power;
    power_changed = now;
    switched_off = 0;
    lost_ever = 0;
}

static void step(void)
{
    now++;
    /* the starter */
    if (starting >= 0 && now - start_done < 0x80000000u) {
        const bool ok = start_ok && power && F[starting].plugged && !F[starting].locked_up;
        F[starting].measuring = ok;
        F[starting].next_frame = now + 1000u / rate;
        dl_tof_started(&T, starting, ok, now);
        starting = -1;
    }
    if (starting < 0) {
        starting = dl_tof_start(&T, now);
        if (starting >= 0) {
            CHECK(power && now - power_changed >= DL_TOF_SETTLE_MS);
            CHECK(starting != reading && (told & (1u << starting)));
            F[starting].measuring = false; /* the start begins with a reset */
            start_ok = F[starting].plugged && !F[starting].locked_up;
            start_done = now + (start_ok ? 2300u : 15u);
        }
    }
    /* the reader */
    if (reading >= 0 && now - read_done < 0x80000000u) {
        fake_t *f = &F[reading];
        if (read_result == DL_TOF_FRAME && !(f->measuring && f->plugged)) {
            read_result = DL_TOF_ERROR; /* it disappeared while it was read */
        }
        if (read_result == DL_TOF_FRAME) {
            f->delivered++;
            if (f->last != 0 && now - f->last > f->longest_gap) {
                f->longest_gap = now - f->last;
            }
            f->last = now;
        }
        dl_tof_looked(&T, reading, read_result, now);
        reading = -1;
    }
    if (reading < 0) {
        reading = dl_tof_look(&T, now);
        if (reading >= 0) {
            fake_t *f = &F[reading];
            CHECK(reading != starting); /* they would share one buffer */
            if (!f->plugged || !f->measuring) {
                read_result = DL_TOF_ERROR;
                read_done = now + 1;
            } else if (now - f->next_frame < 0x80000000u) {
                read_result = DL_TOF_FRAME;
                read_done = now + 8;
                f->next_frame += 1000u / rate;
                if (now - f->next_frame < 0x80000000u) {
                    f->next_frame = now + 1000u / rate; /* frames nobody read are gone */
                }
            } else {
                read_result = DL_TOF_NOTHING_NEW;
                read_done = now + 1;
            }
        }
    }
    /* housekeeping */
    if (now % 10 == 0) {
        lost_ever |= dl_tof_tick(&T, wanted, rate, fault, armed, now);
        told = wanted;
        if (T.power != power) {
            CHECK(T.has_switch);
            if (T.power) {
                CHECK(wanted != 0);
            } else {
                switched_off++;
                for (int s = 0; s < N; s++) {
                    F[s].measuring = false;
                    F[s].locked_up = false;
                }
            }
            power = T.power;
            power_changed = now;
        }
    }
}

static void run(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        step();
    }
}

static void clear_counts(void)
{
    for (int s = 0; s < N; s++) {
        F[s].delivered = 0;
        F[s].longest_gap = 0;
        F[s].last = 0;
    }
    lost_ever = 0;
    switched_off = 0;
}

static bool all_deliver(void)
{
    for (unsigned s = 0; s < N; s++) {
        const bool runs = T.sensor[s].state == DL_TOF_RUNNING && T.sensor[s].delivering;
        if (runs != ((wanted >> s) & 1u)) {
            return false;
        }
    }
    return true;
}

static void test_normal(void)
{
    reset(true);
    uint32_t ready = 0;
    for (uint32_t i = 0; i < 30000; i++) {
        step();
        if (ready == 0 && all_deliver()) {
            ready = i;
        }
    }
    CHECK(ready > 0 && ready < 17500);
    CHECK(switched_off == 0 && lost_ever == 0 && !dl_tof_rail_fault(&T));
    clear_counts();
    run(10000);
    uint32_t gap = 0;
    for (int s = 0; s < 7; s++) {
        CHECK(F[s].delivered >= 98 && F[s].delivered <= 101);
        CHECK(F[s].longest_gap <= 155); /* one period, and six others may be read first */
        gap = F[s].longest_gap > gap ? F[s].longest_gap : gap;
        CHECK(T.sensor[s].errors == 0 && T.sensor[s].starts == 1);
    }
    CHECK(F[7].delivered == 0 && T.sensor[7].starts == 0);
    printf("normal: all seven deliver after %.1f s, longest pause %u ms\n", ready / 1000.0,
           (unsigned)gap);

    /* at the highest rate */
    rate = 15;
    run(25000);
    CHECK(all_deliver());
    clear_counts();
    run(10000);
    for (int s = 0; s < 7; s++) {
        CHECK(F[s].delivered >= 145);
        CHECK(T.sensor[s].starts == 2); /* a new rate needs a new start */
    }
}

static void test_unplugged_in_flight(void)
{
    reset(true);
    run(20000);
    armed = true;
    clear_counts();
    F[2].plugged = false;
    F[2].measuring = false;
    uint32_t noticed = 0;
    for (uint32_t i = 0; i < 30000; i++) {
        step();
        if (noticed == 0 && lost_ever != 0) {
            noticed = i;
        }
    }
    CHECK(lost_ever == 1u << 2 && noticed <= DL_TOF_SILENT_MS + 10);
    for (int s = 0; s < 7; s++) {
        CHECK(s == 2 || (F[s].delivered >= 290 && F[s].longest_gap <= 150));
    }
    CHECK(switched_off == 0);
    F[2].plugged = true;
    uint32_t back = 0;
    for (uint32_t i = 0; i < 20000 && back == 0; i++) {
        step();
        back = all_deliver() ? i : 0;
    }
    CHECK(back > 0 && back < 13000 && switched_off == 0);
    printf("unplugged in flight: noticed after %u ms, back %.1f s after it was plugged in again\n",
           (unsigned)noticed, back / 1000.0);
}

static void test_missing_on_the_ground(void)
{
    reset(true);
    F[4].plugged = false;
    run(60000);
    CHECK(switched_off == DL_TOF_CYCLES); /* two tries to wake it by power, then no more */
    clear_counts();
    run(120000);
    CHECK(switched_off == 0 && lost_ever == 0);
    for (int s = 0; s < 7; s++) {
        CHECK(s == 4 ? F[s].delivered == 0 : F[s].delivered >= 1180);
    }
    /* somebody plugs it in: no command needed */
    F[4].plugged = true;
    run(15000);
    CHECK(all_deliver() && switched_off == 0);
    run(15000);
    CHECK(T.cycles == 0); /* trouble is over */
}

static void test_locked_up(void)
{
    /* on the ground a power cycle wakes it */
    reset(true);
    run(20000);
    F[5].locked_up = true;
    F[5].measuring = false;
    run(45000);
    CHECK(all_deliver() && switched_off == 1);

    /* in the air the others go on */
    reset(true);
    run(20000);
    armed = true;
    clear_counts();
    F[5].locked_up = true;
    F[5].measuring = false;
    run(60000);
    CHECK(switched_off == 0 && lost_ever == 1u << 5);
    for (int s = 0; s < 7; s++) {
        CHECK(s == 5 || F[s].delivered >= 590);
    }
    armed = false; /* landed */
    run(30000);
    CHECK(all_deliver() && switched_off == 1);
}

static void test_overload(void)
{
    reset(true);
    run(20000);
    clear_counts();
    /* a short dip is nothing */
    fault = true;
    run(80);
    CHECK(dl_tof_rail_fault(&T));
    fault = false;
    run(1000);
    CHECK(switched_off == 0 && lost_ever == 0 && !dl_tof_rail_fault(&T));

    /* a shorted cable, also in flight: off, and tried again after longer and longer pauses */
    armed = true;
    fault = true;
    static const uint32_t pauses[] = {2000, 5000, 10000, 30000, 30000};
    for (int i = 0; i < 5; i++) {
        uint32_t t = 0;
        while (power) {
            step();
            CHECK(t++ < DL_TOF_FAULT_MS + 20);
        }
        CHECK(dl_tof_rail_fault(&T));
        fault = false; /* without voltage there is no overload */
        t = 0;
        while (!power) {
            step();
            CHECK(dl_tof_rail_fault(&T));
            t++;
        }
        CHECK(t >= pauses[i] - 10 && t <= pauses[i] + 10);
        fault = true;
    }
    CHECK(lost_ever == 0x7F);
    /* repaired */
    fault = false;
    run(30000);
    CHECK(all_deliver() && !dl_tof_rail_fault(&T));
}

static void test_switching(void)
{
    reset(true);
    wanted = 0;
    run(1000);
    CHECK(!power && !T.power);
    wanted = 0x7F;
    run(20000);
    CHECK(all_deliver());
    wanted = 0;
    lost_ever = 0;
    run(20);
    CHECK(!power && lost_ever == 0x7F);
    wanted = 0xFF;
    run(100);
    CHECK(!power);
    run(25000);
    CHECK(power && all_deliver() && T.sensor[7].frames > 0);
    /* one sensor fewer: the others do not notice */
    clear_counts();
    wanted = 0x3F;
    run(5000);
    CHECK(lost_ever == 0xC0 && F[0].delivered >= 48 && switched_off == 0);

    /* an explicit restart of two sensors */
    clear_counts();
    const uint32_t starts = T.sensor[1].starts;
    CHECK(dl_tof_restart(&T, 0x06, now) == 0x06);
    CHECK(dl_tof_restart(&T, 0xC0, now) == 0); /* not wanted anyway */
    run(8000);
    CHECK(all_deliver() && T.sensor[1].starts == starts + 1 && T.sensor[0].starts < starts + 1);
    CHECK(F[0].delivered >= 78);
}

static void test_board_without_switch(void)
{
    reset(false);
    CHECK(T.power);
    F[3].plugged = false;
    fault = true; /* there is no such signal: it must not matter */
    run(120000);
    CHECK(switched_off == 0 && T.power && F[0].delivered > 900 && F[3].delivered == 0);
    wanted = 0;
    run(100);
    CHECK(T.power && T.sensor[0].state == DL_TOF_OFF);
}

/* Anything at any time; then the trouble ends and everything has to run again. */
static void test_random(void)
{
    unsigned offs = 0;
    uint32_t worst = 0;
    for (uint32_t seed = 1; seed <= 150; seed++) {
        rnd_seed(seed);
        reset(rnd_below(4) != 0);
        for (int e = 0; e < 60; e++) {
            const uint32_t what = rnd_below(12);
            const unsigned s = rnd_below(N);
            const unsigned before = switched_off;
            if (what < 3) {
                F[s].plugged = !F[s].plugged;
                F[s].measuring = false;
            } else if (what == 3) {
                F[s].locked_up = T.has_switch;
                F[s].measuring = false;
            } else if (what == 4) {
                wanted = (uint8_t)rnd_below(256);
            } else if (what == 5) {
                rate = (uint8_t)(1 + rnd_below(15));
            } else if (what == 6) {
                (void)dl_tof_restart(&T, (uint8_t)rnd_below(256), now);
            } else if (what == 7) {
                fault = !fault;
            } else if (what < 10) {
                armed = !armed;
            }
            const uint8_t w = wanted;
            const bool air = armed && !fault && w != 0 && T.power && !T.fault;
            run(1 + rnd_below(6000));
            CHECK(!air || switched_off == before); /* never in the air without a reason */
        }
        offs += switched_off;
        for (int s = 0; s < N; s++) {
            F[s].plugged = true;
        }
        fault = armed = false;
        wanted = 0x7F;
        rate = 10;
        uint32_t t = 0;
        while (!all_deliver() && t < 200000) {
            step();
            t++;
        }
        CHECK(t < 90000);
        worst = t > worst ? t : worst;
    }
    printf("random trouble: supply switched off %u times; all sensors back after at most %.1f s\n",
           offs, worst / 1000.0);
}

int main(void)
{
    test_normal();
    test_unplugged_in_flight();
    test_missing_on_the_ground();
    test_locked_up();
    test_overload();
    test_switching();
    test_board_without_switch();
    test_random();
    return test_result("test_tof");
}
