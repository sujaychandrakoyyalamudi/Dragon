/* The servo's overload signal and the LiDAR's 5 V switch, with a made-up clock. */
#include "dl_power.h"
#include "test.h"

#define TICK 10u

/* ---- a board with a LiDAR ------------------------------------------------- */

static dl_lidar_supply_t S;
static dl_servo_watch_t W;
static uint32_t boot;
static uint32_t now;

static struct {
    uint8_t type;       /* DL_LIDAR_NONE = nothing is plugged in */
    uint32_t spin_ms;   /* silent for this long after power-on */
    bool dead;          /* powered, but silent */
    bool servo_low;     /* the servo's switch signals an overload */
} hw;

static struct {
    uint32_t at[16];    /* when the switch changed, counted from the start of the board */
    unsigned n;
    uint32_t power_ms;
    uint32_t packets;   /* since the last fresh start of the port */
    unsigned row;       /* looks in a row with packets */
    uint32_t heard_ms;  /* the last time there were three, which is more than ten packets */
    bool heard;         /* it was heard since the last power-on */
    unsigned starts;    /* without a good minute in between */
    uint32_t good_since;
    uint32_t low_ms;    /* servo signal low at this time */
    bool low_ever;
} seen;

static void board(bool always_on, uint32_t start)
{
    memset(&seen, 0, sizeof(seen));
    memset(&hw, 0, sizeof(hw));
    memset(&W, 0, sizeof(W));
    hw.spin_ms = 3000;
    boot = now = start;
    dl_lidar_supply_init(&S, always_on, start);
}

/* One look at the inputs every 10 ms, as in the firmware. Checks the rules that
 * must hold whatever happens. */
static void tick(uint8_t configured)
{
    const bool was = S.on;
    const bool ran = S.running;
    if (hw.servo_low) {
        seen.low_ms = now;
        seen.low_ever = true;
    }
    (void)dl_servo_watch(&W, hw.servo_low, now);

    const bool talks = (S.on || S.always_on) && !hw.dead && hw.type != DL_LIDAR_NONE &&
                       (S.always_on || now - seen.power_ms >= hw.spin_ms);
    const bool audible = talks && S.on && S.listen == hw.type;
    seen.row = audible ? seen.row + 1 : 0;
    if (seen.row >= 3) {
        seen.heard_ms = now;
    }
    if (audible) {
        seen.packets += hw.type == DL_LIDAR_LD19 ? 4 : 18;
        if (!seen.heard) {
            seen.heard = true;
            seen.good_since = now;
        }
    }
    if (dl_lidar_supply(&S, configured, seen.packets, W.fault, now)) {
        seen.packets = 0;
        CHECK(S.on && (S.listen == DL_LIDAR_STL27L || S.listen == DL_LIDAR_LD19));
    }

    if (S.on && !was) {
        const uint32_t t = now - boot;
        if (!S.always_on) {
            CHECK(t >= 2000);                                     /* the servo's power-up move */
            CHECK(!seen.low_ever || now - seen.low_ms >= 2000);   /* no overload now or lately */
            CHECK(seen.n == 0 || t - seen.at[(seen.n - 1) % 16] >= 5000); /* rested */
        }
        seen.at[seen.n++ % 16] = t;
        seen.power_ms = now;
        seen.starts++;
        seen.heard = false;
        CHECK(S.always_on || seen.starts <= 4);
    }
    if (!S.on && was) {
        const uint32_t t = now - boot;
        if (configured != DL_LIDAR_NONE) { /* only for being silent, and only after enough time */
            CHECK(ran ? now - seen.heard_ms >= 1900 : now - seen.power_ms >= 5000);
        }
        seen.at[seen.n++ % 16] = t;
    }
    if (S.on && seen.heard && now - seen.good_since >= 60000) {
        seen.starts = 1; /* a good minute */
    }
    CHECK(!(S.failed && S.on) || S.always_on);
    now += TICK;
}

static void run(uint8_t configured, uint32_t ms)
{
    for (uint32_t end = now + ms; now != end;) {
        tick(configured);
    }
}

/* The switch changed at exactly these times (in ms since the start of the board). */
static bool switched(unsigned n, const uint32_t *times)
{
    bool same = seen.n == n;
    for (unsigned i = 0; i < n && i < seen.n && i < 16; i++) {
        same = same && seen.at[i] == times[i];
    }
    if (!same) {
        printf("  switched at");
        for (unsigned i = 0; i < seen.n && i < 16; i++) {
            printf(" %u", seen.at[i]);
        }
        printf("\n");
    }
    return same;
}
#define SWITCHED(...) switched(sizeof((uint32_t[]){__VA_ARGS__}) / 4u, (uint32_t[]){__VA_ARGS__})

/* ---- the LiDAR ---------------------------------------------------------------- */

static void test_healthy(void)
{
    for (int k = 0; k < 4; k++) {
        /* the clock may wrap at any point */
        board(false, k == 3 ? 0xFFFFFFFFu - 4000u + 1u : 1230u);
        hw.type = k & 1 ? DL_LIDAR_LD19 : DL_LIDAR_STL27L;
        const uint8_t configured = k < 2 ? hw.type : (uint8_t)DL_LIDAR_AUTO;
        run(configured, 1990);
        CHECK(!S.on);
        run(configured, 20);
        CHECK(S.on && !S.running); /* it spins up for three seconds and says nothing: normal */
        run(configured, 2900);
        CHECK(S.on && !S.running);
        run(configured, configured == DL_LIDAR_AUTO ? 1200 : 200);
        CHECK(S.on && S.running && S.listen == hw.type);
        run(configured, 200000);
        CHECK(S.running && !S.failed && S.retries == 0 && S.listen == hw.type && SWITCHED(2000));
        run(DL_LIDAR_NONE, 10); /* switched off in the settings: at once */
        CHECK(!S.on && seen.n == 2);
    }
}

/* Nothing plugged in, or a dead one: one start and three more, then it stays off. */
static void test_never_answers(void)
{
    for (int k = 0; k < 3; k++) {
        board(false, 500);
        hw.type = k == 0 ? DL_LIDAR_NONE : DL_LIDAR_STL27L;
        hw.dead = true;
        const uint8_t configured = k == 2 ? DL_LIDAR_AUTO : DL_LIDAR_STL27L;
        run(configured, 36990);
        CHECK(!S.failed);
        run(configured, 20);
        CHECK(S.failed && !S.on);
        run(configured, 300000);
        CHECK(S.failed && SWITCHED(2000, 7000, 12000, 17000, 22000, 27000, 32000, 37000));

        /* writing the settings again starts over; it has rested long enough */
        hw.type = DL_LIDAR_STL27L;
        hw.dead = false;
        seen.starts = 0;
        dl_lidar_supply_again(&S, now);
        CHECK(!S.failed);
        run(configured, 10);
        CHECK(S.on);
        run(configured, 5000);
        CHECK(S.running && !S.failed && S.retries == 0);
        /* and once more while it is running: off, rest, on */
        const uint32_t t = now - boot;
        seen.n = 0;
        seen.starts = 0;
        seen.heard_ms = now - 2000; /* on purpose, not because it was silent */
        dl_lidar_supply_again(&S, now);
        CHECK(!S.on);
        seen.at[seen.n++] = t;
        run(configured, 6000);
        CHECK(SWITCHED(t, t + 5000));
    }
}

/* It stops in the middle of a flight. */
static void test_falls_silent(void)
{
    board(false, 0);
    hw.type = DL_LIDAR_STL27L;
    run(DL_LIDAR_STL27L, 20000);
    hw.dead = true;
    run(DL_LIDAR_STL27L, 3000);
    hw.dead = false;
    run(DL_LIDAR_STL27L, 77000);
    CHECK(S.running && S.retries == 0 && seen.n == 3);
    CHECK(seen.at[1] >= 21980 && seen.at[1] <= 22010 && seen.at[2] == seen.at[1] + 5000);

    /* a few lost packets are no reason to switch off */
    for (int i = 0; i < 100; i++) {
        hw.dead = true;
        run(DL_LIDAR_STL27L, 1900);
        hw.dead = false;
        run(DL_LIDAR_STL27L, 30);
    }
    CHECK(seen.n == 3);

    /* fails every 30 s: three more tries, then it stays off; a good minute in
     * between gives the tries back */
    for (int pause = 30000; pause <= 90000; pause += 60000) {
        board(false, 0);
        hw.type = DL_LIDAR_LD19;
        for (int i = 0; i < 12; i++) {
            run(DL_LIDAR_AUTO, (uint32_t)pause);
            hw.dead = true;
            run(DL_LIDAR_AUTO, 2500);
            hw.dead = false;
        }
        run(DL_LIDAR_AUTO, 20000);
        CHECK(S.failed == (pause == 30000) && S.on == (pause != 30000));
        CHECK(seen.n == (pause == 30000 ? 8u : 25u));
    }
}

/* Never while the servo's supply is overloaded, and not right after. */
static void test_waits_for_the_servo(void)
{
    board(false, 0); /* stalled from the beginning */
    hw.type = DL_LIDAR_STL27L;
    hw.servo_low = true;
    run(DL_LIDAR_STL27L, 60000);
    CHECK(!S.on && !S.failed && seen.n == 0);
    hw.servo_low = false;
    run(DL_LIDAR_STL27L, 1980);
    CHECK(!S.on);
    run(DL_LIDAR_STL27L, 20);
    CHECK(S.on);

    board(false, 0); /* during the pause before a retry; a pulse of 10 ms is enough */
    run(DL_LIDAR_STL27L, 11000);
    CHECK(!S.on && seen.n == 2);
    hw.servo_low = true;
    run(DL_LIDAR_STL27L, 10);
    hw.servo_low = false;
    run(DL_LIDAR_STL27L, 2000);
    CHECK(S.on && SWITCHED(2000, 7000, 13000));

    /* the servo stalls while the LiDAR is running: the drone keeps its eyes */
    board(false, 0);
    hw.type = DL_LIDAR_STL27L;
    run(DL_LIDAR_STL27L, 10000);
    hw.servo_low = true;
    run(DL_LIDAR_STL27L, 30000);
    CHECK(S.on && S.running && SWITCHED(2000));
}

/* The XIAO prototype has no switch: it can only listen, but it never stops. */
static void test_without_switch(void)
{
    board(true, 0);
    hw.servo_low = true;
    run(DL_LIDAR_AUTO, 19990);
    CHECK(S.on && !S.failed);
    run(DL_LIDAR_AUTO, 40000);
    CHECK(S.on && S.failed && SWITCHED(0));
    hw.type = DL_LIDAR_LD19; /* plugged in later */
    run(DL_LIDAR_AUTO, 1100);
    CHECK(S.on && !S.failed && S.running && S.listen == DL_LIDAR_LD19);
    run(DL_LIDAR_NONE, 10);
    CHECK(!S.on);
}

/* A burst that looks like a few packets at the wrong data rate decides nothing. */
static void test_chance_packets(void)
{
    board(false, 0);
    uint32_t packets = 0;
    for (; now < 6900; now += TICK) {
        packets += now % 100 == 0 && now > 2000 ? 1 : 0; /* five per half second */
        if (dl_lidar_supply(&S, DL_LIDAR_AUTO, packets, false, now)) {
            packets = 0;
        }
        CHECK(!S.running);
    }
    CHECK(S.on);
}

/* Anything can happen at any time; tick() checks the rules. */
static void test_random(void)
{
    unsigned given_up = 0;
    unsigned fine = 0;
    for (uint32_t seed = 1; seed <= 400; seed++) {
        rnd_seed(seed);
        board(false, rnd());
        hw.type = (uint8_t)(rnd_below(4) == 0 ? 0 : 2 + rnd_below(2));
        hw.spin_ms = 500 + rnd_below(3000);
        uint8_t configured = (uint8_t)(rnd_below(2) ? DL_LIDAR_AUTO : hw.type);
        for (int i = 0; i < 40; i++) {
            hw.dead = rnd_below(4) == 0;
            hw.servo_low = rnd_below(5) == 0;
            run(configured, TICK * (1 + rnd_below(rnd_below(2) ? 50 : 3000)));
        }
        hw.dead = false;
        hw.servo_low = false;
        run(configured, 30000);
        if (S.failed) {
            CHECK(!S.on);
            given_up++;
        } else if (hw.type != DL_LIDAR_NONE) {
            CHECK(S.on && S.running); /* a working LiDAR always comes back */
            fine++;
        }
    }
    CHECK(given_up > 50 && fine > 50);
    printf("  random runs: %u gave up, %u running at the end\n", given_up, fine);
}

/* ---- the servo ------------------------------------------------------------------- */

static void test_servo_watch(void)
{
    dl_servo_watch_t w;
    memset(&w, 0, sizeof(w));
    uint32_t t = 0xFFFFFF00u; /* wraps during the test */
    for (int i = 0; i < 100; i++, t += TICK) {
        CHECK(!dl_servo_watch(&w, false, t) && !w.fault && w.count == 0);
    }
    /* one pulse, seen once: a new fault, visible for two seconds */
    CHECK(dl_servo_watch(&w, true, t) && w.fault && w.count == 1);
    for (uint32_t a = TICK; a < 2000; a += TICK) {
        CHECK(!dl_servo_watch(&w, false, t + a) && w.fault && w.count == 1);
    }
    CHECK(!dl_servo_watch(&w, false, t + 2000) && !w.fault && w.count == 1);
    /* held: one fault however long; the two seconds start when it ends */
    t += 5000;
    CHECK(dl_servo_watch(&w, true, t));
    for (uint32_t a = TICK; a < 60000; a += TICK) {
        CHECK(!dl_servo_watch(&w, true, t + a) && w.fault && w.count == 2);
    }
    CHECK(!dl_servo_watch(&w, false, t + 61000) && w.fault);
    CHECK(!dl_servo_watch(&w, false, t + 62000) && !w.fault);
    /* the switch goes on and off because it is hot: one fault, every pulse counted */
    t += 100000;
    for (unsigned i = 0; i < 70000; i++) {
        CHECK(dl_servo_watch(&w, true, t) == (i == 0));
        (void)dl_servo_watch(&w, false, t + 100);
        CHECK(w.fault && w.count == (i + 3 < 65535 ? i + 3 : 65535));
        t += 200;
    }
}

int main(void)
{
    test_healthy();
    test_never_answers();
    test_falls_silent();
    test_waits_for_the_servo();
    test_without_switch();
    test_chance_packets();
    test_random();
    test_servo_watch();
    return test_result("test_power");
}
