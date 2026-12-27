#include "doctest.h"

#include "rig.hpp"
#include "tracker.hpp"

using namespace dragon;

static CameraPose pose(Vec3 pos, double az, double el, double roll = 0) {
    CameraPose c;
    c.pos = pos;
    c.az = az, c.el = el, c.roll = roll;
    c.set_axes();
    return c;
}

static Tracker tracker() {
    Tracker t;
    t.configure(dr_default_config());
    return t;
}

// Camera at `height` above the feet, looking at a person `distance` away in direction `az`.
struct Scene {
    CameraPose cam;
    Person person;
    Scene(double distance, double height, double az = 0.7, double roll = 0) {
        person.pos = {distance * std::cos(az), distance * std::sin(az), 0};
        const Vec3 at{0, 0, -height}, d = person.pos - Vec3{0, 0, 0.9} - at;
        cam = pose(at, az, std::max(elevation_of(d), deg(-88)), roll);
    }
    dr_detection see() const { return look({cam.pos, cam.az, cam.el, cam.roll}, person); }
};

TEST_CASE("the first estimate is exact for an exact box") {
    const Tracker t = tracker();
    for (double height : {0.0, 1.0, 2.5, 6.0, 15.0})
        for (double distance : {3.5, 8.0, 20.0, 45.0})
            for (double roll : {0.0, 0.3}) {
                const Scene s(distance, height, 0.7, roll);
                if (s.cam.el < deg(-60)) continue;
                Track k{};
                REQUIRE(t.start(k, Tracker::measure(s.see()), s.cam, 0, 0));
                CHECK(std::hypot(k.x[0], k.x[1]) == doctest::Approx(distance).epsilon(roll > 0 ? 0.03 : 0.015));
                CHECK(std::fabs(k.x[2]) < 0.01 * distance + 0.05);
            }
}

TEST_CASE("the Jacobian matches finite differences") {
    const Tracker t = tracker();
    Rng rng(4);
    int rows = 0;
    for (int i = 0; i < 3000; ++i) {
        const Scene s(rng.uniform(3, 40), rng.uniform(0.5, 20), rng.uniform(-3, 3), rng.uniform(-0.4, 0.4));
        if (s.cam.el < deg(-59)) continue;
        Track k{};
        dr_detection d = s.see();
        d.range_m = norm(s.person.pos - Vec3{0, 0, 0.875} - s.cam.pos) - 0.12;
        d.range_sigma_m = 0.1;
        const Measurement z = Tracker::measure(d);
        REQUIRE(t.start(k, z, s.cam, 0, 0));
        k.x[6] = rng.uniform(-0.1, 0.1);
        Innovation a{}, b{}, c{};
        REQUIRE(t.innovate(k, z, s.cam, a));
        const double h = 1e-5;
        for (int col = 0; col < 4; ++col) {
            Track up = k, down = k;
            up.x[col < 3 ? col : 6] += h;
            down.x[col < 3 ? col : 6] -= h;
            REQUIRE(t.innovate(up, z, s.cam, b));
            REQUIRE(t.innovate(down, z, s.cam, c));
            if (a.use != b.use || a.use != c.use) continue;
            for (int r = 0; r < a.n; ++r, ++rows) {
                const double numeric = -(b.nu[r] - c.nu[r]) / (2 * h);
                const double size = std::fabs(a.H[r][0]) + std::fabs(a.H[r][1]) + std::fabs(a.H[r][2]) + std::fabs(a.H[r][3]);
                // The rows leave out how the direction to the toes turns with the position.
                CHECK(std::fabs(a.H[r][col] - numeric) < 0.06 * size + 1e-6);
            }
        }
    }
    CHECK(rows > 20000);
}

TEST_CASE("prediction does not depend on the step size") {
    const Tracker t = tracker();
    for (bool coasting : {false, true}) {
        Track a{};
        for (int i = 0; i < kStates; ++i) a.P[i][i] = 0.1 * (i + 1);
        a.x[3] = 1.2, a.x[4] = -0.4, a.x[5] = 0.2;
        a.pace = {1.2, -0.4};
        a.last_seen = coasting ? -10 : 10;
        Track b = a;
        t.predict(a, 0.5);
        for (int i = 1; i <= 50; ++i) t.predict(b, 0.01 * i);
        for (int i = 0; i < 6; ++i) {
            CHECK(a.x[i] == doctest::Approx(b.x[i]).epsilon(coasting ? 0.03 : 1e-6));
            for (int j = 0; j < 6; ++j) CHECK(a.P[i][j] == doctest::Approx(b.P[i][j]).epsilon(coasting ? 0.05 : 1e-6));
        }
    }
}

// Follows a walker with a hovering camera.  Returns the relative error of the distance, averaged over the last half.
static double range_error(Rng& rng, double distance, double height, double body, Vec3 walk, double noise, double* sigmas = nullptr) {
    Tracker t = tracker();
    Scene s(distance, height);
    s.person.height = body;
    double sum = 0, share = 0;
    int n = 0;
    for (int i = 0; i < 300; ++i) {
        const double time = 0.05 * i;
        const Vec3 at = s.person.pos;
        const double near = std::hypot(at.x, at.y);
        if (near < 2.5) walk = (norm(walk) / near) * Vec3{at.x, at.y, 0};    // the drone never lets a person come closer
        s.person.pos = at + 0.05 * walk;
        const Vec3 d = s.person.pos - Vec3{0, 0, 0.9} - s.cam.pos;
        s.cam = pose(s.cam.pos, std::atan2(d.y, d.x), std::max(elevation_of(d), deg(-88)));
        const dr_detection det = noisy(s.see(), rng, noise);
        if (i == 0) REQUIRE(t.lock(time, s.cam, 0, &det, 1, 0) == 0);
        else CHECK(t.frame(time, s.cam, 0, &det, 1) == 0);
        if (i < 150) continue;
        const Track k = t.predicted(time);
        const double truth = std::hypot(s.person.pos.x, s.person.pos.y), e = std::hypot(k.x[0], k.x[1]) - truth;
        const Vec2 out{k.x[0] / truth, k.x[1] / truth};
        const double var = sq(out.x) * k.P[0][0] + 2 * out.x * out.y * k.P[0][1] + sq(out.y) * k.P[1][1];
        sum += e / truth;
        share += e * e / var;
        ++n;
        for (int r = 0; r < kStates; ++r) {
            CHECK(k.P[r][r] > 0);
            for (int c = 0; c < r; ++c) CHECK(std::fabs(k.P[r][c]) <= std::sqrt(k.P[r][r] * k.P[c][c]) * (1 + 1e-9));
        }
    }
    if (sigmas) *sigmas = share / n;
    return sum / n;
}

TEST_CASE("range is accurate from the horizon to steep look-down") {
    Rng rng(5);
    for (double el : {2.0, 10.0, 20.0, 30.0, 45.0, 58.0, 70.0, 80.0}) {
        double worst = 0;
        for (int run = 0; run < 10; ++run) {
            const double range = 10, distance = range * std::cos(deg(el)), height = range * std::sin(deg(el)) + 0.9;
            worst = std::max(worst, std::fabs(range_error(rng, distance, height, 1.75, {0, 0, 0}, 0.02)) * distance / range);
        }
        INFO("looking down ", el, " deg, error in shares of the range ", worst);
        CHECK(worst < 0.05);
    }
}

// A vehicle that keeps its place beside somebody who stands while its own position wanders, as that of a GPS receiver does, thinks that it
// moves.  Their bearing does not change with it, which once looked as if they were ever further away.
TEST_CASE("somebody who stands beside a vehicle whose position wanders keeps their distance") {
    Rng rng(9);
    for (double distance : {1.8, 2.5, 5.0, 12.0}) {
        double worst = 0, sum = 0;
        int missed = 0;
        for (int run = 0; run < 20; ++run) {
            Tracker t = tracker();
            Scene s(distance, distance < 3 ? 2.6 : 6.0);
            s.person.height = 1.75 * (1 + 0.05 * (run % 3 - 1));
            Vec3 error{}, wander{};
            for (int i = 0; i < 14 * 45; ++i) {
                const double time = i / 14.0;
                for (double* v : {&wander.x, &wander.y}) *v += rng.gauss(0.06 * std::sqrt(2 / (14 * 20.0))) - *v / (14 * 20.0);
                error = error + (1 / 14.0) * wander;
                CameraPose cam = s.cam;
                cam.pos = s.cam.pos + error;
                const dr_detection det = noisy(s.see(), rng, 0.025);
                if (i == 0) REQUIRE(t.lock(time, cam, 0, &det, 1, 0) == 0);
                else missed += t.frame(time, cam, 0, &det, 1) != 0;
                const Track k = t.predicted(time);
                const double wrong = std::hypot(k.x[0] - cam.pos.x, k.x[1] - cam.pos.y) / distance - 1;
                if (time < 10) continue;
                worst = std::max(worst, std::fabs(wrong));
                sum += wrong / (20 * 14 * 35);
            }
        }
        MESSAGE(distance, " m away: wrong by ", 100 * worst, " % at most, ", 100 * sum, " % on average, missed in ", missed, " pictures");
        CHECK(worst < 0.25);
        CHECK(missed == 0);
    }
}

// The ceiling counts from the ground at their feet, and from steeply above the height of their feet is a guess.
TEST_CASE("the ground at the feet of somebody seen steeply from above does not rise") {
    Rng rng(10);
    double worst = 0, feet = 0;
    for (int run = 0; run < 40; ++run) {
        Tracker t = tracker();
        Scene s(4, 16);
        s.person.height = 1.75 * (1 + 0.05 * (run % 3 - 1));
        const double crooked = rng.gauss(deg(0.5));     // the camera's elevation
        for (int i = 0; i < 14 * 70; ++i) {             // it drifts away from them, from 75 to 62 degrees
            const double time = i / 14.0;
            const Scene now(4 + 0.06 * time, 16);
            Scene seen = now;
            seen.person.height = s.person.height;
            CameraPose cam = seen.cam;
            cam.el += crooked;
            const dr_detection det = noisy(seen.see(), rng, 0.025);
            if (i == 0) REQUIRE(t.lock(time, cam, 0, &det, 1, 0) == 0);
            else t.frame(time, cam, 0, &det, 1);
            worst = std::max(worst, -t.level());
            feet = std::max(feet, -t.predicted(time).x[2]);
        }
    }
    MESSAGE("the level rose by ", worst, " m, the feet by ", feet, " m");
    CHECK(worst < 0.05);
}

TEST_CASE("errors agree with the reported uncertainty") {
    Rng rng(6);
    double squares = 0;
    int outside = 0;
    constexpr int kRuns = 200;
    for (int run = 0; run < kRuns; ++run) {
        const double a = rng.uniform(-kPi, kPi), v = rng.uniform(0, 1.6);
        double s = 0;
        // Body heights spread as much as subject_height_sigma says.
        range_error(rng, rng.uniform(5, 15), rng.uniform(1.5, 5), 1.75 * (1 + rng.gauss(0.06)), {v * std::cos(a), v * std::sin(a), 0}, 0.025, &s);
        squares += s;
        outside += s > 4;
    }
    const double ratio = std::sqrt(squares / kRuns);
    INFO("rms error / sigma ", ratio, ", runs beyond 2 sigma ", outside);
    CHECK(ratio > 0.5);
    CHECK(ratio < 1.3);
    CHECK(outside < 0.12 * kRuns);
}

TEST_CASE("a measured range corrects a wrong body height") {
    Tracker t = tracker();
    Scene s(4, 1.5);
    s.person.height = 1.95;  // 11 % taller than configured
    for (int i = 0; i < 200; ++i) {
        dr_detection d = s.see();
        d.range_m = norm(s.person.pos - Vec3{0, 0, 0.975} - s.cam.pos) - 0.12;
        d.range_sigma_m = 0.05;
        if (i == 0) REQUIRE(t.lock(0, s.cam, 0, &d, 1, 0) == 0);
        else REQUIRE(t.frame(0.05 * i, s.cam, 0, &d, 1) == 0);
    }
    CHECK(t.body_height(t.predicted(10)) == doctest::Approx(1.95).epsilon(0.03));
    // Beyond the reach of the sensor the learned height keeps the distance right.
    for (int i = 200; i < 320; ++i) {
        Scene now(4 + 0.0666 * (i - 199), 1.5 + 0.0125 * (i - 199));
        now.person.height = 1.95;
        const dr_detection d = now.see();
        REQUIRE(t.frame(0.05 * i, now.cam, 0, &d, 1) == 0);
    }
    const Track k = t.predicted(16);
    CHECK(std::hypot(k.x[0], k.x[1]) == doctest::Approx(12).epsilon(0.04));
}

TEST_CASE("sitting down, standing up and raised arms do not change the distance") {
    Rng rng(7);
    for (double posture : {0.72, 0.58, 1.26}) {
        Tracker t = tracker();
        Scene s(6, 2);
        for (int i = 0; i < 500; ++i) {
            const double time = 0.05 * i;
            const double into = clamp((time - 5) / 1.0, 0, 1) - clamp((time - 15) / 1.0, 0, 1);
            s.person.height = 1.75 * (1 + into * (posture - 1));
            const dr_detection d = noisy(s.see(), rng, 0.015);
            if (i == 0) REQUIRE(t.lock(0, s.cam, 0, &d, 1, 0) == 0);
            else REQUIRE(t.frame(time, s.cam, 0, &d, 1) == 0);
            const Track k = t.predicted(time);
            INFO("posture ", posture, " at ", time, " s");
            if (time > 2) CHECK(std::hypot(k.x[0], k.x[1]) == doctest::Approx(6).epsilon(0.12));
            if (time > 9 && time < 15) CHECK(t.body_height(k) == doctest::Approx(1.75 * posture).epsilon(0.08));
        }
    }
}

TEST_CASE("cut boxes") {
    const Tracker t = tracker();
    const Scene s(5, 2);
    const dr_detection full = s.see();
    const auto distance = [&](dr_detection d) {
        Track k{};
        REQUIRE(t.start(k, Tracker::measure(d), s.cam, 0, 0));
        return std::hypot(k.x[0], k.x[1]);
    };
    dr_detection d = full;
    d.yn_min = 0.4 * full.yn_min + 0.6 * full.yn_max, d.truncated = 2;      // only the legs are visible
    CHECK(distance(d) == doctest::Approx(5).epsilon(0.05));
    d = full;
    d.yn_max = 0.5 * (full.yn_min + full.yn_max), d.truncated = 8;          // only the upper body
    CHECK(distance(d) > 2.5);
    CHECK(distance(d) < 9);
    d.truncated = 10;                                                       // neither head nor feet
    CHECK(distance(d) < 9);
    d = full;
    const double right = full.xn_max;
    d.xn_min = 0.5 * (full.xn_min + full.xn_max), d.truncated = 1;          // left half is outside the frame
    CHECK(Tracker::measure(d).u == doctest::Approx(right - 0.17 * (full.yn_max - full.yn_min)));
    d.range_m = 4.2, d.truncated = 15;
    CHECK(distance(d) == doctest::Approx(4.2).epsilon(0.1));

    // A track goes on with one edge.
    Tracker f = tracker();
    REQUIRE(f.lock(0, s.cam, 0, &full, 1, 0) == 0);
    for (int i = 1; i < 200; ++i) {
        d = full;
        if (i > 40) d.yn_max = 0.7 * full.yn_max + 0.3 * full.yn_min, d.truncated = 8;
        REQUIRE(f.frame(0.05 * i, s.cam, 0, &d, 1) == 0);
    }
    const Track k = f.predicted(10);
    CHECK(std::hypot(k.x[0], k.x[1]) == doctest::Approx(5).epsilon(0.05));
}

TEST_CASE("somebody whose feet are cut off on a hillside is not taken for far away") {
    const double edge = std::tan(deg(22));                  // of the frame
    for (double lower : {0.0, 1.4, 2.5})                    // the ground below the vehicle, against the person's feet
        for (double distance : {3.5, 4.6, 8.0}) {
            INFO(distance, " m away, the ground below the vehicle is ", lower, " m lower");
            Scene s(distance, 2.5);
            const CameraPose ahead = s.cam;
            s.cam = pose(ahead.pos, ahead.az, elevation_of(s.person.pos - ahead.pos) + deg(24));    // the feet are 2 deg outside
            dr_detection d = s.see();
            REQUIRE(d.yn_max > edge);
            d.yn_max = edge, d.truncated = 8;
            Tracker t = tracker();
            const auto error = [&](double time) { const Track k = t.predicted(time); return std::hypot(k.x[0], k.x[1]) / distance - 1; };
            REQUIRE(t.lock(0, s.cam, lower, &d, 1, 0) == 0);
            CHECK(std::fabs(error(0)) < 0.4);
            for (int i = 1; i < 20; ++i) REQUIRE(t.frame(0.05 * i, s.cam, lower, &d, 1) == 0);
            CHECK(std::fabs(error(1)) < 0.35);
            s.cam = ahead;                                  // the cradle has turned
            d = s.see();
            for (int i = 20; i < 40; ++i) REQUIRE(t.frame(0.05 * i, s.cam, lower, &d, 1) == 0);
            CHECK(std::fabs(error(2)) < 0.12);
        }

    // An edge of the frame counts only when it contradicts the prediction: a person who is known to be near stays there.
    const Scene s(5, 2);
    dr_detection d = s.see();
    Tracker t = tracker();
    REQUIRE(t.lock(0, s.cam, 0, &d, 1, 0) == 0);
    Scene nearer(2.8, 2);
    nearer.cam = s.cam;
    d = nearer.see();
    REQUIRE(d.yn_max > edge);
    d.yn_max = edge, d.truncated = 8;
    for (int i = 1; i < 40; ++i) t.frame(0.05 * i, s.cam, 0, &d, 1);
    const Track k = t.predicted(2);
    CHECK(std::hypot(k.x[0], k.x[1]) < 3.6);
}

TEST_CASE("from high above, the size of the box still says how far away somebody is") {
    const double edge = std::tan(deg(22));
    Rng rng(9);
    for (double down : {50.0, 58.0, 62.0, 68.0})
        for (double sinks : {0.0, 0.25})                    // m/s and metre of its height, for a second and a half
            for (double line : {7.0, 18.0}) {
                INFO(down, " deg down, ", line, " m away, the vehicle sinks with ", sinks);
                const double height = line * std::sin(deg(down)), lower = line / 3;     // the ground is thought to be lower than it is
                Scene s(line * std::cos(deg(down)), height);
                const CameraPose straight = s.cam;
                s.cam = pose(straight.pos, straight.az, straight.el + deg(20));         // and at first the frame cuts the feet off
                dr_detection d = s.see();
                d.yn_max = std::min(d.yn_max, edge), d.truncated = 8;
                Tracker t = tracker();
                REQUIRE(t.lock(0, s.cam, lower, &d, 1, 0) == 0);
                for (int i = 2; i < 200; ++i) {
                    const Vec3 at = straight.pos + Vec3{0, 0, sinks * height * clamp(0.05 * i - 1, 0, 1.5)};
                    s.cam = pose(at, straight.az, elevation_of(s.person.pos - Vec3{0, 0, 0.9} - at));
                    d = noisy(s.see(), rng, 0.015);
                    REQUIRE(t.frame(0.05 * i, s.cam, lower, &d, 1) == 0);
                }
                CHECK(norm(t.predicted(10).pos() - s.person.pos) < 0.1 * line);
            }
}

TEST_CASE("useless boxes are refused") {
    const dr_detection good = Scene(5, 2).see();
    CHECK(Tracker::measure(good).ok);
    for (double bad : {kNaN, kInf, -kInf, 1e9})
        for (int field = 0; field < 4; ++field) {
            dr_detection d = good;
            (&d.xn_min)[field] = bad;
            CHECK_FALSE(Tracker::measure(d).ok);
        }
    CHECK_FALSE(Tracker::measure(box(0.1, 0.1, 0.05, 0.3)).ok);
    CHECK_FALSE(Tracker::measure(box(0, 0, 0, 0)).ok);
    dr_detection d = good;
    d.confidence = kNaN, d.appearance = kInf, d.range_m = -1;
    const Measurement z = Tracker::measure(d);
    CHECK(z.ok);
    CHECK(z.confidence == 0.5);
    CHECK(std::isnan(z.appearance));
    CHECK(std::isnan(z.range));
}

// --------------------------------------------------------------------------------------------- closed loop

TEST_CASE("status follows the time since the subject was seen") {
    Loop l({0, 0, -2});
    l.noise = 0.01;
    l.add({{6, 0, 0}});
    l.face(0);
    l.run(1);
    CHECK(l.subject.status == DR_TRACK_IDLE);
    REQUIRE(l.lock(0));
    l.run(2);
    CHECK(l.subject.status == DR_TRACK_TRACKING);
    CHECK(l.subject.time_since_seen < 0.06);
    l.hidden[0] = true;
    double at[5] = {};
    const double start = l.t;
    for (int i = 0; i < 1500; ++i) {
        l.tick();
        if (at[l.subject.status] == 0) at[l.subject.status] = l.t - start;
    }
    CHECK(at[DR_TRACK_COASTING] == doctest::Approx(0.5).epsilon(0.2));
    CHECK(at[DR_TRACK_SEARCHING] == doctest::Approx(l.cfg.coast_time).epsilon(0.05));
    CHECK(at[DR_TRACK_LOST] == doctest::Approx(l.cfg.lost_time).epsilon(0.02));
    l.hidden[0] = false;    // LOST does not end by itself
    l.run(3);
    CHECK(l.subject.status == DR_TRACK_LOST);
    l.face(0);
    REQUIRE(l.lock(0));
    l.run(0.1);
    CHECK(l.subject.status == DR_TRACK_TRACKING);
    CHECK(dr_core_lock(l.core, l.t, nullptr, 0, -1) == -1);
    l.run(0.1);
    CHECK(l.subject.status == DR_TRACK_IDLE);
}

TEST_CASE("an unseen subject comes back") {
    for (double gone : {0.8, 3.0, 8.0}) {
        Loop l({0, 0, -2});
        l.noise = 0.01;
        l.add({{6, 0, 0}, {0, 0.3, 0}});
        l.face(0);
        REQUIRE(l.lock(0));
        l.run(4);
        l.hidden[0] = true;
        l.run(gone);
        l.hidden[0] = false;
        const double start = l.t;
        while (l.seen != 0 && l.t < start + 8) l.tick();
        INFO("hidden for ", gone, " s, back after ", l.t - start);
        CHECK(l.t - start < (gone < 2 ? 0.1 : 5));
        l.run(1);
        CHECK(l.subject.status == DR_TRACK_TRACKING);
        CHECK(std::hypot(l.subject.pos.x - l.people[0].pos.x, l.subject.pos.y - l.people[0].pos.y) < 0.8);
    }
}

TEST_CASE("nobody else is taken for a lost subject") {
    SUBCASE("a person who was next to the subject") {
        Loop l({0, 0, -2});
        l.add({{6, 0, 0}});
        l.add({{6.5, 1.2, 0}});
        l.face(0);
        REQUIRE(l.lock(0));
        l.run(3);
        l.hidden[0] = true;
        for (int i = 0; i < 1500; ++i) { l.tick(); CHECK(l.seen != 1); }
        CHECK(l.subject.status == DR_TRACK_LOST);
    }
    SUBCASE("a person who is too far away to be the subject") {
        Loop l({0, 0, -2});
        l.add({{6, 0, 0}});
        l.add({{45, 3, 0}});
        l.hidden[1] = true;
        l.face(0);
        REQUIRE(l.lock(0));
        l.run(3);
        l.hidden[0] = true, l.hidden[1] = false;
        for (int i = 0; i < 1000; ++i) { l.tick(); CHECK(l.seen != 1); }
    }
    SUBCASE("a person who looks different") {
        Loop l({0, 0, -2});
        l.add({{6, 0, 0}, {0, 0, 0}, 1.75, 0.9});
        l.add({{6.5, 1, 0}, {0, 0, 0}, 1.75, 0.2});
        l.hidden[1] = true;
        l.face(0);
        REQUIRE(l.lock(0));
        l.run(3);
        l.hidden[0] = true, l.hidden[1] = false;
        for (int i = 0; i < 1500; ++i) { l.tick(); CHECK(l.seen != 1); }
        CHECK(l.subject.status == DR_TRACK_LOST);
    }
}

TEST_CASE("the lock stays on the subject when somebody walks past") {
    int runs = 0;
    for (double depth : {-1.5, -0.8, 0.8, 1.5})        // in front of the subject, behind it
        for (double speed : {0.7, 1.2, 2.0})
            for (double distance : {5.0, 9.0})
                for (int seed = 0; seed < 5; ++seed, ++runs) {
                    Loop l({0, 0, -2.5});
                    l.rng = Rng(static_cast<unsigned long>(seed + 10));
                    l.noise = 0.02;
                    l.add({{distance, 0, 0}});
                    l.add({{distance + depth, -4, 0}, {0, speed, 0}, 1.7});
                    l.face(0);
                    REQUIRE(l.lock(0));
                    while (l.people[1].pos.y < 4) {
                        // The nearer one hides the other while they overlap.
                        const int front = depth < 0 ? 1 : 0;
                        const auto angle = [&](int i) { const Vec3 d = l.people[static_cast<size_t>(i)].pos - l.pos; return std::atan2(d.y, d.x); };
                        l.hidden[static_cast<size_t>(1 - front)] = std::fabs(wrap(angle(0) - angle(1))) < 0.3 / distance;
                        l.tick();
                    }
                    INFO("depth ", depth, " speed ", speed, " distance ", distance, " seed ", seed);
                    CHECK(l.seen == 0);
                    CHECK(std::hypot(l.subject.pos.x - distance, l.subject.pos.y) < 0.2 * distance);
                }
    CHECK(runs == 120);
}

TEST_CASE("appearance is a veto") {
    Loop l({0, 0, -2});
    l.add({{6, 0, 0}, {0, 0, 0}, 1.75, 0.9});
    l.face(0);
    REQUIRE(l.lock(0));
    l.run(1);
    CHECK(l.seen == 0);
    l.people[0].appearance = 0.1;
    l.run(0.2);
    CHECK(l.seen == -1);
}

TEST_CASE("a reset of the autopilot's position does not move the subject away") {
    Loop l({0, 0, -2});
    l.add({{6, 1, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    l.run(3);
    const Vec3 before = l.subject.pos - l.pos;
    l.pos = l.pos + Vec3{5, -3, 0};
    l.people[0].pos = l.people[0].pos + Vec3{5, -3, 0};     // the whole coordinate system moved
    l.run(0.1);
    CHECK(l.subject.status == DR_TRACK_TRACKING);
    CHECK(norm((l.subject.pos - l.pos) - before) < 0.1);
}

TEST_CASE("a range that settles after the lock is not taken for walking") {
    for (double first : {0.75, 1.3}) {      // the first boxes are too small or too large
        Loop l({0, 0, -2});
        l.add({{6, 0, 0}});
        l.face(0);
        l.people[0].height = 1.75 * first;
        REQUIRE(l.lock(0));
        for (int i = 0; i < 1000; ++i) {
            l.people[0].height = 1.75 * (l.t < 0.8 ? first + (1 - first) * l.t / 0.8 : 1.0);
            l.tick();
            if (i > 5) REQUIRE(std::fabs(wrap(l.subject.course - kPi)) < 0.05);     // still towards the vehicle
        }
        l.people[0].vel = {0.4, 0.9, 0};
        l.run(3);
        CHECK(std::fabs(wrap(l.subject.course - std::atan2(0.9, 0.4))) < deg(20));
    }
}

TEST_CASE("course follows the walk and freezes at a stop") {
    Loop l({0, 0, -3});
    l.noise = 0.01;
    l.add({{7, 0, 0}, {0.5, 1.1, 0}});
    l.face(0);
    REQUIRE(l.lock(0));
    l.run(6);
    CHECK(std::fabs(wrap(l.subject.course - std::atan2(1.1, 0.5))) < deg(12));
    l.people[0].vel = {0, 0, 0};
    l.run(1.5);
    const double frozen = l.subject.course;
    l.run(4);
    CHECK(std::fabs(wrap(l.subject.course - frozen)) < deg(5));
}
