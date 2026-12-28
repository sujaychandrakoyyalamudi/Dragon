#include "doctest.h"

#include "history.hpp"
#include "rig.hpp"

using namespace dragon;

static bool near(double a, double b, double eps = 1e-9) { return std::fabs(a - b) < eps; }

TEST_CASE("wrap stays in (-pi, pi] and keeps the angle") {
    for (int i = -50; i <= 50; ++i) {
        const double a = 0.37 * i, w = wrap(a);
        CHECK((w > -kPi && w <= kPi));
        CHECK(near(std::sin(w), std::sin(a)));
        CHECK(near(std::cos(w), std::cos(a)));
    }
    CHECK(wrap(-kPi) == doctest::Approx(kPi));
}

TEST_CASE("camera axes agree with rotation matrices") {
    Rng rng(1);
    for (int i = 0; i < 2000; ++i) {
        CameraPose c;
        c.az = rng.uniform(-kPi, kPi), c.el = rng.uniform(-1.55, 1.2), c.roll = rng.uniform(-1, 1);
        c.set_axes();
        const Mat3 r = camera_axes(c.az, c.el, c.roll);
        CHECK(norm(c.f - column(r, 0)) < 1e-12);
        CHECK(norm(c.r - column(r, 1)) < 1e-12);
        CHECK(norm(c.d - column(r, 2)) < 1e-12);
    }
}

TEST_CASE("cradle tilt and optical azimuth agree with the rotation of a banked airframe") {
    Rng rng(2);
    for (int i = 0; i < 5000; ++i) {
        const double roll = rng.uniform(-0.9, 0.9), pitch = rng.uniform(-0.9, 0.9), yaw = rng.uniform(-kPi, kPi), tilt = rng.uniform(-1.4, 0.7);
        const Mat3 camera = rot_z(yaw) * rot_y(pitch) * rot_x(roll) * rot_y(tilt);
        const Vec3 f = column(camera, 0);
        const double el = std::asin(-f.z), camera_roll = std::atan2(column(camera, 1).z, column(camera, 2).z);
        CHECK(near(wrap(camera_azimuth(roll, pitch, yaw, el, camera_roll) - std::atan2(f.y, f.x)), 0, 1e-6));
        const double a = std::sin(pitch), b = std::cos(pitch) * std::cos(roll);
        if (std::fabs(tilt + std::atan2(a, b)) > 1.5) continue;  // beyond the zenith or nadir there are two solutions
        CHECK(near(cradle_tilt(roll, pitch, el), tilt, 1e-7));
    }
}

TEST_CASE("a late vehicle attitude turns the derived azimuth of the camera by little") {
    Rng rng(3);
    double largest = 0, yaw_alone = 0;
    for (int i = 0; i < 5000; ++i) {
        const double roll = rng.uniform(deg(-20), deg(20)), pitch = rng.uniform(deg(-15), deg(15)), tilt = rng.uniform(deg(-65), 0);
        const Mat3 camera = rot_y(pitch) * rot_x(roll) * rot_y(tilt);
        const Vec3 f = column(camera, 0);
        const double el = std::asin(-f.z), camera_roll = std::atan2(column(camera, 1).z, column(camera, 2).z), late = deg(1.5);
        const double az = camera_azimuth(roll + (rng.below(2) ? late : -late), pitch + (rng.below(2) ? late : -late), 0, el, camera_roll);
        largest = std::max(largest, std::fabs(wrap(az - std::atan2(f.y, f.x))));
        yaw_alone = std::max(yaw_alone, std::fabs(std::atan2(f.y, f.x)));
    }
    CHECK(largest < deg(1.1));
    CHECK(yaw_alone > deg(30));
}

TEST_CASE("aiming puts the target where it was asked for") {
    Rng rng(3);
    for (int i = 0; i < 5000; ++i) {
        const double bearing = rng.uniform(-kPi, kPi), el = rng.uniform(deg(-60), deg(20)), fx = rng.uniform(-0.6, 0.6), fy = rng.uniform(-0.35, 0.35);
        const Aim aim = aim_for(bearing, el, fx, fy);
        if (std::sin(std::fabs(el)) * std::sqrt((1 + fx * fx + fy * fy) / (1 + fy * fy)) > 0.99) continue;  // cannot be done near the vertical
        const Mat3 r = camera_axes(aim.az, aim.el, 0);
        const Vec3 to{std::cos(el) * std::cos(bearing), std::cos(el) * std::sin(bearing), -std::sin(el)};
        const double z = dot(column(r, 0), to);
        CHECK(near(dot(column(r, 1), to) / z, fx, 1e-9));
        CHECK(near(dot(column(r, 2), to) / z, fy, 1e-9));
    }
}

TEST_CASE("braking speed always leaves room to stop") {
    for (double k : {0.3, 0.7, 2.0})
        for (double a : {0.5, 1.5}) {
            double last = 0;
            for (double e = 0; e < 60; e += 0.01) {
                const double v = braking_speed(e, k, a);
                CHECK(v >= last);
                CHECK(v <= k * e + 1e-12);
                CHECK(v * v / (2 * a) <= e + 1e-12);
                CHECK(braking_speed(-e, k, a) == -v);
                last = v;
            }
        }
}

TEST_CASE("a turn near 180 deg keeps its direction") {
    int direction = 0;
    CHECK(steady_turn(deg(178), direction) > 0);
    CHECK(steady_turn(deg(-178), direction) == doctest::Approx(deg(182)));  // noise flipped the sign
    CHECK(steady_turn(deg(80), direction) == doctest::Approx(deg(80)));
    CHECK(steady_turn(deg(-178), direction) < 0);
}

static dr_vehicle_state flying(double t, Vec3 v, double yaw, double agl = kNaN) { return {t, {v.x * t, v.y * t, -5 + v.z * t}, v, 0, 0, yaw, agl, 1, 1}; }

TEST_CASE("history interpolates, extrapolates a little and refuses the rest") {
    History h;
    dr_vehicle_state s{};
    CHECK_FALSE(h.vehicle_at(0, 0.5, s));
    const Vec3 v{2, -1, 0.5};
    for (int i = 0; i <= 100; ++i) h.add_vehicle(flying(0.04 * i, v, wrap(3.0 + 0.04 * i)));  // yaw passes +-180 deg
    for (double t : {0.013, 0.5, 1.111, 3.99, 4.0, 4.15}) {
        REQUIRE(h.vehicle_at(t, 0.2, s));
        CHECK(near(s.pos.x, v.x * t, 1e-9));
        CHECK(near(s.pos.z, -5 + v.z * t, 1e-9));
        CHECK(near(wrap(s.yaw - 3.0 - t), 0, 1e-9));
        CHECK(s.t == t);
    }
    CHECK_FALSE(h.vehicle_at(4.25, 0.2, s));
    CHECK(h.vehicle_at(4.45, 0.5, s));
    CHECK(near(s.pos.x, v.x * 4.2, 1e-9));  // moves on for 0.2 s at most
    CHECK_FALSE(h.vehicle_at(-0.3, 0.2, s));
    for (double late : {3.0, 1.0}) {        // ignored, however late: a caller that starts its clock again shows that by its steps
        h.add_vehicle(flying(late, v, 0));
        CHECK(h.newest_vehicle().t == doctest::Approx(4.0));
    }
    // A stamp ahead of the time does not keep out the samples that follow.
    h.add_vehicle(flying(4.3, v, 0), kNaN, 4.1);
    CHECK(h.newest_vehicle().t == 4.3);
    h.add_vehicle(flying(4.04, v, 0), kNaN, 4.14);
    CHECK(h.newest_vehicle().t == 4.04);
    CHECK(h.vehicle_at(2.0, 0.2, s));
}

TEST_CASE("history keeps the last ten seconds of a 25 Hz stream") {
    History h;
    dr_vehicle_state s{};
    for (int i = 0; i <= 5000; ++i) h.add_vehicle(flying(0.04 * i, {1, 0, 0}, 0));
    REQUIRE(h.vehicle_at(190.01, 0.2, s));
    CHECK(near(s.pos.x, 190.01, 1e-9));
    CHECK_FALSE(h.vehicle_at(180, 0.2, s));
}

TEST_CASE("the slope of the ground follows from altitude and rangefinder") {
    for (double rise : {-0.8, 0.0, 0.5, 1.2}) {
        History h;
        for (int i = 0; i < 50; ++i) {
            const double t = 0.04 * i, up = 0.4 * t;            // climbing at 0.4 m/s over rising ground
            h.add_vehicle(flying(t, {1, 0, -0.4}, 0, 5 + up - rise * t));
        }
        dr_vehicle_state last = h.newest_vehicle();
        CHECK(-last.pos.z - last.agl == doctest::Approx(rise * last.t));
        CHECK(h.terrain_rate() == doctest::Approx(rise).epsilon(0.001));
    }
    History unknown;
    for (int i = 0; i < 50; ++i) unknown.add_vehicle(flying(0.04 * i, {1, 0, 0}, 0));
    CHECK(unknown.terrain_rate() == 0);
}

namespace {
// A vehicle over some ground, with a rangefinder that says what the test wants.
struct Over {
    History h;
    double t = 0, up = 3, x = 0, feet = 0;      // feet: height of the person's
    int doubts = 0;
    // Flies on for a while; reading(up, x, t) in m.
    template <class F>
    void fly(double seconds, double climb, double speed, F&& reading) {
        for (int i = 0; i < seconds * 25; ++i) {
            t += 0.04, up += 0.04 * climb, x += 0.04 * speed;
            h.add_vehicle({t, {x, 0, -up}, {speed, 0, -climb}, 0, 0, 0, reading(up, x, t), 1, 1}, -feet);
            doubts += h.doubt_begins();
        }
    }
    double agl() const { return h.newest_vehicle().agl; }
    double ground() const { return -h.ground(); }
};
}  // namespace

TEST_CASE("a rangefinder is believed as long as its reading goes with the vehicle") {
    const auto flat = [](double up, double, double) { return up; };
    SUBCASE("one that is stuck is doubted when the vehicle rises or sinks, and believed again when it follows") {
        for (double climb : {0.5, -0.5}) {
            for (double stuck : {3.0, 0.3}) {
                Over o;
                o.fly(3, 0, 0, flat);
                CHECK(o.agl() == doctest::Approx(3));
                o.fly(20, 0, 0, [&](double, double, double) { return stuck; });
                CHECK(o.doubts == 0);                       // standing still nobody can tell ...
                CHECK(o.h.below() == stuck);
                CHECK(o.ground() == doctest::Approx(0));    // ... but that the ground has risen by 2.7 m is not believed
                CHECK(std::isfinite(o.agl()) == (stuck == 3.0));
                o.fly(3, climb, 0, [&](double, double, double) { return stuck; });
                CHECK(o.doubts == 1);
                CHECK(std::isnan(o.h.below()));
                CHECK(std::isnan(o.h.ground()));
                o.fly(5, -climb, 0, [&](double, double, double) { return stuck; });
                CHECK(o.doubts == 1);
                CHECK(std::isnan(o.h.below()));
                o.fly(2.5, climb, 0, flat);
                CHECK(o.agl() == doctest::Approx(o.up));
                CHECK(o.ground() == doctest::Approx(0));
                CHECK(o.doubts == 1);
            }
        }
    }
    SUBCASE("neither noise nor the 10 Hz of the message make it doubtful, whatever the vehicle does") {
        Rng rng(5);
        Over o;
        double held = 3, due = 0;
        for (int i = 0; i < 400; ++i)
            o.fly(rng.uniform(0.2, 2), clamp(rng.uniform(-2.5, 2.5), (1.2 - o.up) / 2, (8 - o.up) / 2), rng.uniform(-3, 3), [&](double up, double, double t) {
                if (t >= due) held = up + rng.gauss(0.03), due = t + 0.1;
                return held;
            });
        CHECK(o.doubts == 0);
        CHECK(std::fabs(o.ground()) < 0.5);
    }
    SUBCASE("a hedge, a car, a table are below, but they are not the ground") {
        Over o;
        o.fly(2, 0, 2, flat);
        o.fly(1, 0, 2, [](double up, double, double) { return up - 1.6; });
        CHECK(o.h.below() == doctest::Approx(1.4));
        CHECK(std::isnan(o.agl()));
        CHECK(o.ground() == doctest::Approx(0));
        CHECK(o.h.terrain_rate() == 0);
        o.fly(1, 0.6, 2, [](double up, double, double) { return up - 1.6; });      // it rises to keep its clearance: the reading follows
        CHECK(o.doubts == 0);
        o.fly(2, 0, 2, flat);
        CHECK(o.agl() == doctest::Approx(o.up));
    }
    SUBCASE("on a hillside the ground rises with the person's feet") {
        for (double slope : {0.3, -0.3}) {
            Over o;
            for (int i = 0; i < 40; ++i) {
                o.feet = slope * (o.x + 1);
                o.fly(1, 1.5 * slope, 1.5, [&](double up, double x, double) { return up - slope * x; });
                CHECK(o.agl() == doctest::Approx(3).epsilon(0.01));
            }
            CHECK(o.doubts == 0);
            CHECK(o.ground() == doctest::Approx(slope * o.x));
        }
    }
}

TEST_CASE("a jump of the autopilot's estimate moves the history along") {
    History h;
    for (int i = 0; i <= 50; ++i) h.add_vehicle(flying(0.04 * i, {2, 0, 0}, 0.3));
    dr_vehicle_state s = flying(2.04, {2, 0, 0}, 0.3);
    Vec3 pivot{}, shift{};
    double turn = 0;
    CHECK_FALSE(h.absorb_reset(s, pivot, shift, turn));
    s.pos = s.pos + Vec3{3, -4, 0};
    s.yaw += 0.5;
    REQUIRE(h.absorb_reset(s, pivot, shift, turn));
    CHECK(near(shift.x, 3));
    CHECK(near(shift.y, -4));
    CHECK(near(turn, 0.5));
    dr_vehicle_state old{};
    REQUIRE(h.vehicle_at(1.0, 0.2, old));
    CHECK(near(old.pos.y, -4));
    CHECK(near(old.yaw, 0.8));
}
