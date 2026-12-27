#include "tracker.hpp"

#include <limits>

namespace dragon {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kCoastDecay = 2.0;       // s, velocity of an unseen subject dies out

// Motion.  Tuned with sim/, see REVIEW.md.
constexpr double kPaceTime = 1.0;         // s, average of the velocity that tells walking from standing
constexpr double kStill = 0.5;            // m/s, slower than this is standing
constexpr double kVerticalSigma = 0.3;    // m/s change of vertical velocity in one second at 1 m/s walking speed
constexpr double kVerticalRest = 0.05;    // the same for a person who stands: only the vehicle's altitude estimate drifts
constexpr double kVerticalDecay = 4.0;    // s, how long a slope lasts for a walking person
constexpr double kBoost = 3.0;            // extra acceleration noise, relative, while the person changes speed
constexpr double kTrendTime = 0.25;       // s, average of the innovations that shows this

// Box.
constexpr double kStride = 0.16;          // m per m/s: mean distance of the leading foot ahead of the body
constexpr double kEdgeSigma = 0.0025;     // tangent units, about one pixel of a 640 pixel wide detector input
constexpr double kHeadShare = 0.3;        // noise of the head edge, as a share of the noise of the whole height
constexpr double kFeetShare = 0.6;        // the same for the feet edge
constexpr double kSizeMemory = 1.0;       // s, errors of the box height persist this long (clothes, light, detector)
constexpr double kStepMemory = 0.3;       // s, the same for the feet edge (steps)
constexpr double kTimingSigma = 0.02;     // s, jitter between video and telemetry time stamps
constexpr double kDropHeadCost = 2.0;     // price of ignoring an edge of the box, in -2 log likelihood
constexpr double kDropFeetCost = 6.0;     // feet are hidden less often than people move their heads
constexpr double kLeastShare = 0.35;      // of the height when standing: head and chest above a wall
constexpr double kMostShare = 1.5;        // raised arms

// Posture.
constexpr double kSizeStep = 0.12;        // relative change of the box height that motion cannot explain
constexpr double kPostureTime = 0.6;      // s that such a change has to last
constexpr double kLearnTime = 2.5;        // s to average the height in a new posture
constexpr double kScaleSigma = 0.002;     // drift of the height scale in one second

constexpr double kFrontOdds = 6.0;        // -2 log(1/20): how seldom the detector misses a person who hides another one
constexpr double kMinConfidence = 0.4;    // to start following another person
constexpr double kReacquireConfidence = 0.6, kReacquireAppearance = 0.6;

double overlap(const dr_detection& a, const dr_detection& b) {  // intersection / smaller box
    const double w = std::min(a.xn_max, b.xn_max) - std::max(a.xn_min, b.xn_min);
    const double h = std::min(a.yn_max, b.yn_max) - std::max(a.yn_min, b.yn_min);
    if (w <= 0 || h <= 0) return 0;
    return w * h / std::min((a.xn_max - a.xn_min) * (a.yn_max - a.yn_min), (b.xn_max - b.xn_min) * (b.yn_max - b.yn_min));
}

// Mahalanobis distance and likelihood of the rows collected in `in`.
bool evaluate(const Track& k, Innovation& in) {
    static constexpr int col[4] = {0, 1, 2, 6};
    double L[4][4] = {}, y[4] = {};
    double m2 = 0, logdet = 0;
    for (int i = 0; i < in.n; ++i) {
        for (int j = 0; j <= i; ++j) {
            double s = i == j ? in.test_var[i] : 0.0;
            for (int a = 0; a < 4; ++a)
                for (int b = 0; b < 4; ++b) s += in.H[i][a] * k.P[col[a]][col[b]] * in.H[j][b];
            if (i == j) in.row_var[i] = s;
            for (int a = 0; a < j; ++a) s -= L[i][a] * L[j][a];
            if (i == j) {
                if (!(s > 0)) return false;
                L[i][i] = std::sqrt(s);
            } else {
                L[i][j] = s / L[j][j];
            }
        }
        double v = in.test_nu[i];
        for (int a = 0; a < i; ++a) v -= L[i][a] * y[a];
        y[i] = v / L[i][i];
        m2 += y[i] * y[i];
        logdet += 2 * std::log(L[i][i]) + std::log(2 * kPi);
    }
    in.m2 = m2;
    in.cost = m2 + logdet;
    return std::isfinite(in.cost);
}

}  // namespace

Measurement Tracker::measure(const dr_detection& d) {
    Measurement z{};
    const double w = d.xn_max - d.xn_min, h = d.yn_max - d.yn_min;
    if (!sane(d.xn_min, 20) || !sane(d.xn_max, 20) || !sane(d.yn_min, 20) || !sane(d.yn_max, 20) || w < 1e-4 || h < 2e-3) return z;
    z.ok = true;
    z.has_top = !(d.truncated & 2);
    z.has_bottom = !(d.truncated & 8);
    z.top = d.yn_min;
    z.bottom = d.yn_max;
    z.u = 0.5 * (d.xn_min + d.xn_max);
    z.width = w;
    const bool left = d.truncated & 1, right = d.truncated & 4;
    if (left || right) {  // use the visible side; a person is roughly a third as wide as tall
        const double half = std::max(0.5 * w, 0.17 * h);
        if (left != right) z.u = left ? d.xn_max - half : d.xn_min + half;
        z.u_var = sq(left && right ? 0.3 * w : 0.1 * h);
        z.width = 0;
    }
    z.confidence = sane(d.confidence, 1e3) ? clamp(d.confidence, 0.05, 1.0) : 0.5;
    z.appearance = sane(d.appearance, 1e3) ? clamp(d.appearance, 0.0, 1.0) : kNaN;
    z.range = kNaN;
    if (sane(d.range_m, 200) && d.range_m > 0.3) {
        z.range = d.range_m + kBodyDepth;  // the sensor sees the front of the body
        z.range_var = sq(sane(d.range_sigma_m, 100) && d.range_sigma_m > 0 ? std::max(d.range_sigma_m, 0.05) : 0.05 * d.range_m + 0.1);
    }
    return z;
}

void Tracker::propagate(Track& k, double dt, bool coasting) const {
    struct Axis { double a, e, q11, q12, q22; };  // pos += a vel, vel *= e, plus integrated white acceleration noise
    const auto axis = [dt](double sigma, double tau) -> Axis {
        const double q = sigma * sigma;
        if (tau <= 0) return {dt, 1.0, q * dt * dt * dt / 3, q * dt * dt / 2, q * dt};
        const double e = std::exp(-dt / tau), g = tau * (1 - e);
        return {g, e, q * tau * tau * (dt - 2 * g + 0.5 * tau * (1 - e * e)), 0.5 * q * g * g, 0.5 * q * tau * (1 - e * e)};
    };
    // The ground under a person only changes when he walks.  This makes the feet edge a range measurement that sitting
    // down, crouching or raised arms cannot disturb.
    k.pace = k.pace + (1 - std::exp(-dt / kPaceTime)) * (Vec2{k.x[3], k.x[4]} - k.pace);
    const double walk = std::min(norm(k.pace), 1.5);
    if (norm(k.pace) > kStill) {  // people walk upright
        const double keep = std::exp(-dt / 1.0);
        k.x[6] = k.upright + keep * (k.x[6] - k.upright);
        k.P[6][6] = keep * k.P[6][6] + (1 - keep) * k.upright_var;
    }
    const Axis xy = axis(cfg_.subject_accel_sigma * (1 + kBoost * clamp((k.trend - 1) / 1.5, 0, 1)), coasting ? kCoastDecay : 0);
    const Axis z = axis(kVerticalRest + kVerticalSigma * walk, 1 + (kVerticalDecay - 1) * std::min(walk, 1.0));
    for (int i = 0; i < 3; ++i) {
        const Axis& a = i < 2 ? xy : z;
        k.x[i] += a.a * k.x[i + 3];
        k.x[i + 3] *= a.e;
        for (int j = 0; j < kStates; ++j) {
            k.P[i][j] += a.a * k.P[i + 3][j];
            k.P[i + 3][j] *= a.e;
        }
    }
    for (int i = 0; i < 3; ++i) {
        const Axis& a = i < 2 ? xy : z;
        for (int j = 0; j < kStates; ++j) {
            k.P[j][i] += a.a * k.P[j][i + 3];
            k.P[j][i + 3] *= a.e;
        }
        k.P[i][i] += a.q11;
        k.P[i][i + 3] += a.q12;
        k.P[i + 3][i] += a.q12;
        k.P[i + 3][i + 3] += a.q22;
    }
    k.P[6][6] += dt * sq(kScaleSigma);
    k.t += dt;
}

void Tracker::predict(Track& k, double t) const {
    t = std::min(t, k.t + 30.0);
    const double coast_from = k.last_seen + kTrackingTime;
    if (k.t < coast_from && t > coast_from) propagate(k, coast_from - k.t, false);
    if (t > k.t) propagate(k, t - k.t, k.t >= coast_from);
}

// Projects head and feet.  The box ends at the outline of the round head and at the toes of the nearer foot, which is
// half a step closer while the person walks towards or away from the camera.
bool Tracker::outline(const Track& k, const CameraPose& cam, Outline& o) const {
    o.feet = k.pos() - cam.pos;
    o.head = o.feet - Vec3{0, 0, body_height(k)};
    o.mid = 0.5 * (o.feet + o.head);
    o.range = norm(o.mid);
    const double zf = dot(cam.f, o.feet), zh = dot(cam.f, o.head);
    if (!(o.range > 0.3) || zf < 0.05 * o.range || zh < 0.05 * o.range) return false;  // beside or behind the camera
    const Vec3 away = (1 / std::max(std::hypot(o.mid.x, o.mid.y), 0.3)) * Vec3{o.mid.x, o.mid.y, 0};
    const double stride = std::min(kStride * std::fabs(dot(away, k.vel())), 0.3);
    o.skull = o.head + Vec3{0, 0, kHeadRadius};
    o.toes = o.feet - sign(o.feet.z) * (kFootReach + stride) * away;
    o.u = 0.5 * (dot(cam.r, o.feet) / zf + dot(cam.r, o.head) / zh);
    o.top = (dot(cam.d, o.skull) - kHeadRadius) / std::max(dot(cam.f, o.skull), 0.1);
    o.bottom = (dot(cam.d, o.toes) + kFootReach * std::fabs(std::sin(cam.roll))) / std::max(dot(cam.f, o.toes), 0.1);
    return true;
}

// Compares the predicted box with the measured one.
//
// The feet edge with the slowly changing ground height gives range quickly.  The height of the box gives it slowly,
// because its errors persist: they are not new information in every frame.  If one edge contradicts everything else
// it is ignored: the head edge when the person sits down, the feet edge behind a low wall.
bool Tracker::innovate(const Track& k, const Measurement& z, const CameraPose& cam, Innovation& best) const {
    Outline o;
    if (!outline(k, cam, o)) return false;
    const double height = body_height(k), range = o.range, u = o.u, top = o.top, bottom = o.bottom, el = elevation_of(o.mid);
    const double box = std::max(bottom - top, 1e-3), size_error = std::log((z.bottom - z.top) / box);

    const double share = (z.bottom - z.top) / box * std::exp(k.x[6] - k.upright);  // of the height when standing

    const auto row = [](double* h, double a, Vec3 g) { h[0] += a * g.x; h[1] += a * g.y; h[2] += a * g.z; };
    double hu[4] = {}, ht[4] = {}, hb[4] = {};
    // Derivative of the image coordinate along `axis` when the point p moves.
    const auto slope = [&cam](Vec3 axis, Vec3 p, double at) { return (1 / std::max(dot(cam.f, p), 0.1)) * (axis - at * cam.f); };
    const Vec3 duh = slope(cam.r, o.head, dot(cam.r, o.head) / dot(cam.f, o.head)), duf = slope(cam.r, o.feet, dot(cam.r, o.feet) / dot(cam.f, o.feet));
    const Vec3 dvh = slope(cam.d, o.skull, top), dvf = slope(cam.d, o.toes, bottom);
    row(hu, 0.5, duh);
    row(hu, 0.5, duf);
    hu[3] = -0.5 * height * duh.z;
    row(ht, 1, dvh);
    ht[3] = -height * dvh.z;
    row(hb, 1, dvf);
    // A wrong place shows in the size as soon as the camera looks from somewhere else.
    const Vec3 view = (1 / box) * Vec3{hb[0] - ht[0], hb[1] - ht[1], hb[2] - ht[2]}, turned = view - k.posture.view[Posture::kPast - 1];
    const double g[3] = {turned.x, turned.y, turned.z};
    double hint = 0;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) hint += g[i] * k.P[i][j] * g[j];
    const double step_limit = kSizeStep + 3 * kEdgeSigma / box + 2 * std::sqrt(std::max(hint, 0.0));

    const double off_axis = 1 + u * u + sq(0.5 * (top + bottom));
    const double var_u = off_axis * (sq(cfg_.bearing_sigma) + sq(cam.az_rate * kTimingSigma)) + z.u_var;
    const double var_v = off_axis * (sq(cfg_.bearing_sigma) + sq(cam.el_rate * kTimingSigma));
    const double size = cfg_.size_sigma_rel * (1 + sq(el / deg(45)));
    const double since = std::max(k.t - k.last_seen, 0.01), slow = std::max(1.0, kSizeMemory / since), steps = std::max(1.0, kStepMemory / since);
    const double var_head = sq(kHeadShare * size * box) + sq(kEdgeSigma), var_feet = sq(kFeetShare * size * box) + sq(kEdgeSigma);
    const bool steep = std::fabs(el) > deg(60);
    // Somebody who stands still and changes his height changes his posture, not his distance.
    const bool stepped = !steep && norm(k.pace) < kStill && (k.posture.busy() || std::fabs(size_error - k.posture.before()) > step_limit);

    best.cost = kInf;
    for (int use = 3; use >= 0; --use) {  // bit 0 = head edge, bit 1 = feet edge
        const int seen = (z.has_top ? 1 : 0) | (z.has_bottom ? 2 : 0);
        if ((use & ~seen) || (use == 0 && seen != 0) || (steep && use != seen) || (use == 3 && stepped)) continue;
        if (use != seen && !(share > kLeastShare && share < kMostShare)) continue;
        Innovation in{};
        // One row: innovation, variance for judging the match, variance for the update.
        const auto add = [&in](double nu, double test_var, double var, const double* h, double scale = 1.0) {
            in.nu[in.n] = in.test_nu[in.n] = nu;
            in.test_var[in.n] = test_var;
            in.var[in.n] = var;
            for (int i = 0; i < 4; ++i) in.H[in.n][i] = scale * h[i];
            ++in.n;
        };
        add(z.u - u, var_u, var_u, hu);
        double density = 0;
        if (use & 2) add(z.bottom - bottom, var_v + var_feet, var_v + steps * var_feet, hb);
        if (use == 1) add(z.top - top, var_v + var_head, var_v + steps * var_head, ht);
        if (use == 3 && !steep) {
            double hs[4];
            for (int i = 0; i < 4; ++i) hs[i] = hb[i] - ht[i];
            const double pixels = 2 * sq(kEdgeSigma / box);
            add(size_error, sq(size) + pixels, slow * (sq(size) + pixels), hs, 1 / box);
            in.test_nu[in.n - 1] -= k.posture.before();  // a constant bias is no reason to doubt the match
            density = 2 * std::log(box);  // this row is a logarithm, the other hypotheses are not
        }
        if (std::isfinite(z.range)) {
            const double h[4] = {o.mid.x / range, o.mid.y / range, o.mid.z / range, -0.5 * height * o.mid.z / range};
            add(z.range - range, z.range_var, z.range_var, h);
            in.ranged = true;
        }
        if (!evaluate(k, in)) continue;
        in.cost += density;
        if (use != seen) {
            in.cost += use == 1 ? kDropFeetCost : kDropHeadCost;
            in.m2 += 4;
        }
        in.use = use;
        in.view = view;
        in.step_limit = step_limit;
        in.size_error = seen == 3 && (use & 2) && !steep ? size_error : kNaN;
        if (in.cost < best.cost) best = in;
    }
    return best.cost < kInf;
}

// Sequential scalar updates, Joseph form.  The height scale is not estimated from boxes alone, only its uncertainty is
// carried along (Schmidt filter): size, range and ground height trade off against each other along the line of sight,
// and learning the scale there turned small systematic errors into a drift.  With a measured range it is learned.
void Tracker::update(Track& k, const Innovation& in) {
    double dx[kStates] = {};
    for (int r = 0; r < in.n; ++r) {
        const double* h = in.H[r];
        double Ph[kStates];
        for (int i = 0; i < kStates; ++i) Ph[i] = h[0] * k.P[i][0] + h[1] * k.P[i][1] + h[2] * k.P[i][2] + h[3] * k.P[i][6];
        const double s = h[0] * Ph[0] + h[1] * Ph[1] + h[2] * Ph[2] + h[3] * Ph[6] + in.var[r];
        const double nu = in.nu[r] - (h[0] * dx[0] + h[1] * dx[1] + h[2] * dx[2] + h[3] * dx[6]);
        double K[kStates];
        for (int i = 0; i < kStates; ++i) {
            K[i] = i == 6 && !in.ranged ? 0.0 : Ph[i] / s;
            dx[i] += K[i] * nu;
        }
        for (int i = 0; i < kStates; ++i)
            for (int j = i; j < kStates; ++j)
                k.P[i][j] = k.P[j][i] = k.P[i][j] - K[i] * Ph[j] - Ph[i] * K[j] + s * K[i] * K[j];
        for (int i = 0; i < kStates; ++i) k.P[i][i] = std::max(k.P[i][i], 1e-9);
    }
    for (int i = 0; i < kStates; ++i) k.x[i] += dx[i];
    k.x[6] = clamp(k.x[6], -1.0, 0.6);  // lying down ... a tall person with raised arms
    if (in.ranged && (norm(k.pace) > kStill || std::fabs(k.x[6] - k.upright) < kSizeStep)) {
        k.upright = k.x[6];
        k.upright_var = k.P[6][6];
    }
}

// A person who stands still and suddenly has a different box height sat down, crouched, stood up or raised his arms.  The
// height scale then explains the new height, so that the drone does not take it for a different distance.
void Tracker::watch_posture(Track& k, const Innovation& in, double dt) const {
    Posture& p = k.posture;
    const bool still = norm(k.pace) < kStill;
    if (!p.begun) {
        p.begun = true;
        for (Vec3& v : p.view) v = in.view;
    }
    p.now += (in.size_error - p.now) * std::min(1.0, dt / 0.15);
    p.mid += (in.size_error - p.mid) * std::min(1.0, dt / 0.6);
    const auto rescale = [&](double change) {
        k.x[6] += change;
        p.now -= change;
        p.mid -= change;
    };
    const auto settle = [&](double scale, double var) {
        rescale(scale - k.x[6]);
        for (int i = 0; i < kStates; ++i) k.P[i][6] = k.P[6][i] = 0;
        k.P[6][6] = var;
    };
    const auto stand = [&] {
        settle(k.upright, k.upright_var);
        for (double& v : p.past) v = p.now;  // what is left is an error of the range
        for (Vec3& v : p.view) v = in.view;
    };
    const double step = p.now - p.before(), bent = k.x[6] - k.upright;
    if (still && std::fabs(step) > in.step_limit * (p.changing > 0 ? 0.5 : 1.0)) {
        p.changing += dt;
        if (p.changing < (std::fabs(p.now - p.mid) < 0.03 ? kPostureTime : 4.0)) return;  // wait until the change is over
        // Coming back from another posture usually means standing again, the one posture whose height is known.
        const double scale = k.x[6] + step;
        const bool standing = std::fabs(scale - k.upright) < 2 * cfg_.subject_height_sigma + (bent * step < 0 ? 0.35 * std::fabs(step) : 0.0);
        p.learning = standing ? 0.0 : kLearnTime;
        p.changing = 0;
        if (standing) stand();
        else settle(clamp(scale, -1.0, 0.6), std::max(k.upright_var, sq(0.1)));
        return;
    }
    p.changing = 0;
    if (still && p.learning > 0) {  // average the new height for a while before the distance relies on it
        const double error = in.size_error - p.before();
        rescale(clamp(k.x[6] + error * std::min(1.0, dt / (kLearnTime - p.learning + kPostureTime)), -1.0, 0.6) - k.x[6]);
        p.learning -= dt;
        return;
    }
    p.learning = 0;
    // The step back can be missed far away.  The box then shows the standing height all the time.
    if (std::fabs(bent) > kSizeStep && std::fabs(bent + p.mid) < 0.35 * std::fabs(bent) && std::fabs(bent + p.before()) < 0.35 * std::fabs(bent)) return stand();
    p.age += dt;
    if (p.age > 2.0 / Posture::kPast) {
        for (int i = Posture::kPast - 1; i > 0; --i) p.past[i] = p.past[i - 1], p.view[i] = p.view[i - 1];
        p.past[0] = p.mid;
        p.view[0] = in.view;
        p.age = 0;
    }
}

// First estimate from a single detection.
bool Tracker::start(Track& k, const Measurement& z, const CameraPose& cam, double t, double ground_z) const {
    const double H = cfg_.subject_height;
    // Rays through points of the body axis, which a banked camera sees slanted.
    const double v0 = 0.5 * (z.top + z.bottom), slant = (cam.r.z - z.u * cam.f.z) / std::max(cam.d.z - v0 * cam.f.z, 0.2);
    const auto ray = [&](double v) { return (z.u + slant * (v - v0)) * cam.r + v * cam.d + cam.f; };
    const auto slope = [](Vec3 q) { return -q.z / std::max(std::hypot(q.x, q.y), 1e-3); };  // tan(elevation)
    const Vec3 mid = ray(v0);
    const double flat = std::max(std::hypot(mid.x, mid.y), 1e-3), el = elevation_of(mid);
    const Vec3 dir{mid.x / flat, mid.y / flat, 0};
    const double above = ground_z - cam.pos.z;  // camera height above the ground plane
    double dist = 0, along = 0.25;              // horizontal distance and its relative sigma
    Vec3 feet{};
    bool found = false;

    if (std::isfinite(z.range)) {
        feet = cam.pos + (z.range / norm(mid)) * mid + Vec3{0, 0, 0.5 * H};
        along = std::max(std::sqrt(z.range_var) / z.range, 0.03);
        found = true;
    } else if (z.has_top && z.has_bottom && std::fabs(el) < deg(75)) {
        // Move the edges from the outline to the body axis, see innovate().
        const double crown = kHeadRadius * (1 - std::cos(el)), toes = kFootReach * (std::fabs(std::sin(el)) + std::fabs(std::sin(cam.roll)));
        double unit = 0;  // tangent units per metre
        for (int i = 0; i < 5; ++i) {
            const double head = slope(ray(z.top + unit * crown)), foot = slope(ray(z.bottom - unit * toes));
            dist = H / std::max(head - foot, 1e-3);
            feet = cam.pos + dist * dir + Vec3{0, 0, -dist * foot};
            unit = std::min(flat / dist, 0.6 * (z.bottom - z.top) / std::max(crown + toes, 1e-3));
        }
        if (std::fabs(el) > deg(60)) along = 0.4;
        found = true;
    }
    if (!found && z.has_bottom && above > 0.5 && slope(ray(z.bottom)) < -std::tan(deg(5))) {  // feet on the ground
        dist = -above / slope(ray(z.bottom));
        feet = cam.pos + dist * dir + Vec3{0, 0, above};
        along = 0.3;
        found = true;
    }
    if (!found && z.has_top && above - H > 0.5 && slope(ray(z.top)) < -std::tan(deg(5))) {  // head one body height above it
        dist = -(above - H) / slope(ray(z.top));
        feet = cam.pos + dist * dir + Vec3{0, 0, above};
        along = 0.3;
        found = true;
    }
    if (!found) {  // too close to see all of the person: judge by the width of the box, about half a metre
        const double r = z.width > 0 ? clamp(0.5 / z.width, 1.5, 15.0) : 5.0;
        const double v = z.has_top ? z.top : z.has_bottom ? z.bottom : v0;
        const Vec3 q = ray(v);
        feet = cam.pos + (r / norm(q)) * q + Vec3{0, 0, z.has_top ? H : z.has_bottom ? 0.0 : 0.5 * H};
        along = 0.4;
    }
    const Vec3 los = feet - Vec3{0, 0, 0.5 * H} - cam.pos;
    const double range = norm(los);
    if (!(range > 0.5 && range < 300)) return false;

    k = Track{};
    const double a[3] = {los.x / range, los.y / range, los.z / range};
    const double var_along = sq(along * range), var_across = sq(0.05 * range + 0.2);
    k.x[0] = feet.x;
    k.x[1] = feet.y;
    k.x[2] = feet.z;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) k.P[i][j] = (var_along - var_across) * a[i] * a[j];
        k.P[i][i] += var_across;
    }
    k.P[3][3] = k.P[4][4] = sq(2.0);
    k.P[5][5] = sq(0.5);
    k.P[6][6] = k.upright_var = sq(cfg_.subject_height_sigma);
    k.t = k.last_seen = t;
    k.hits = 1;
    k.used = true;
    return true;
}

int Tracker::lock(double t, const CameraPose& cam, double ground_z, const dr_detection* det, int n, int index) {
    Track k{};
    const Measurement z = measure(det[index]);
    if (!z.ok || !start(k, z, cam, t, ground_z)) return -1;
    subject_ = k;
    locked_ = true;
    lost_ = false;
    course_valid_ = false;
    turn_dir_ = 0;
    course_ = std::atan2(cam.pos.y - k.x[1], cam.pos.x - k.x[0]);
    frame_t_ = t;
    // The user picked one of the people in this frame, so the rest are known to be somebody else.
    int slot = 0;
    for (Track& o : others_) o.used = false;
    for (int i = 0; i < std::min(n, kMaxDetections) && slot < kMaxOthers; ++i) {
        const Measurement q = measure(det[i]);
        if (i == index || !q.ok || q.confidence < kMinConfidence || overlap(det[i], det[index]) > 0.7) continue;
        if (start(others_[slot], q, cam, t, ground_z)) others_[slot++].together = kProven;
    }
    return index;
}

// Greedy assignment, cheapest pair first, for the subject and known other people, or for the people not yet known.
void Tracker::assign(int n, bool known_people) {
    for (;;) {
        double best = kInf;
        int row = -1, det = -1;
        for (int i = 0; i <= kMaxOthers; ++i) {
            const bool known = i == 0 || others_[i - 1].together >= kProven;
            if (known != known_people || det_of_[i] >= 0) continue;
            for (int j = 0; j < n; ++j)
                if (row_of_[j] < 0 && cost_[i][j] < best) { best = cost_[i][j]; row = i; det = j; }
        }
        if (row < 0) return;
        det_of_[row] = det;
        row_of_[det] = row;
    }
}

// When the subject and somebody else overlap in the image and only one of them is detected, it is the one in front.
// Both stand on the ground, so that is the one whose feet are lower in the image.
void Tracker::settle_hidden(double t, const CameraPose& cam) {
    Outline s, q;
    for (int i = 1; i <= kMaxOthers; ++i) {
        const Track& other = others_[i - 1];
        if (!other.used || other.together < kProven || (det_of_[0] < 0) == (det_of_[i] < 0)) continue;
        if (!outline(subject_, cam, s) || !outline(other, cam, q)) continue;
        if (std::fabs(s.u - q.u) > 0.125 * (s.bottom - s.top + q.bottom - q.top)) continue;  // side by side
        const int front = s.bottom > q.bottom ? 0 : i, behind = i - front, det = det_of_[behind];
        if (det < 0 || t - (front ? other : subject_).last_seen > kTrackingTime) continue;
        if (cost_[front][det] < cost_[behind][det] + kFrontOdds) {
            det_of_[front] = det;
            row_of_[det] = front;
            det_of_[behind] = -1;
        }
    }
}

int Tracker::frame(double t, const CameraPose& cam, double ground_z, const dr_detection* det, int n) {
    if (!locked_ || t <= frame_t_ || t < subject_.t) return -1;
    const double unseen = t - subject_.last_seen, dt = t - frame_t_;
    if ((lost_ || unseen > cfg_.lost_time) && !looking_) return -1;
    const bool searching = unseen > cfg_.coast_time;
    n = std::min(n, kMaxDetections);
    frame_t_ = t;

    predict(subject_, t);
    for (Track& o : others_)
        if (o.used) predict(o, t);
    for (int j = 0; j < n; ++j) {
        z_[j] = measure(det[j]);
        row_of_[j] = -1;
    }
    Innovation in{};
    for (int i = 0; i <= kMaxOthers; ++i) {
        const Track& k = i ? others_[i - 1] : subject_;
        det_of_[i] = -1;
        for (int j = 0; j < n; ++j) {
            cost_[i][j] = kInf;
            if (!z_[j].ok || (i ? !k.used : searching)) continue;
            const double like = z_[j].appearance;  // towards the subject
            if (i == 0 && like < cfg_.appearance_min) continue;
            if (!innovate(k, z_[j], cam, in) || in.m2 > sq(cfg_.gate_sigma)) continue;
            const double match = std::isfinite(like) ? 2 * std::max(i ? 1 - like : like, 0.05) : 1.0;
            cost_[i][j] = in.cost - 4 * std::log(match) - 2 * std::log(z_[j].confidence);
        }
    }
    assign(n, true);
    settle_hidden(t, cam);
    assign(n, false);

    int result = det_of_[0];
    for (int i = 0; i <= kMaxOthers; ++i) {
        Track& k = i ? others_[i - 1] : subject_;
        if (det_of_[i] < 0 || !innovate(k, z_[det_of_[i]], cam, in)) continue;
        update(k, in);
        k.last_seen = t;
        ++k.hits;
        // Innovations that keep pointing the same way mean that the person changes speed.
        const double w = std::min(1.0, dt / kTrendTime);
        const double range_rows = in.n > 1 ? in.nu[1] / std::sqrt(in.row_var[1]) : 0.0;
        k.trend_u += w * (in.nu[0] / std::sqrt(in.row_var[0]) - k.trend_u);
        k.trend_v += w * (range_rows - k.trend_v);
        k.trend = std::hypot(k.trend_u, k.trend_v) / std::sqrt(w / (2 - w));
        if (std::isfinite(in.size_error)) watch_posture(k, in, dt);
        if (i && result >= 0) ++k.together;
    }

    // Forget people who left; start following new ones, but not a second box on somebody already matched.
    for (Track& o : others_)
        if (o.used && t - o.last_seen > (o.hits < 3 ? 0.5 : 3.0)) o.used = false;
    for (int j = 0; j < n; ++j) {
        if (row_of_[j] >= 0 || !z_[j].ok || z_[j].confidence < kMinConfidence) continue;
        bool fresh = true;
        for (int m = 0; m < n && fresh; ++m) fresh = row_of_[m] < 0 || overlap(det[j], det[m]) < 0.7;
        for (int i = 0; i < kMaxOthers && fresh; ++i) {
            if (others_[i].used) continue;
            if (start(others_[i], z_[j], cam, t, ground_z)) {
                row_of_[j] = i + 1;
                det_of_[i + 1] = j;
                others_[i].together = result >= 0 ? 1 : 0;
            }
            break;
        }
    }
    return searching ? reacquire(t, cam, n) : result;
}

// While searching: accept a person who was seen in three frames, can have walked here from the last known place, is
// not known to be somebody else, and either looks right or is the only candidate.
int Tracker::reacquire(double t, const CameraPose& cam, int n) {
    int best = -1, candidates = 0;
    double best_like = 0;
    const double unseen = t - subject_.last_seen;
    const double speed = std::max(2.5, 1.5 * std::hypot(subject_.x[3], subject_.x[4]));
    for (int j = 0; j < n; ++j) {
        if (!z_[j].ok || z_[j].confidence < kMinConfidence) continue;
        if (row_of_[j] > 0 && others_[row_of_[j] - 1].together >= kProven) continue;
        ++candidates;
        if (row_of_[j] <= 0) continue;
        const Track& o = others_[row_of_[j] - 1];
        const double like = z_[j].appearance, moved = std::hypot(o.x[0] - subject_.x[0], o.x[1] - subject_.x[1]);
        const double error = 0.15 * std::hypot(o.x[0] - cam.pos.x, o.x[1] - cam.pos.y);  // of a range from the box height
        if (o.hits < 3 || z_[j].confidence < kReacquireConfidence || moved > 2 + error + speed * unseen) continue;
        if (std::isfinite(like) ? like < kReacquireAppearance : best >= 0) continue;
        if (best < 0 || like > best_like) { best = j; best_like = std::isfinite(like) ? like : 0; }
    }
    if (best < 0 || (best_like < kReacquireAppearance && candidates != 1)) return -1;
    Track& o = others_[row_of_[best] - 1];
    // The person was measured with the standard height; the subject's own height may be known better.
    const double upright = subject_.upright, upright_var = subject_.upright_var;
    const Vec3 feet = cam.pos + std::exp(upright) * (o.pos() - cam.pos);
    subject_ = o;
    subject_.x[0] = feet.x, subject_.x[1] = feet.y, subject_.x[2] = feet.z;
    subject_.x[6] = subject_.upright = upright;
    subject_.upright_var = upright_var;
    subject_.together = 0;
    lost_ = false;
    o.used = false;
    return best;
}

int Tracker::update_status(double t) {
    if (!locked_) return DR_TRACK_IDLE;
    const double unseen = t - subject_.last_seen;
    if (unseen > cfg_.lost_time) lost_ = true;
    if (lost_) return DR_TRACK_LOST;
    return unseen <= kTrackingTime ? DR_TRACK_TRACKING : unseen <= cfg_.coast_time ? DR_TRACK_COASTING : DR_TRACK_SEARCHING;
}

// Direction of travel: follows the heading of the velocity while the subject walks, at most 60 deg/s.
void Tracker::update_course(const Track& now, bool tracking, double dt) {
    if (!tracking || std::hypot(now.x[3], now.x[4]) < cfg_.course_min_speed) return;
    const double heading = std::atan2(now.x[4], now.x[3]);
    if (!course_valid_) course_ = heading;
    course_valid_ = true;
    const double error = steady_turn(wrap(heading - course_), turn_dir_);
    course_ = wrap(course_ + clamp(error * std::min(1.0, dt / 0.8), -deg(60) * dt, deg(60) * dt));
}

void Tracker::rebase(Vec3 pivot, Vec3 shift, double turn) {
    const double c = std::cos(turn), s = std::sin(turn);
    const auto move = [&](Track& k) {
        const double dx = k.x[0] - pivot.x, dy = k.x[1] - pivot.y;
        k.x[0] = pivot.x + c * dx - s * dy + shift.x;
        k.x[1] = pivot.y + s * dx + c * dy + shift.y;
        k.x[2] += shift.z;
    };
    move(subject_);
    for (Track& o : others_) move(o);
    course_ = wrap(course_ + turn);
}

}  // namespace dragon
