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
constexpr double kSettleTime = 2.0;       // s after the lock before a walking direction is believed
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
constexpr double kSteep = deg(60);          // from here on the height of the box says little about the distance
constexpr double kBelow = deg(70);          // and from here on nothing, above all where the edge of the picture cuts the feet off
constexpr double kLengthShare = 0.7;        // of the height of the box, below which the same holds
constexpr double kParallax = 0.5;           // m/s: slower than this the vehicle's own movement says nothing about distances, see update()
constexpr double kLevelRate = 0.3, kSettle = 3.0;     // m/s with which the ground at their feet follows a better estimate, and s after a lock without this limit
constexpr double kReliefSigma = 0.3, kRelief = 0.4;   // m, and m per m: the ground at their feet against that below the vehicle
constexpr double kReliefLength = 3.0, kReliefTime = 30.0;     // m walked or s after which that difference is a new one
constexpr double kLeastShare = 0.35;      // of the height when standing: head and chest above a wall
constexpr double kMostShare = 1.5;        // raised arms

// Posture.
constexpr double kSizeStep = 0.12;        // relative change of the box height that motion cannot explain
constexpr double kPostureTime = 0.6;      // s that such a change has to last
constexpr double kLearnTime = 2.5;        // s to average the height in a new posture
constexpr double kScaleSigma = 0.002;     // drift of the height scale in one second

constexpr double kFrontOdds = 6.0;        // -2 log(1/20): how seldom the detector misses a person who hides another one
constexpr double kMinConfidence = 0.4;    // to start following another person
constexpr double kReacquireConfidence = 0.6;

// Who may be the subject, after some time out of sight.
constexpr double kLooksRight = 0.6, kLooksWrong = 0.4;      // appearance; in between, and without any, it says nothing
constexpr double kLooksBetter = 0.15;     // more than that of whoever is followed: then it is this one
constexpr double kLikeTime = 0.5, kLikeOthers = 1.0;       // s, average of the appearance, of the subject and of others
constexpr double kWalks = 2.5;            // m/s that people may have been moving, or 1.5 times what they did
constexpr double kPlaceError = 1.0, kRangeError = 0.15;     // m, and m per m of the range that the box height gives
constexpr double kNearby = 5.0, kWalksOn = 5.0;   // m from their way to somebody whose looks say nothing, and s for which they are expected to walk on
constexpr double kOffLine = 1.0, kOffLineShare = 0.05;      // m, and m per m: line of sight to a box against where that person is expected
constexpr double kOddSize = 4.0;          // times or part of the height of a person: no box of theirs has that
constexpr double kOffAxis = 0.34;         // cosine of 70 deg: no picture reaches farther than that
constexpr double kGap = 0.3, kLongGap = 1.0;       // s without a picture of somebody, or between two pictures, after which it may be another person
constexpr double kKnown = 3.0;            // s that somebody out of sight is remembered as somebody else

// Keeping clear of everybody else.
constexpr double kSamePlace = 0.5;        // m, on top of kRangeError: whoever is seen there after a gap is the one who was
constexpr double kOtherSize = 0.3;        // logarithm: a third more or a quarter less than the size of their last box may be somebody else's
constexpr int kMet = 3;                   // pictures that show somebody: one may be a slip of the detector
constexpr double kPasses = 3.0, kStays = 10.0;    // s that the vehicle keeps clear of them after the last one: of who walked, and of who stood
constexpr double kSmall = 1.56;           // m, height of a small adult: whoever is no taller is nearer than the height of their box says ...
constexpr double kLeastError = 0.05;      // ... and at least this share of the distance is allowed for
constexpr int kInARow = 3;                // pictures that it takes to find the subject again ...
constexpr double kSeveralLooks = 0.5;     // ... and s where the looks are neither right nor wrong: some comparisons, each of which lasts for several pictures
constexpr double kProbation = 1.0, kSecondLook = 2.5;      // s in sight, and s, until somebody found again is beyond doubt ...
constexpr double kDoubt = 12.0;           // ... and s at most where they do not look right by then
constexpr double kBesideTime = 1.0;       // s since somebody else was so near in the picture that they may be who is seen after a missed picture ...
constexpr double kBesideSize = 2.0;       // ... and times the size of the subject's box that theirs may have, or its reciprocal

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
// it is ignored: the head edge when the person sits down, the feet edge behind a low wall.  Where the frame cuts the
// person off, they reach at least that far: this counts only when the predicted box ends before it.
bool Tracker::innovate(const Track& k, const Measurement& z, const CameraPose& cam, Innovation& best) const {
    Outline o;
    if (!outline(k, cam, o)) return false;
    const double height = body_height(k), range = o.range, u = o.u, top = o.top, bottom = o.bottom, el = elevation_of(o.mid);
    const bool whole = z.has_top && z.has_bottom, has_top = z.has_top || z.top < top, has_bottom = z.has_bottom || z.bottom > bottom;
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
    // The length of the body in the picture: little of the box from right above, or for somebody at the side of the picture.
    const double length = dot(cam.d, o.feet) / dot(cam.f, o.feet) - dot(cam.d, o.head) / dot(cam.f, o.head);
    const bool steep = std::fabs(el) > kSteep, below = std::fabs(el) > kBelow || (steep && length < kLengthShare * box);
    // Somebody who stands still and changes his height changes his posture, not his distance.
    const bool stepped = whole && !steep && norm(k.pace) < kStill && (k.posture.busy() || std::fabs(size_error - k.posture.before()) > step_limit);

    best.cost = kInf;
    for (int use = 3; use >= 0; --use) {  // bit 0 = head edge, bit 1 = feet edge
        const int seen = (has_top ? 1 : 0) | (has_bottom ? 2 : 0);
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
        in.level = below && !std::isfinite(z.range);
        if (use == 3 && below) {    // the edges are those of the shoulders as much as those of the shoes
            double hm[4];
            for (int i = 0; i < 4; ++i) hm[i] = 0.5 * (hb[i] + ht[i]);
            const double var = 0.25 * (var_head + var_feet);
            add(0.5 * (z.top + z.bottom - top - bottom), var_v + var, var_v + steps * var, hm);
        } else if (use & 2) {
            add(z.bottom - bottom, var_v + var_feet, var_v + steps * var_feet, hb);
        }
        if (use == 1) add(z.top - top, var_v + var_head, var_v + steps * var_head, ht);
        if (use == 3 && !below) {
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
        in.across = norm(k.pace) < kStill && norm(own_) < kParallax;
        in.step_limit = step_limit;
        in.size = size_error;
        in.size_error = whole && (use & 2) && !steep ? size_error : kNaN;
        if (in.cost < best.cost) best = in;
    }
    return best.cost < kInf;
}

// Sequential scalar updates, Joseph form.  The height scale is not estimated from boxes alone, only its uncertainty is
// carried along (Schmidt filter): size, range and ground height trade off against each other along the line of sight,
// and learning the scale there turned small systematic errors into a drift.  With a measured range it is learned.
//
// The bearing (first row) also tells the distance of somebody whom the vehicle flies past.  But a vehicle that keeps its place beside
// somebody who stands only thinks that it moves, with the wander of its own position, and would take them for further and further away.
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
            K[i] = (i == 6 && !in.ranged) || (in.level && (i == 2 || i == 5)) ? 0.0 : Ph[i] / s;
        }
        if (r == 0 && in.across) {
            const Vec3 g{h[0], h[1], in.level ? 0.0 : h[2]};
            const double gain = (K[0] * g.x + K[1] * g.y + K[2] * g.z) / std::max(dot(g, g), 1e-9);
            K[0] = gain * g.x;
            K[1] = gain * g.y;
            K[2] = gain * g.z;
        }
        for (int i = 0; i < kStates; ++i) dx[i] += K[i] * nu;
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

// From above the picture does not show how far away somebody is.  They stand on the ground that the rangefinder sees, or a
// little higher or lower the further away they are, and otherwise on that where they were before.  But whoever is right
// below may stand in its beam: then it sees their head.
void Tracker::stand_on(Track& k, const CameraPose& cam, double ground_z, double dt) const {
    const Vec3 to = k.pos() - Vec3{0, 0, 0.5 * body_height(k)} - cam.pos;
    const double aside = std::hypot(to.x, to.y), deeper = ground_z - k.x[2], sigma = kReliefSigma + kRelief * aside;
    if (!std::isfinite(ground_z) || std::fabs(elevation_of(to)) < kSteep || (deeper < 0 && aside < kUnderneath)) return;
    const double news = std::min(1.0, dt * (1 / kReliefTime + norm(k.pace) / kReliefLength));
    Innovation in{};
    in.n = 1;
    in.nu[0] = deeper;
    in.H[0][2] = 1;
    in.var[0] = sq(sigma) / news * std::max(1.0, std::fabs(deeper) / (2 * sigma));     // a roof or a hedge pulls no harder than a slope
    update(k, in);
}

// The ground at the subject's feet rises and falls half a metre per metre that they walk, and with 0.3 m/s for a better estimate, but
// not for one from right above them, and not upwards for one from steeply above: that would raise the ceiling with it.  After a lock it
// takes some seconds until there is a good one.
void Tracker::follow_level(const CameraPose& cam, double dt) {
    const double steep = std::fabs(elevation_of(subject_.pos() - Vec3{0, 0, 0.5 * body_height(subject_)} - cam.pos));
    const double pace = norm(subject_.pace), climbs = pace > kStill ? kSlope * pace : 0.0;
    const auto most = [&](double limit) { return frame_t_ - locked_t_ < kSettle ? kInf : dt * std::max(steep < limit ? kLevelRate : 0.0, climbs); };
    level_ += clamp(subject_.x[2] - level_, -most(kSteep), most(kBelow));
}

// A person who stands still and suddenly has a different box height sat down, crouched, stood up or raised his arms.  The
// height scale then explains the new height, so that the drone does not take it for a different distance.
void Tracker::watch_posture(Track& k, const Innovation& in, double dt) const {
    Posture& p = k.posture;
    const bool still = norm(k.pace) < kStill;
    if (!p.begun || k.t - p.seen > 1.0) {
        p = Posture{};
        p.begun = true;
        p.now = in.size_error;
        p.age = -1.0;
    }
    p.seen = k.t;
    p.now += (in.size_error - p.now) * std::min(1.0, dt / 0.15);
    p.mid += (in.size_error - p.mid) * std::min(1.0, dt / 0.6);
    if (p.age < 0) {
        // The first second, or the first for a while.  What does not fit now, maybe after a box that the frame had cut off, is an error
        // of the place and on its way to be put right.
        p.age += dt;
        p.mid = p.now;
        for (double& v : p.past) v = p.now;
        for (Vec3& v : p.view) v = in.view;
        return;
    }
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

// Can the person in this box be the one of the track?  In the picture everybody is near somebody who is expected far off its axis or right below.
// In metres the line of sight to the middle of the box has to pass where the middle of that person can be by now, about as far away as its size
// says.  It may show a part of them, or be the wide box of somebody very near, but the odder its size, the closer it has to pass.  Half a person
// may be the upper or the lower half.
bool Tracker::within_reach(const Track& k, const Measurement& z, const CameraPose& cam) const {
    const Vec3 feet = k.pos() - cam.pos, body{0, 0, -body_height(k)}, mid = feet + 0.5 * body, line = z.u * cam.r + 0.5 * (z.top + z.bottom) * cam.d + cam.f;
    const double range = norm(mid), off = kOffLine + kOffLineShare * range + std::max(kWalks, 1.5 * norm(k.pace)) * (k.t - k.last_seen);
    if (dot(cam.f, mid) < kOffAxis * range) return false;
    const Vec3 u = (1 / norm(line)) * line;
    Track there;
    if (!start(there, z, cam, k.t, k.x[2])) return norm(mid - std::max(dot(mid, u), 0.0) * u) < off;
    const double whole = norm(there.pos() - Vec3{0, 0, 0.5 * cfg_.subject_height} - cam.pos);     // how far away it is if it shows all of somebody who stands
    const auto passes = [&](Vec3 p, double most) {
        const double r = clamp(dot(p, u), whole / kOddSize, most * whole);
        return sq(norm(p - r * u) / off) + sq(std::log(r / whole) / std::log(kOddSize)) < 1;
    };
    return passes(mid, kOddSize) || passes(feet + 0.25 * body, 0.5) || passes(feet + 0.75 * body, 0.5);
}

// Can somebody at this place be the subject, whom nobody has seen for a while?  Who looks like them may be wherever they can have walked by
// now.  Where the looks say nothing it takes somebody near the way on which they were.
bool Tracker::may_be(Vec3 place, double like, double t, Vec3 eye, bool before) const {
    const Vec3 last = before ? last_before_ : last_;
    const Vec2 went = before ? went_before_ : went_;
    const double unseen = std::max(t - (before ? before_ : subject_).last_seen, 0.0), pace = norm(went);
    const double reach = kPlaceError + kRangeError * std::hypot(place.x - eye.x, place.y - eye.y) + std::max(kWalks, 1.5 * pace) * unseen;
    const Vec2 at{place.x, place.y}, here{last.x, last.y}, there = here + (pace > kStill ? std::min(unseen, kWalksOn) : 0.0) * went;
    if (like < kLooksWrong) return false;
    return distance_to_segment(at, here, there) < (like >= kLooksRight ? reach : std::min(reach, kNearby));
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
    const double above = (std::isfinite(ground_z) ? ground_z : 0.0) - cam.pos.z;  // camera height above the ground plane
    // Where the ground rises or falls towards the person, its height below the vehicle misleads.  But what the picture shows
    // of somebody is not longer than they are, toes and all.
    const double shown = slope(ray(z.top)) - slope(ray(z.bottom));
    const double most = std::fabs(el) < deg(60) && shown > 1e-3 ? (1.1 * H + 2 * kFootReach * std::fabs(std::tan(el))) / shown : kInf;
    double dist = 0, along = 0.25;              // horizontal distance and its relative sigma
    Vec3 feet{};
    bool found = false;

    if (std::isfinite(z.range)) {
        feet = cam.pos + (z.range / norm(mid)) * mid + Vec3{0, 0, 0.5 * H};
        along = std::max(std::sqrt(z.range_var) / z.range, 0.03);
        found = true;
    } else if (z.has_top && z.has_bottom && std::fabs(el) < (std::isfinite(ground_z) ? kBelow : deg(75))) {
        // Move the edges from the outline to the body axis, see innovate().
        const double crown = kHeadRadius * (1 - std::cos(el)), toes = kFootReach * (std::fabs(std::sin(el)) + std::fabs(std::sin(cam.roll)));
        double unit = 0;  // tangent units per metre
        for (int i = 0; i < 5; ++i) {
            const double head = slope(ray(z.top + unit * crown)), foot = slope(ray(z.bottom - unit * toes));
            dist = H / std::max(head - foot, 1e-3);
            feet = cam.pos + dist * dir + Vec3{0, 0, -dist * foot};
            unit = std::min(flat / dist, 0.6 * (z.bottom - z.top) / std::max(crown + toes, 1e-3));
        }
        if (std::fabs(el) > kSteep) along = 0.4;
        found = true;
    }
    if (!found && z.has_bottom && above > 0.5 && slope(ray(z.bottom)) < -std::tan(deg(5))) {  // feet on the ground
        dist = std::min(-above / slope(ray(z.bottom)), most);
        feet = cam.pos + dist * dir + Vec3{0, 0, -dist * slope(ray(z.bottom))};
        along = 0.3;
        found = true;
    }
    if (!found && z.has_top && above - H > 0.5 && slope(ray(z.top)) < -std::tan(deg(5))) {  // head one body height above it
        dist = std::min(-(above - H) / slope(ray(z.top)), most);
        feet = cam.pos + dist * dir + Vec3{0, 0, H - dist * slope(ray(z.top))};
        along = 0.3;
        found = true;
    }
    if (!found) {  // too close to see all of the person: judge by the width of the box, about half a metre
        const double v = z.has_top ? z.top : z.has_bottom ? z.bottom : v0;
        const Vec3 q = ray(v);
        const double r = std::min(z.width > 0 ? clamp(0.5 / z.width, 1.5, 15.0) : 5.0, most * norm(q) / std::max(std::hypot(q.x, q.y), 1e-3));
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
    k.like = z.appearance;
    k.hits = 1;
    k.run = z.appearance < kLooksWrong ? 0 : 1;
    k.came = t;
    k.used = true;
    return true;
}

int Tracker::lock(double t, const CameraPose& cam, double ground_z, const dr_detection* det, int n, int index) {
    Track k{};
    const Measurement z = measure(det[index]);
    if (!z.ok || !start(k, z, cam, t, ground_z)) return -1;
    // The user picked one of the people in this picture, so the rest are known to be somebody else.  Of whomever the vehicle keeps clear already it
    // does so further on, except of the one who was picked: whose track goes on in that box.
    release();
    const double gap = std::max(kGap, std::min(t - frame_t_, kLongGap) + 1e-6);
    n = std::min(n, kMaxDetections);
    const int mine = std::min(index, n - 1);    // the one who was picked counts wherever they are in the list
    for (int j = 0; j < n; ++j) z_[j] = j == mine ? z : measure(det[j]), row_of_[j] = -1;
    for (int i = 0; i <= kMaxOthers; ++i) {
        det_of_[i] = -1;
        for (int j = 0; j < n; ++j) cost_[i][j] = kInf;
        if (i == 0) continue;
        Track& o = others_[i - 1];
        const bool there = o.used && t - o.last_seen <= gap;
        o.used = false;
        o.other_since = t;
        if (!there) continue;
        predict(o, t);
        for (int j = 0; j < n; ++j)
            if (z_[j].ok) cost_[i][j] = fit(o, z_[j], cam);
    }
    assign(n, true);
    if (row_of_[mine] > 0) others_[row_of_[mine] - 1].guarded = kNever;
    for (int j = 0; j < n; ++j) {
        Track o;
        if (j == mine || !z_[j].ok || z_[j].confidence < kMinConfidence || overlap(det[j], det[index]) > 0.7 || !start(o, z_[j], cam, t, ground_z)) continue;
        o.other_since = t;
        guard(o, t, cam.pos);
        if (row_of_[j] < 0) keep(o, j, t, cam.pos);
        else o.guarded = std::max(o.guarded, others_[row_of_[j] - 1].guarded), others_[row_of_[j] - 1] = o;
    }
    subject_ = k;
    level_ = k.x[2];
    last_ = k.pos();
    went_ = {};
    seen_from_ = cam.pos;
    own_ = {};
    locked_ = true;
    locked_t_ = t;
    found_t_ = look_t_ = stored_t_ = beside_t_ = kNever;
    sure_ = true;
    missed_ = 0;
    lost_ = false;
    course_valid_ = false;
    turn_dir_ = 0;
    course_ = std::atan2(cam.pos.y - k.x[1], cam.pos.x - k.x[0]);
    frame_t_ = t;
    return index;
}

void Tracker::release() {
    if (locked_) {
        Track k = subject_;
        k.other_since = kForever;
        guard(k, k.last_seen, seen_from_);
        keep(k, -1, k.last_seen, seen_from_);
    }
    locked_ = false;
}

void Tracker::forget() {
    release();
    frame_t_ = kNever;
    for (Track& o : others_) o.used = false, o.guarded = kNever;
}

// Keeps this person in mind, who is in that box if it is not negative: in a free place, or in that of whoever is farthest from the vehicle now, if
// that is farther than they are.
void Tracker::keep(const Track& k, int det, double t, Vec3 eye) {
    const auto far = [&](const Track& o) { return std::hypot(o.x[0] - eye.x, o.x[1] - eye.y); };
    int slot = 0;
    double most = far(k);
    for (int i = 1; i <= kMaxOthers; ++i) {
        Track o = others_[i - 1];
        if (!o.used && t > o.guarded) { slot = i; break; }
        predict(o, t);
        if (far(o) > most) slot = i, most = far(o);
    }
    if (!slot) return;
    if (det_of_[slot] >= 0) row_of_[det_of_[slot]] = -1;
    others_[slot - 1] = k;
    det_of_[slot] = det;
    if (det >= 0) row_of_[det] = slot;
}

void Tracker::guard(Track& k, double t, Vec3 eye) const {
    k.guarded = t + (k.hits >= kMet && norm(k.pace) < kStill ? kStays : kPasses);
    k.far = std::hypot(k.x[0] - eye.x, k.x[1] - eye.y);
}

int Tracker::bystanders(double t, Bystander out[kMaxOthers]) const {
    int n = 0;
    for (const Track& o : others_) {
        if (t > o.guarded) continue;
        Track k = o;
        predict(k, t);
        out[n++] = {{k.x[0], k.x[1]}, {k.x[3], k.x[4]}, {k.P[0][0], k.P[0][1], k.P[1][1]},
                    std::max(1 - kSmall / cfg_.subject_height, kLeastError) * o.far, t - o.last_seen <= kTrackingTime};
    }
    return n;
}

// Cheapest pair first, for the subject and known other people, or for the people not yet known.  Then two of them exchange their boxes where
// that is cheaper: the first choice may have left a bad one to the second.
void Tracker::assign(int n, bool known_people) {
    const auto has = [&](int i) { return (i == 0 || others_[i - 1].other()) == known_people; };
    for (;;) {
        double best = kInf;
        int row = -1, det = -1;
        for (int i = 0; i <= kMaxOthers; ++i) {
            if (!has(i) || det_of_[i] >= 0) continue;
            for (int j = 0; j < n; ++j)
                if (row_of_[j] < 0 && cost_[i][j] < best) { best = cost_[i][j]; row = i; det = j; }
        }
        if (row < 0) break;
        det_of_[row] = det;
        row_of_[det] = row;
    }
    for (bool again = true; again;) {
        again = false;
        for (int i = 0; i <= kMaxOthers; ++i)
            for (int k = i + 1; k <= kMaxOthers; ++k) {
                const int a = det_of_[i], b = det_of_[k];
                if (a < 0 || b < 0 || !has(i) || !has(k) || !(cost_[i][b] + cost_[k][a] < cost_[i][a] + cost_[k][b] - 1e-9)) continue;
                det_of_[i] = b, row_of_[b] = i;
                det_of_[k] = a, row_of_[a] = k;
                again = true;
            }
    }
}

// When the subject and somebody else overlap in the image and only one of them is detected, it is the one in front.
// Both stand on the ground, so that is the one whose feet are lower in the image.
void Tracker::settle_hidden(double t, const CameraPose& cam) {
    Outline s, q;
    for (int i = 1; i <= kMaxOthers; ++i) {
        const Track& other = others_[i - 1];
        if (!other.used || !other.other() || (det_of_[0] < 0) == (det_of_[i] < 0)) continue;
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

// How well this box shows the person of the track, the less the better; infinite if they cannot be the same.
double Tracker::fit(const Track& k, const Measurement& z, const CameraPose& cam) const {
    Innovation in{};
    return innovate(k, z, cam, in) && in.m2 <= sq(cfg_.gate_sigma) && within_reach(k, z, cam) ? in.cost : kInf;
}

int Tracker::frame(double t, const CameraPose& cam, double ground_z, const dr_detection* det, int n) {
    if (t <= frame_t_ || (locked_ && t < subject_.t)) return -1;
    const double unseen = t - subject_.last_seen, dt = t - frame_t_;
    // With nobody to look for, everybody is followed as somebody whom the vehicle has to keep clear of.
    const bool nobody = !locked_ || ((lost_ || unseen > cfg_.lost_time) && !looking_);
    const bool searching = nobody || unseen > cfg_.coast_time, coasting = unseen > kTrackingTime;
    const double least_like = coasting ? std::max(cfg_.appearance_min, kLooksWrong) : cfg_.appearance_min;
    n = std::min(n, kMaxDetections);
    frame_t_ = t;
    own_ = own_ + (1 - std::exp(-dt / kPaceTime)) * ((1 / dt) * (cam.pos - seen_from_) - own_);
    seen_from_ = cam.pos;

    // Forget people who left.  Whoever is seen after a gap may be another person: only that somebody is not the subject is remembered for longer.
    const double gap = std::max(kGap, std::min(dt, kLongGap) + 1e-6);
    if (!nobody) predict(subject_, t);
    for (Track& o : others_) {
        o.used = o.used && t - o.last_seen <= (o.other() ? std::max(kKnown, gap) : gap);
        if (o.used) predict(o, t);
    }
    for (int j = 0; j < n; ++j) {
        z_[j] = measure(det[j]);
        row_of_[j] = -1;
    }
    // A box without a score in which somebody goes on who looked wrong until now is not the subject's.
    const auto wrong = [&](const Measurement& z, double fits) {
        for (const Track& o : others_)
            if (o.used && o.like < kLooksWrong && t - o.last_seen <= gap && fit(o, z, cam) < fits) return true;
        return false;
    };
    for (int i = 0; i <= kMaxOthers; ++i) {
        const Track& k = i ? others_[i - 1] : subject_;
        det_of_[i] = -1;
        for (int j = 0; j < n; ++j) {
            cost_[i][j] = kInf;
            if (!z_[j].ok || (i ? !k.used : searching)) continue;
            const double like = z_[j].appearance;  // towards the subject
            if (i == 0 ? like < least_like : like >= kLooksRight && t - k.last_seen > gap) continue;
            const double fits = fit(k, z_[j], cam);
            if (fits == kInf || (i == 0 && std::isnan(like) && wrong(z_[j], fits))) continue;
            if (Track there; i == 0 && coasting && (!start(there, z_[j], cam, t, ground_z) || !may_be(there.pos(), like, t, cam.pos))) continue;
            const double match = std::isfinite(like) ? 2 * std::max(i ? 1 - like : like, 0.05) : 1.0;
            cost_[i][j] = fits - 4 * std::log(match) - 2 * std::log(z_[j].confidence);
        }
    }
    assign(n, true);
    if (!nobody) settle_hidden(t, cam);
    assign(n, false);

    int result = det_of_[0];
    ++missed_;
    bool crossed = false;       // somebody covers a part of them, or they cover a part of somebody
    if (Outline o; !nobody && outline(subject_, cam, o))
        for (int j = 0; j < n; ++j) {
            if (!z_[j].ok || j == result) continue;
            // Whoever is much smaller or larger in the picture, or by that several metres nearer or farther away, is not the subject.
            const double size = (z_[j].bottom - z_[j].top) / std::max(o.bottom - o.top, 1e-6), apart = std::fabs(1 / size - 1) * o.range;
            const bool alike = size < kBesideSize && size > 1 / kBesideSize, cut = !z_[j].has_top || !z_[j].has_bottom;
            const bool covers = result >= 0 && ((alike && apart < kNearby) || cut) && overlap(det[j], det[result]) > 0;
            if (covers || (std::fabs(z_[j].u - o.u) < o.bottom - o.top && alike)) {
                beside_t_ = t;
                if (row_of_[j] > 0) others_[row_of_[j] - 1].beside = t;
            }
            crossed |= covers;
        }
    for (int i = 0; i <= kMaxOthers; ++i) {
        Track& k = i ? others_[i - 1] : subject_;
        if (det_of_[i] < 0) continue;
        const Measurement& z = z_[det_of_[i]];
        const double without = t - k.last_seen;     // s
        Innovation in{};
        const bool fits = innovate(k, z, cam, in);
        // After a missed picture their box has another size, and by that they would be more than a step away.
        const auto elsewhere = [&] {
            Track there;
            if (!(fits && std::fabs(in.size - k.size) > kOtherSize && z.has_top && z.has_bottom && start(there, z, cam, t, ground_z))) return false;
            const double far = std::hypot(there.x[0] - cam.pos.x, there.x[1] - cam.pos.y);
            return std::hypot(there.x[0] - k.x[0], there.x[1] - k.x[1]) > kSamePlace + kRangeError * far + kWalks * without;
        };
        if (i && (without > gap || (without > 1.5 * dt && elsewhere()))) {
            Track was = k;
            if (!start(k, z, cam, t, ground_z)) continue;
            k.other_since = was.other_since;
            k.guess = true;
            guard(k, t, cam.pos);
            // It may be another person who has come into the picture.  Unless they are where this one was, the vehicle keeps clear of that place too.
            if (std::hypot(k.x[0] - was.x[0], k.x[1] - was.x[1]) < kSamePlace + kRangeError * k.far) k.guarded = std::max(k.guarded, was.guarded);
            else was.used = false, keep(was, -1, t, cam.pos);
            continue;
        }
        if (!fits) continue;
        if (i == 0 && (coasting || crossed || (missed_ > 1 && t - beside_t_ < kBesideTime))) remember(t, coasting);
        update(k, in);
        if (!in.ranged) stand_on(k, cam, ground_z, dt);
        const double like = z.appearance;
        k.last_seen = t;
        k.size = in.size;
        ++k.hits;
        k.run = like < kLooksWrong ? 0 : k.run + 1;
        if (k.run <= 1) k.came = t;
        if (i && like >= kLooksRight && like - k.like > 2 * kLooksBetter) k.guess = true, k.together = 0;      // the subject may have taken their place
        if (std::isfinite(like))
            k.like = std::isfinite(k.like) ? k.like + std::max(1.0 / k.hits, std::min(1.0, dt / (i ? kLikeOthers : kLikeTime))) * (like - k.like) : like;
        if (i == 0) {
            last_ = k.pos(), went_ = k.pace, missed_ = 0;
            if (std::isfinite(like)) compared_ = t;
            sure_ = sure_ || (t - look_t_ >= kSecondLook && own_looks() >= kLooksRight);
        }
        // Innovations that keep pointing the same way mean that the person changes speed.
        const double w = std::min(1.0, dt / kTrendTime);
        const double range_rows = in.n > 1 ? in.nu[1] / std::sqrt(in.row_var[1]) : 0.0;
        k.trend_u += w * (in.nu[0] / std::sqrt(in.row_var[0]) - k.trend_u);
        k.trend_v += w * (range_rows - k.trend_v);
        k.trend = std::hypot(k.trend_u, k.trend_v) / std::sqrt(w / (2 - w));
        if (std::isfinite(in.size_error)) watch_posture(k, in, dt);
        if (i && result >= 0) {
            if (++k.together == kProven) k.other_since = std::min(k.other_since, t), k.proven = t, k.guess = false;
            if (overlap(det[det_of_[i]], det[result]) > 0) k.guess = true;      // who is in front of whom: from now on it may be the other way round
        }
        if (i && (k.hits >= kMet || t <= k.guarded)) guard(k, t, cam.pos);
    }

    if (result >= 0) follow_level(cam, dt);

    // Start following new people, but not a second box on somebody already matched.
    for (int j = 0; j < n; ++j) {
        if (row_of_[j] >= 0 || !z_[j].ok || z_[j].confidence < kMinConfidence) continue;
        bool fresh = true;
        for (int m = 0; m < n && fresh; ++m) fresh = row_of_[m] < 0 || overlap(det[j], det[m]) < 0.7;
        Track k;
        if (!fresh || !start(k, z_[j], cam, t, ground_z)) continue;
        k.far = std::hypot(k.x[0] - cam.pos.x, k.x[1] - cam.pos.y);
        k.together = result >= 0 ? 1 : 0;
        keep(k, j, t, cam.pos);
    }
    if (nobody) return -1;
    if (mistaken(t, n, cam.pos)) {
        if (result >= 0) {      // who was taken for them stays known as somebody else, unless they look right after all
            Track o = subject_;
            o.other_since = locked_t_;
            o.guess = true;
            guard(o, t, cam.pos);
            keep(o, result, t, cam.pos);
        }
        subject_ = before_;
        last_ = last_before_;
        went_ = went_before_;
        predict(subject_, t);
        for (Track& o : others_)        // that they were seen next to the wrong one says nothing, and whoever was beside both may be the right one
            if (o.other_since >= stored_t_ || (o.beside >= stored_t_ && o.other_since > locked_t_)) o.together = 0, o.other_since = kForever;
            else if (o.proven >= stored_t_) o.together = 0, o.guess = true;
        found_t_ = look_t_ = stored_t_ = kNever;
        sure_ = true;
        missed_ = 1;
        return t - subject_.last_seen > cfg_.coast_time ? reacquire(t, cam, n) : -1;
    }
    return searching ? reacquire(t, cam, n) : result;
}

// Somebody is about to be taken for the subject after a gap, `away` a long one, or while somebody else was so near that it may be them.  If that
// turns out to be wrong, the search goes on from here.
void Tracker::remember(double t, bool away) {
    if (subject_.last_seen - found_t_ > kProbation && (away || t - stored_t_ > kSecondLook)) {
        before_ = subject_;
        last_before_ = last_;
        went_before_ = went_;
        stored_t_ = t;
    }
    look_t_ = t;
    sure_ = false;
    if (!away) return;      // the average of the looks goes on, so that one bad comparison does not count for much
    found_t_ = t;
    subject_.like = kNaN;
}

// Whoever was taken for the subject looks wrong after all, or less like them than somebody else there who looks right, or nobody is there any more
// while somebody who looks right is elsewhere in the picture.
bool Tracker::mistaken(double t, int n, Vec3 eye) const {
    if (subject_.last_seen == t && !sure_ && t - look_t_ < kDoubt) {
        if (subject_.like < kLooksWrong && z_[det_of_[0]].appearance < kLooksWrong) return true;
        for (const Track& o : others_)
            if (o.used && o.last_seen == t && o.run >= kInARow && o.like >= std::max(kLooksRight, own_looks() + kLooksBetter) && may_be(o.pos(), o.like, t, eye, true)) return true;
    }
    if (subject_.last_seen - found_t_ > kProbation || t - subject_.last_seen <= kTrackingTime) return false;
    for (int j = 0; j < n; ++j)
        if (z_[j].ok && z_[j].confidence >= kReacquireConfidence && z_[j].appearance >= kLooksRight) return true;
    return false;
}

// While searching: accept a person who was seen in three pictures in a row, can have walked here from the last known place, is not known to be
// somebody else, and either looks right or, where the looks say nothing, also after some comparisons, is the only one in the picture who comes
// into question.
int Tracker::reacquire(double t, const CameraPose& cam, int n) {
    int best = -1, candidates = 0;
    double best_like = 0;
    for (int j = 0; j < n; ++j) {
        if (!z_[j].ok || z_[j].confidence < kMinConfidence) continue;
        const Track* o = row_of_[j] > 0 ? &others_[row_of_[j] - 1] : nullptr;
        // What is remembered of their looks may speak against them.  To speak for them this picture has to show it: it may be somebody else by now.
        const double like = !o ? z_[j].appearance : o->like >= kLooksRight && std::isnan(z_[j].appearance) ? kNaN : o->like;
        if ((o && o->other() && !(o->guess && like >= kLooksRight)) || like < kLooksWrong) continue;
        ++candidates;
        if (!o || o->run < kInARow || z_[j].confidence < kReacquireConfidence || !may_be(o->pos(), like, t, cam.pos)) continue;
        const double right = like >= kLooksRight ? like : 0;
        if (std::isfinite(like) && right == 0 && t - o->came < kSeveralLooks) continue;
        if (best < 0 || right > best_like) { best = j; best_like = right; }
    }
    if (best < 0 || (best_like == 0 && candidates != 1)) return -1;
    Track& o = others_[row_of_[best] - 1];
    // The person was measured with the standard height; the subject's own height may be known better.
    const double upright = subject_.upright, upright_var = subject_.upright_var;
    const Vec3 feet = cam.pos + std::exp(upright) * (o.pos() - cam.pos);
    remember(t, true);
    subject_ = o;
    subject_.x[0] = feet.x, subject_.x[1] = feet.y, subject_.x[2] = feet.z;
    subject_.x[6] = subject_.upright = upright;
    subject_.upright_var = upright_var;
    subject_.together = 0;
    if (std::isfinite(subject_.like)) compared_ = t;
    last_ = subject_.pos();
    went_ = subject_.pace;
    lost_ = false;
    missed_ = 0;
    o.used = false;
    o.guarded = kNever;
    return best;
}

int Tracker::update_status(double t) {
    if (!locked_) return DR_TRACK_IDLE;
    const double unseen = t - subject_.last_seen;
    if (unseen > cfg_.lost_time) lost_ = true;
    if (lost_) return DR_TRACK_LOST;
    return unseen <= kTrackingTime ? DR_TRACK_TRACKING : unseen <= cfg_.coast_time ? DR_TRACK_COASTING : DR_TRACK_SEARCHING;
}

// Direction of travel: follows the heading of the velocity while the subject walks, at most 60 deg/s.  In the first moments
// after the lock the estimate of the range settles, which looks like walking.
void Tracker::update_course(const Track& now, bool tracking, double dt) {
    if (!tracking || std::hypot(now.x[3], now.x[4]) < cfg_.course_min_speed) return;
    if (!course_valid_ && (now.t < locked_t_ + kSettleTime || norm(now.pace) < cfg_.course_min_speed)) return;
    const double heading = std::atan2(now.x[4], now.x[3]);
    if (!course_valid_) course_ = heading;
    course_valid_ = true;
    const double error = steady_turn(wrap(heading - course_), turn_dir_);
    course_ = wrap(course_ + clamp(error * std::min(1.0, dt / 0.8), -deg(60) * dt, deg(60) * dt));
}

void Tracker::rebase(Vec3 pivot, Vec3 shift, double turn) {
    const double c = std::cos(turn), s = std::sin(turn);
    const auto move = [&](double& x, double& y, double& z) {
        const double dx = x - pivot.x, dy = y - pivot.y;
        x = pivot.x + c * dx - s * dy + shift.x;
        y = pivot.y + s * dx + c * dy + shift.y;
        z += shift.z;
    };
    move(subject_.x[0], subject_.x[1], subject_.x[2]);
    for (Track& o : others_) move(o.x[0], o.x[1], o.x[2]);
    move(seen_from_.x, seen_from_.y, seen_from_.z);
    move(last_.x, last_.y, last_.z);
    move(before_.x[0], before_.x[1], before_.x[2]);
    move(last_before_.x, last_before_.y, last_before_.z);
    course_ = wrap(course_ + turn);
    level_ += shift.z;
}

}  // namespace dragon
