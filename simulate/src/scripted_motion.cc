#include "scripted_motion.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace grove_g1
{
namespace
{

constexpr std::string_view kPathPrefix = "path_";
constexpr double kTurnRate = 3.0;  // rad/s
// How far ahead of a body, and how far to either side of its way, a robot stands in it, centre to centre,
// m: about half of each and an arm's swing.
constexpr double kAhead = 0.9;
constexpr double kBeside = 0.6;

/// One stretch of a path: a wait, a turn on the spot or a straight walk.
struct Stretch
{
    double from[2];
    double to[2];
    double yaw;         // As it begins.
    double turn;        // By its end, rad.
    double seconds;
};

struct Path
{
    int mocap;                      // Index into mocap_pos and mocap_quat.
    mjtNum upright[4];              // The body's own orientation in the scene.
    std::vector<Stretch> stretches;
    double seconds;                 // Of one round.
    bool goes_round;
    double walked;                  // How far into the round the body is, s.
};

/// The turn from @p from to @p to the short way, rad.
double Turn(double from, double to)
{
    return std::remainder(to - from, 2.0 * mjPI);
}

/// A path's numbers: the first says whether it goes round, then kPerPoint a point.
constexpr int kPerPoint = 4;

bool GoesRound(const mjtNum* numbers) { return numbers[0] != 0.0; }

std::vector<Stretch> Lay(const mjtNum* numbers, int count)
{
    const bool goes_round = GoesRound(numbers);
    const int points = (count - 1) / kPerPoint;
    const auto of = [&](int point, int what) {
        return numbers[1 + kPerPoint * (point % points) + what];
    };
    const auto x = [&](int point) { return of(point, 0); };
    const auto y = [&](int point) { return of(point, 1); };
    const auto heading = [&](int point) {
        return std::atan2(y(point + 1) - y(point), x(point + 1) - x(point));
    };
    const int legs = goes_round ? points : points - 1;
    std::vector<Stretch> stretches;
    // Going round it comes to the first point from the last.
    double yaw = heading(goes_round ? legs - 1 : 0);
    for (int leg = 0; leg < legs; ++leg)
    {
        const double here[2] = { x(leg), y(leg) };
        const double next[2] = { x(leg + 1), y(leg + 1) };
        const double turn = Turn(yaw, heading(leg));
        const double wait = std::max<double>(0.0, of(leg, 2));
        const double length = std::hypot(next[0] - here[0], next[1] - here[1]);
        stretches.push_back({ { here[0], here[1] }, { here[0], here[1] }, yaw, 0.0, wait });
        stretches.push_back(
            { { here[0], here[1] }, { here[0], here[1] }, yaw, turn, std::abs(turn) / kTurnRate });
        stretches.push_back(
            { { here[0], here[1] }, { next[0], next[1] }, heading(leg), 0.0, length / of(leg, 3) });
        yaw = heading(leg);
    }
    return stretches;
}

/// Whether the numbers are a path of two points or more, with a speed for each leg.
bool IsPath(const mjtNum* numbers, int count)
{
    const int points = (count - 1) / kPerPoint;
    if (points < 2 || (count - 1) % kPerPoint != 0)
    {
        return false;
    }
    const int legs = GoesRound(numbers) ? points : points - 1;
    for (int leg = 0; leg < legs; ++leg)
    {
        if (!(numbers[1 + kPerPoint * leg + 3] > 0.0))
        {
            return false;
        }
    }
    return true;
}

std::vector<Path> ReadPaths(const mjModel* model)
{
    std::vector<Path> paths;
    for (int n = 0; n < model->nnumeric; ++n)
    {
        const char* name = mj_id2name(model, mjOBJ_NUMERIC, n);
        if (name == nullptr || std::string_view(name).rfind(kPathPrefix, 0) != 0)
        {
            continue;
        }
        const char* body_name = name + kPathPrefix.size();
        const int body = mj_name2id(model, mjOBJ_BODY, body_name);
        const mjtNum* numbers = model->numeric_data + model->numeric_adr[n];
        const int count = model->numeric_size[n];
        if (body < 0 || model->body_mocapid[body] < 0 || !IsPath(numbers, count))
        {
            std::fprintf(stderr,
                         "[grove_g1] %s: needs a mocap body %s, a 0 or 1 and four numbers for each of "
                         "two points or more, the speeds above 0\n",
                         name, body_name);
            continue;
        }
        Path path;
        path.mocap = model->body_mocapid[body];
        mju_copy4(path.upright, model->body_quat + 4 * body);
        path.goes_round = GoesRound(numbers);
        path.stretches = Lay(numbers, count);
        path.seconds = 0.0;
        path.walked = 0.0;
        for (const Stretch& stretch : path.stretches)
        {
            path.seconds += stretch.seconds;
        }
        std::fprintf(stderr, "[grove_g1] %s walks its path in %.1f s\n", body_name, path.seconds);
        paths.push_back(std::move(path));
    }
    return paths;
}

/// The root bodies of all that has an actuator.
std::vector<int> ReadRobots(const mjModel* model)
{
    std::vector<int> robots;
    for (int actuator = 0; actuator < model->nu; ++actuator)
    {
        if (model->actuator_trntype[actuator] != mjTRN_JOINT)
        {
            continue;
        }
        const int joint = model->actuator_trnid[2 * actuator];
        const int root = model->body_rootid[model->jnt_bodyid[joint]];
        if (std::find(robots.begin(), robots.end(), root) == robots.end())
        {
            robots.push_back(root);
        }
    }
    return robots;
}

/// The stretch the body is on, and how much of it lies behind it, 0 to 1.
std::pair<const Stretch*, double> Where(const Path& path)
{
    double left = path.walked;
    // The last stretch takes what rounding leaves over.
    const Stretch* at = &path.stretches.back();
    for (const Stretch& stretch : path.stretches)
    {
        if (left < stretch.seconds)
        {
            at = &stretch;
            break;
        }
        left -= stretch.seconds;
    }
    return { at, at->seconds > 0.0 ? std::min(left / at->seconds, 1.0) : 1.0 };
}

/// Whether one of @p robots stands right ahead of a body that walks.
bool IsBlocked(const Path& path, const std::vector<int>& robots, const mjData* data)
{
    const Stretch& on = *Where(path).first;
    const double way[2] = { on.to[0] - on.from[0], on.to[1] - on.from[1] };
    const double length = std::hypot(way[0], way[1]);
    if (length == 0.0)
    {
        return false;
    }
    const mjtNum* here = data->mocap_pos + 3 * path.mocap;
    return std::any_of(robots.begin(), robots.end(), [&](int robot) {
        const mjtNum* there = data->xpos + 3 * robot;
        const double apart[2] = { there[0] - here[0], there[1] - here[1] };
        const double ahead = (way[0] * apart[0] + way[1] * apart[1]) / length;
        const double beside = (way[0] * apart[1] - way[1] * apart[0]) / length;
        return ahead > 0.0 && ahead < kAhead && std::abs(beside) < kBeside;
    });
}

void Put(const Path& path, mjData* data)
{
    const auto [at, share] = Where(path);
    mjtNum* position = data->mocap_pos + 3 * path.mocap;
    position[0] = at->from[0] + share * (at->to[0] - at->from[0]);
    position[1] = at->from[1] + share * (at->to[1] - at->from[1]);
    const mjtNum up[3] = { 0.0, 0.0, 1.0 };
    mjtNum facing[4];
    mju_axisAngle2Quat(facing, up, at->yaw + share * at->turn);
    mju_mulQuat(data->mocap_quat + 4 * path.mocap, facing, path.upright);
}

}  // namespace

void MoveScriptedBodies(const mjModel* model, mjData* data)
{
    static const mjModel* read = nullptr;
    static mjtNum last = 0.0;
    static std::vector<Path> paths;
    static std::vector<int> robots;
    // A model loaded again can lie where the last one did; its time starts again as well.
    if (model != read || data->time < last)
    {
        paths = ReadPaths(model);
        robots = ReadRobots(model);
        read = model;
        last = 0.0;
    }
    const double passed = data->time - last;
    last = data->time;
    for (Path& path : paths)
    {
        if (!IsBlocked(path, robots, data))
        {
            path.walked = path.goes_round ? std::fmod(path.walked + passed, path.seconds)
                                          : std::min(path.walked + passed, path.seconds);
        }
        Put(path, data);
    }
}

}  // namespace grove_g1
