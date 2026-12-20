#pragma once
#include "hw/circuit.hpp"
#include <atomic>
#include <cctype>
#include <ctrl_settings.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
using namespace pvess;
namespace fs = std::filesystem;
using Str = std::string;

struct Options
{
    std::map<Str, Str> values;
    void parse(const Str& arg)
    {
        auto pos = arg.find('=');
        if (pos == Str::npos || !pos || !values.emplace(arg.substr(0, pos), arg.substr(pos + 1)).second)
            throw std::invalid_argument("expected unique key=value: " + arg);
    }
    Str get(const Str& key, const Str& fallback)
    {
        auto it = values.find(key);
        if (it == values.end())
            return fallback;
        auto s = it->second;
        values.erase(it);
        return s;
    }
    double num(const Str& key, double value, double lo, double hi)
    {
        auto s = get(key, "");
        if (s.empty())
            return value;
        size_t used = 0;
        auto f = std::stod(s, &used);
        if (used != s.size() || !std::isfinite(f) || f < lo || f > hi)
            throw std::invalid_argument("out of range: " + key);
        return f;
    }
    int integer(const Str& key, int value, int lo, int hi)
    {
        double x = num(key, value, lo, hi);
        if (std::floor(x) != x)
            throw std::invalid_argument("integer required: " + key);
        return int(x);
    }
};
using File = std::unique_ptr<FILE, decltype(&std::fclose)>;
inline File output(const Str& name)
{
    File fp(std::fopen(name.c_str(), "wb"), &std::fclose);
    if (!fp)
        throw std::runtime_error("cannot write " + name);
    return fp;
}
inline void log_controller(FILE* f, const Output& u)
{
    std::fprintf(f,
        ",%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d",
        u.ud,
        u.uq,
        u.theta,
        u.pll,
        u.omega,
        u.emf,
        u.hd,
        u.hq,
        u.rd,
        u.rq,
        u.zd,
        u.zq,
        u.p,
        u.q,
        u.limit);
}

inline double grid_x(const Setup& b, double scr)
{
    return (1. / (1. + b.ratio)) / scr / std::sqrt(1. + 1. / (b.xr * b.xr));
}
struct Scenario
{
    Setup b, p;
    double pre, post, event, end;
    bool ipc, pwm;
    double dead;
    int bits;
    double bc, rc;
    bool diag;
    double noise;
    std::mt19937 rng;
    std::normal_distribution<double> gaussian;
    double dc;
    int steps, skip;
    double x0, sag, jump, fault, clear;
    std::vector<double> tones;
    int axis;
    double mag, logstart;
    Str filename, raw;
    double rawstart, rawend;
    bool compact;
    Str method;
};
inline Scenario parse_scenario(Options& o, bool batch, bool cctl)
{
    Setup b{}, p{};
    auto& x = b.p;
    auto& y = p.p;
    auto mode = o.get("mode", "auto");
    if (mode == "auto")
        b.mode = Mode::automatic;
    else if (mode == "timed")
        b.mode = Mode::timed;
    else if (mode != "fixed")
        throw std::invalid_argument("mode=fixed|timed|auto");
    const bool low = o.integer("low", 0, 0, 1);
    const double pre = o.num("pre", 2.5, .2, 100), post = o.num("post", low ? 2.05 : 1.6, .2, 100);
    const double event = o.num("event", .4, 0, 60), end = o.num("t", 1, Ts, 60);
    const bool ipc = o.integer("ipc", 0, 0, 1), pwm = o.integer("pwm", 1, 0, 1);
    if (batch && ipc)
        throw std::invalid_argument("use in-process controllers for batch");
    b.start = o.num("a", 0, 0, 1);
    b.direction = o.integer("reverse", 0, 0, 1) ? -1 : 1;
    b.threshold = o.num("threshold", low ? 2.28 : 1.85, .1, 100);
    b.hysteresis = o.num("hyst", .10, 0, 10);
    b.dwell = o.integer("dwell", 12, 1, 10000);
    b.duration = o.num("duration", .2, Ts, 60);
    b.trigger = int(std::llround(o.num("trigger", event, 0, 60) / Ts));
    b.arm = int(std::llround(o.num("arm", .15, 0, 60) / Ts));
    if (low)
    {
        x.low = y.low = true;
        x.fn = 7;
        y.fn = 11;
        x.H = .10;
        x.D = 10;
        x.kq = .04;
        x.fq = 30;
        x.fleak = 10;
    }
    x.x = o.num("xb", low ? .12 : .115, .005, 2);
    y.x = o.num("xp", low ? .12 : .05, .005, 2);
    x.i0 = o.num("ib", low ? -.60 : .6, -1.2, 1.2);
    y.i0 = o.num("ip", low ? .90 : .85, 0, 1.2);
    x.fc = o.num("fb", low ? 400 : 350, 10, 2000);
    y.fc = o.num("fp", low ? 400 : 375, 10, 2000);
    x.fzero = o.num("zb", low ? .5 / .12 : 62, 1, 300);
    y.fzero = o.num("zp", low ? .5 / .12 : 62, 1, 300);
    x.tau = o.num("tb", low ? 1 / (twopi * 400) : .0026, 1e-5, 1);
    y.tau = o.num("tp", low ? 1 / (twopi * 400) : .0004, 1e-5, 1);
    x.rv = o.num("rv", low ? .03 : .1, 0, 2);
    x.xv = o.num("xv", low ? .05 : .09, .005, 2);
    x.linear = o.integer("linear", 0, 0, 1);
    if (low && x.linear)
        throw std::invalid_argument("linear=1 applies to the virtual admittance profile only");
    const auto method = o.get("method", "");
    if (!method.empty())
    {
        if (low || x.linear)
            throw std::invalid_argument("method selects the transfer, omit low=1 and linear=1");
        if (method == "x")
            x.transfer = Transfer::reactance;
        else if (method == "y")
            x.transfer = Transfer::blend;
        else if (method == "gao")
            x.transfer = Transfer::match;
        else if (method == "latch")
            x.transfer = Transfer::latch;
        else if (method == "track")
            x.transfer = Transfer::track;
        else
            throw std::invalid_argument("method=x|y|gao|latch|track");
        if (edge_transfer(x.transfer) && b.mode == Mode::fixed)
            throw std::invalid_argument("edge transfer needs timed or auto mode");
        if (x.transfer == Transfer::track)
            x.track_hz = o.num("track_hz", 50., .01, 5000.);
    }
    // Existing LC batch files may explicitly name the circuit.
    if (!o.integer("lc", 1, 0, 1) || o.integer("clamp", 0, 0, 1))
        throw std::invalid_argument("only LC with a nonzero grid impedance is supported");
    b.ratio = o.num("ratio", 1., .2, 5.);
    y.dc_h = o.num("hdc", 0., 0., 1.);
    y.dc_hz = o.num("fdc", 15., 1., 100.);
    if (y.dc_h > 0. && y.dc_h < .005)
        throw std::invalid_argument("hdc must be zero or at least 5 ms");
    const double dead = o.num("dead", 0., 0., 5.) * 1e-6;
    const int bits = o.integer("bits", 0, 0, 24);
    if ((bits && bits < 8) || (dead && !pwm))
        throw std::invalid_argument("check ADC bits and PWM dead time");
    const double bc = o.num("bc", .03 * (1. + b.ratio), .001, 1.);
    const double rc = o.num("rc", .20 / (1. + b.ratio), 0., 2.);
    x.dual = o.integer("dual", 0, 0, 2);
    if (x.dual)
    {
        if (low || x.transfer != Transfer::reactance || x.linear)
            throw std::invalid_argument("dual requires method=x");
        x.kv = o.num("kv", .5, .001, 50);
        x.kiv = o.num("kiv", 754., .001, 50000);
        x.fx = o.num("fx", 3., .01, 200);
        x.bc_rc = bc * rc;
    }
    x.damp = o.integer("damp", 0, 0, 5);
    x.protect = o.integer("protect", x.damp == 5 ? 2 : 0, 0, 2);
    if (x.damp == 5)
    {
        if (x.protect != 2)
            throw std::invalid_argument("damp=5 requires protect=2");
        x.damp = 3;
    }
    x.vtrip = o.num("vtrip", x.vtrip, .1, .99);
    x.itrip = o.num("itrip", x.itrip, .1, 5.);
    x.recovery = o.num("rec", x.recovery, Ts, 1.);
    x.tvi_on = o.num("tvi", x.tvi_on, .1, 3.);
    x.kr = o.num("kr", x.kr, 0., 5.);
    x.emergency = o.num("ifault", x.emergency, .1, 2.);
    x.support = o.num("support", 1., 0., 1.);
    x.arrest = o.num("arrest", x.arrest, 0., 1.);
    x.align = o.num("align", x.align, 0., 200.);
    x.ramp = o.num("ramp", x.ramp, Ts, .2);
    x.transient = o.num("transient", x.transient, 0., 4.);
    x.curtail = o.num("curtail", x.curtail, 0., 1.);
    x.qgain = o.num("qgain", x.qgain, 0., 6.);
    x.angle_error = o.num("angle", 0., -60., 60.) * twopi / 360.;
    x.emf_error = o.num("de", 0., -.2, .2);
    b.floor = o.num("floor", 1.8, .1, 10.);
    b.nlock = o.integer("nlock", 12, 1, 10000);
    b.xr = o.num("xr", 10., 1., 100.);
    b.repeat = int(std::llround(o.num("repeat", 0., 0., 10.) / Ts));
    const bool diag = o.integer("diag", cctl, 0, 1);
    if (b.repeat && (mode != "timed" || b.repeat * Ts <= b.duration + Ts || b.trigger * Ts < event))
        throw std::invalid_argument("repeat requires timed mode and separate events");
    if (x.protect && low)
        throw std::invalid_argument("protection requires low=0");
    if (low && x.damp)
        throw std::invalid_argument("filter damping path is for the virtual admittance profile only");
    if (edge_transfer(x.transfer) && x.damp && !(x.transfer == Transfer::latch && x.damp == 3))
        throw std::invalid_argument("use damp=3 only for latch, no damping for gao or track");
    x.kd = o.num("kd", x.kd, -50., 50.);
    x.kqj = o.num("kqj", x.kqj, -50., 50.);
    x.fd = o.num("fd", x.fd, 1., 9000.);
    x.bw = o.num("bw", x.bw, 1., 10000.);
    x.rise = o.num("rise", x.rise, .0001, 1.);
    x.fall = o.num("fall", x.fall, 0., 1.);
    x.stop = o.num("stop", x.stop, 0., 1.);
    x.head = o.num("head", x.head, .00001, 2.);
    x.dmax = o.num("dmax", x.dmax, .00001, 3.);
    if (x.rise > x.fall || x.fall >= x.stop)
        throw std::invalid_argument("expected rise <= fall < stop");
    // Voltage disturbance applied to the Thevenin source, outside the control tasks.
    const double sag = o.num("sag", 1., 0., 1.5), jump = o.num("jump", 0., -180., 180.) * twopi / 360.;
    const double fault = o.num("fault", event + .05, 0., 61.), clear = o.num("clear", fault + .04, 0., 62.);
    if (clear <= fault)
        throw std::invalid_argument("expected fault < clear");
    const double noise = o.num("noise", 0., 0., .1);
    std::mt19937 rng(o.integer("seed", 42, 0, 2147483647));
    std::normal_distribution<double> gaussian(0., 1.);
    x.imax = y.imax = o.num("imax", 1.35, .1, 3);
    const double dc = o.num("vdc", 800, 400, 1400) / (400. * std::sqrt(2. / 3));
    x.vmax = y.vmax = std::min(1.32, dc / std::sqrt(3.));
    const int steps = o.integer("steps", cctl ? PVESS_MNA_STEPS : 8, 1, cctl ? 50000 : 256),
              skip = o.integer("stride", 1, 1, PVESS_CONTROL_HZ);
    const double x0 = grid_x(b, o.num("base", post, .2, 100));
    const double mag = o.num("amp", 0, -.02, .02);
    const int axis = o.integer("axis", 0, 0, 1);
    std::vector<double> tones;
    std::istringstream ss(o.get("tones", ""));
    Str field;
    while (std::getline(ss, field, ','))
    {
        size_t used = 0;
        double hz = std::stod(field, &used);
        if (used != field.size())
            throw std::invalid_argument("invalid tone");
        if (!(hz > 0 && hz < 10000))
            throw std::invalid_argument("invalid tone");
        tones.push_back(hz);
    }
    const double logstart = o.num("logstart", 0, 0, 60);
    auto filename = o.get("out", "waveform.csv"), raw = o.get("raw", "");
    const double rawstart = o.num("rawstart", event, 0, 60), rawend = o.num("rawend", event + .002, 0, 60);
    const bool compact = o.integer("compact", 0, 0, 1);
    if (filename == raw)
        throw std::invalid_argument("raw and out must differ");
    return {b,
        p,
        pre,
        post,
        event,
        end,
        ipc,
        pwm,
        dead,
        bits,
        bc,
        rc,
        diag,
        noise,
        rng,
        gaussian,
        dc,
        steps,
        skip,
        x0,
        sag,
        jump,
        fault,
        clear,
        tones,
        axis,
        mag,
        logstart,
        filename,
        raw,
        rawstart,
        rawend,
        compact,
        method};
}

// Validate all names before opening the first output or dispatching batch workers.
// Replay files may be shared for reading, but no worker may write to an input.
struct TracePaths
{
    std::set<Str> inputs, outputs;
    static Str key(const Str& name)
    {
        auto path = fs::weakly_canonical(fs::absolute(name)).string();
#ifdef _WIN32
        std::transform(path.begin(), path.end(), path.begin(), [](unsigned char c) { return char(std::tolower(c)); });
#endif
        return path;
    }
    void read_only(const Str& name)
    {
        auto path = key(name);
        if (outputs.count(path))
            throw std::invalid_argument("input/output collision: " + name);
        inputs.insert(path);
    }
    void add(const Options& opts)
    {
        const auto& values = opts.values;
        if (values.count("replay") && !values.at("replay").empty())
            read_only(values.at("replay"));
        for (const char* field : {"out", "raw", "timing", "io", "edges"})
        {
            const auto it = values.find(field);
            if (it == values.end() && Str(field) != "out")
                continue;
            const Str name = it == values.end() ? "waveform.csv" : it->second;
            if (name.empty())
            {
                if (Str(field) == "out")
                    throw std::invalid_argument("empty output path");
                continue;
            }
            const auto path = key(name);
            if (inputs.count(path) || !outputs.insert(path).second)
                throw std::invalid_argument("duplicate file path or read-only output: " + name);
        }
    }
};

template <class Run> int run_cli(int argc, char** argv, Run simulate)
{
    try
    {
        Options args;
        for (int i = 1; i < argc; ++i)
            args.parse(argv[i]);
        fs::path dir = fs::absolute(argv[0]).parent_path();
        auto batch = args.get("batch", "");
        TracePaths paths;
        if (batch.empty())
        {
            paths.add(args);
            simulate(args, dir, false);
            return 0;
        }
        int jobs = args.integer("jobs", 4, 1, 64);
        if (!args.values.empty())
            throw std::invalid_argument("use batch=cases.txt jobs=N");
        std::ifstream stream(batch);
        Str line, item;
        if (!stream)
            throw std::runtime_error("batch not found");
        std::vector<Options> runs;
        paths.read_only(batch);
        while (std::getline(stream, line))
        {
            std::istringstream in(line);
            Options opts;
            while (in >> item && item.front() != '#')
                opts.parse(item);
            if (opts.values.empty())
                continue;
            if (!opts.values.count("out"))
                throw std::invalid_argument("batch row needs out=...");
            paths.add(opts);
            runs.push_back(opts);
        }
        if (runs.empty())
            throw std::invalid_argument("empty batch");
        std::atomic<size_t> next{0}, errors{0};
        std::mutex lock;
        std::vector<std::thread> pool;
        for (int j = 0; j < jobs; ++j)
            pool.emplace_back([&] {
                for (size_t k = next++; k < runs.size(); k = next++)
                {
                    try
                    {
                        simulate(runs[k], dir, true);
                    }
                    catch (std::exception& e)
                    {
                        ++errors;
                        std::lock_guard<std::mutex> g(lock);
                        std::cerr << "case " << k << ": " << e.what() << '\n';
                    }
                }
            });
        for (auto& worker : pool)
            worker.join();
        std::cout << runs.size() << " cases, " << errors << " errors\n";
        return errors ? 1 : 0;
    }
    catch (std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
