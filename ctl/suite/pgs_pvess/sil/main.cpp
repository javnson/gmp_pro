#include "circuit.hpp"
#include "pipe.hpp"
#include <atomic>
#include <cctype>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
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
File output(const Str& name)
{
    File fp(std::fopen(name.c_str(), "wb"), &std::fclose);
    if (!fp)
        throw std::runtime_error("cannot write " + name);
    return fp;
}
void log_controller(FILE* f, const Output& u)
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
void simulate(Options o, fs::path dir, bool batch)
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
    const double event = o.num("event", .4, 0, 60), end = o.num("t", 1, .00005, 60);
    const bool ipc = o.integer("ipc", 0, 0, 1), pwm = o.integer("pwm", 0, 0, 1), clamp = o.integer("clamp", 0, 0, 1);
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
    x.imax = y.imax = o.num("imax", 1.35, .1, 3);
    const double dc = o.num("vdc", 800, 400, 1400) / (400. * std::sqrt(2. / 3));
    x.vmax = y.vmax = std::min(1.32, dc / std::sqrt(3.));
    const int steps = o.integer("steps", 8, 1, 256), skip = o.integer("stride", 1, 1, 20000);
    auto xgrid = [&](double scr) {  return clamp  ?  0.  :  .5  /  scr  /  std::sqrt(1.01); };
    const double x0 = xgrid(o.num("base", post, .2, 100)), drop = x0 * (x.i0 + y.i0);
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
    if (!o.values.empty())
        throw std::invalid_argument("unknown option " + o.values.begin()->first);
    Node<PV> pn;
    Node<ESS> bn;
#ifdef _WIN32
    Pipe bc, pc;
    if (ipc)
    {
        bc.init(dir / "pvess_ess_ctrl.exe", b);
        pc.init(dir / "pvess_pv_ctrl.exe", p);
    }
#else
    if (ipc)
        throw std::invalid_argument("this pipe transport requires Windows");
#endif
    bn.init(b);
    pn.init(p);
    Circuit z(x, y);
    DQ ub{1 + x.r * x.i0, x.x * x.i0}, up{1 + y.r * y.i0, y.x * y.i0};
    auto f = output(filename);
    std::fputs("t,scr,estimate,excitation,fire,a,vd,vq,bd,bq,pd,pq,eg_d,eg_q,peak_b,peak_p,bmd,bmq,pmd,pmq", f.get());
    if (!compact)
        for (auto role : {"b", "p"})
            for (auto signal :
                {"ud", "uq", "angle", "pll", "speed", "emf", "hd", "hq", "rd", "rq", "zd", "zq", "P", "Q", "limit"})
                std::fprintf(f.get(), ",%s_%s", role, signal);
    std::fputs("\n", f.get());
    File g(nullptr, &std::fclose);
    if (!raw.empty())
    {
        g = output(raw);
        std::fputs("start,end,bridge_b,bridge_p,grid,pcc,ib,ip,ig\n", g.get());
    }
    const int stop = int(std::llround(end / Ts)), trip = int(std::llround(event / Ts));
    for (int k = 0; k < stop; ++k)
    {
        double t = k * Ts;
        Sample vs{}, ps{};
        vs.k = ps.k = k;
        vs.u = {z.v.d, z.v.q, z.b.d, z.b.q, 0};
        ps.u = {z.v.d, z.v.q, z.p.d, z.p.q, 0};
        vs.gd = z.b.d + z.p.d;
        vs.gq = z.b.q + z.p.q;
        vs.md = z.mean.d;
        vs.mq = z.mean.q;
        Reply rb, rp;
#ifdef _WIN32
        if (ipc)
        {
            bc.send(vs);
            pc.send(ps);
            rb = bc.read();
            rp = pc.read();
        }
        else
#endif
        {
            rb = bn.step(vs);
            rp = pn.step(ps);
        }
        const double grid = k < trip ? pre : post;
        DQ eg{1 - drop * .1, -drop};
        for (size_t j = 0; j < tones.size(); ++j)
            (axis ? eg.q : eg.d) += mag * std::sin(twopi * (t * tones[j] - .5 * j * (j + 1) / tones.size()));
        if (!std::isfinite(z.b.d + z.p.d + z.v.d) || std::abs(z.b.d) + std::abs(z.p.d) > 100.)
            throw std::runtime_error("diverged at k=" + std::to_string(k));
        if (k % skip == 0 && t >= logstart)
        {
            std::fprintf(f.get(),
                "%.9g,%.8g,%.9g,%.8g,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.9g,%.9g",
                t,
                grid,
                rb.scr,
                rb.excitation,
                rb.triggered,
                rb.a,
                z.v.d,
                z.v.q,
                z.b.d,
                z.b.q,
                z.p.d,
                z.p.q,
                eg.d,
                eg.q,
                z.peakB,
                z.peakP);
            std::fprintf(f.get(), ",%.12g,%.12g,%.12g,%.12g", z.meanB.d, z.meanB.q, z.meanP.d, z.meanP.q);
            if (!compact)
            {
                log_controller(f.get(), rb.y);
                log_controller(f.get(), rp.y);
            }
            std::fputs("\n", f.get());
        }
        z.advance(t, ub, up, eg, xgrid(grid), steps, pwm, dc, (t >= rawstart && t < rawend) ? g.get() : nullptr);
        ub = {rb.y.ud, rb.y.uq};
        up = {rp.y.ud, rp.y.uq};
    }
    if (std::fflush(f.get()) || std::ferror(f.get()) || (g && (std::fflush(g.get()) || std::ferror(g.get()))))
        throw std::runtime_error("trace write failed");
#ifdef _WIN32
    if (ipc)
    {
        bc.finish();
        pc.finish();
    }
#endif
}
int main(int argc, char** argv)
{
    try
    {
        Options args;
        for (int i = 1; i < argc; ++i)
            args.parse(argv[i]);
        fs::path dir = fs::absolute(argv[0]).parent_path();
        auto batch = args.get("batch", "");
        if (batch.empty())
        {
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
        std::set<Str> files;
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
            for (auto key : {"out", "raw"})
                if (opts.values.count(key))
                {
                    auto path = fs::absolute(opts.values.at(key)).lexically_normal().string();
#ifdef _WIN32
                    std::transform(path.begin(), path.end(), path.begin(), [](unsigned char x) {
                        return char(std::tolower(x));
                    });
#endif
                    if (!files.insert(path).second)
                        throw std::invalid_argument("duplicate output " + path);
                }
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
