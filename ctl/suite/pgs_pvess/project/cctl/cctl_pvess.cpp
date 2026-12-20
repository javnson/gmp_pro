// PC owns only ADC acquisition, the delayed PWM latch, the LC circuit and logging.
// Local and UDP tests run the same serialized firmware service.
#include "scenario.hpp"
#include "xplt/link.hpp"

using namespace pvess::pil;
namespace
{
File optional_log(const Str& path)
{
    return path.empty() ? File(nullptr, &std::fclose) : output(path);
}
void simulate(Options o, fs::path, bool batch)
{
    auto s = parse_scenario(o, batch, true);
    auto& b = s.b;
    auto& x = b.p;
    auto& y = s.p.p;
    const Str transport = o.get("transport", "local"), host = o.get("bind", "");
    const Str timing = o.get("timing", ""), io = o.get("io", ""), replay = o.get("replay", "");
    const unsigned edge_steps = o.integer("edge_steps", PVESS_EDGE_STEPS, 1, 64);
    const Str edges = o.get("edges", "");
    const bool audit = o.integer("audit", 0, 0, 1);
    Settings cfg;
    cfg.ess = b;
    cfg.pv = s.p;
    cfg.dc = s.dc;
    cfg.bits = o.integer("adc", 16, 0, 32);
    cfg.period = o.integer("period", 2500, 0, 65535);
    cfg.raw_mean = o.integer("plain", 1, 0, 1) != 0;
    if (!o.values.empty())
        throw std::invalid_argument("unknown option " + o.values.begin()->first);
    if ((transport != "local" && transport != "udp") || ((transport == "udp") != !host.empty()) ||
        (batch && transport == "udp"))
        throw std::invalid_argument("use transport=local or one transport=udp bind=<PC IPv4> run");
    if (!good(cfg) || !s.pwm || s.bits || s.ipc || s.compact || s.skip != 1 || !s.diag)
        throw std::invalid_argument("requires LC PWM, fixed DC, adc=0/16/32, period=0 or 32..65535, full traces");
    int stop = int(std::llround(s.end / Ts)), trip = int(std::llround(s.event / Ts));
    std::ifstream playback;
    if (!replay.empty())
    {
        playback.open(replay, std::ios::binary);
        if (!playback || fs::file_size(replay) != size_t(stop) * sizeof(Adc) || !s.raw.empty() || !edges.empty())
            throw std::invalid_argument("replay requires one 23-double record per tick and no raw circuit log");
    }
    Circuit z(x, y, s.bc, s.rc, b.ratio);
    z.dead = s.dead;
    z.rx = 1. / b.xr;
    z.pwm_counts = cfg.period;
    z.edge_steps = edge_steps;
    auto edge_file = optional_log(edges);
    if (edge_file)
        std::fputs("t_edge,dt_before,dt_after,state_before,state_after,changed\n", edge_file.get());
    const DQ source{1 - s.x0 * (z.rx * z.grid.d - z.grid.q), -s.x0 * (z.grid.d + z.rx * z.grid.q)};
    const DQ fault{s.sag * (source.d * std::cos(s.jump) - source.q * std::sin(s.jump)),
        s.sag * (source.d * std::sin(s.jump) + source.q * std::cos(s.jump))};
    // The very first interval has only the known steady-state preload.
    pvess::ABC db = pwm_duty(Ts * .5, 1 + x.r * x.i0, x.x * x.i0, s.dc);
    pvess::ABC dp = pwm_duty(Ts * .5, 1 + y.r * y.i0, y.x * y.i0, s.dc);
    if (cfg.period)
        for (auto d : {&db, &dp})
            for (auto& v : *d)
                v = std::round(v * cfg.period) / cfg.period;
    auto f = output(s.filename), timefile = optional_log(timing), channels = optional_log(io),
         scope = optional_log(s.raw);
    if (timefile)
        std::fputs("k,cycles_pv,cycles_ess,cycles_ipc_total,cycles_total,rtt_us\n", timefile.get());
    if (scope)
        std::fputs("start,end,bridge_b,bridge_p,grid,pcc,ib,ip,ig\n", scope.get());
    if (channels)
    {
        std::fputs("k", channels.get());
        for (int i = 0; i < adc_channels; i++)
            std::fprintf(channels.get(), ",adc%d", i);
        for (auto group : {"active", "shadow"})
            for (int i = 0; i < 6; i++)
                std::fprintf(channels.get(), ",%s%d", group, i);
        std::fputs(",clip\n", channels.get());
    }
    if (replay.empty())
        std::fputs("t,scr,estimate,excitation,fire,a,vd,vq,bd,bq,pd,pq,eg_d,eg_q,peak_b,peak_p,bmd,bmq,pmd,pmq,gd,gq,"
                   "gmd,gmq,vcd,vcq",
            f.get());
    else
        std::fputs("t,estimate,excitation,fire,a", f.get());
    for (auto role : {"b", "p"})
        for (auto name :
            {"ud", "uq", "angle", "pll", "speed", "emf", "hd", "hq", "rd", "rq", "zd", "zq", "P", "Q", "limit"})
            std::fprintf(f.get(), ",%s_%s", role, name);
    std::fputs(",block,frozen,tvi,add_d,add_q,gate,window,b_pre,p_pre,bp,rev,clip,db_a,db_b,db_c,dp_a,dp_b,dp_c\n",
        f.get());
    Link link;
    link.start(cfg, host);
    for (int k = 0; k < stop; k++)
    {
        const double t = k * Ts;
        const double scr = k < trip || (b.repeat && k >= trip + b.repeat && k < trip + 2 * b.repeat) ? s.pre : s.post;
        DQ eg = t >= s.fault && t < s.clear ? fault : source;
        for (size_t j = 0; j < s.tones.size(); j++)
            (s.axis ? eg.q : eg.d) += s.mag * std::sin(twopi * (t * s.tones[j] - .5 * j * (j + 1) / s.tones.size()));
        Adc adc{};
        if (replay.empty())
        {
            const double nd = s.noise ? s.noise * s.gaussian(s.rng) : 0.;
            const double nq = s.noise ? s.noise * s.gaussian(s.rng) : 0.;
            adc = adc_snapshot(z, t, s.dc, nd, nq, cfg.raw_mean);
        }
        else if (!playback.read(reinterpret_cast<char*>(adc.data()), sizeof adc))
            throw std::runtime_error("short replay");
        for (double v : adc)
            if (!std::isfinite(v))
                throw std::runtime_error("non-finite ADC");
        auto r = link.run(adc, audit && k == 0);
        if (timefile)
            std::fprintf(timefile.get(),
                "%d,%u,%u,%u,%u,%.3f\n",
                k,
                r.cycles_p,
                r.cycles_b,
                r.ipc,
                r.total,
                link.elapsed);
        if (channels)
        {
            std::fprintf(channels.get(), "%d", k);
            for (int j = 0; j < adc_channels; j++)
                std::fprintf(channels.get(),
                    ",%.17g",
                    cfg.bits == 16 ? double(link.codes[j]) : (cfg.bits == 32 ? double(float(adc[j])) : adc[j]));
            for (auto duty : {db, dp})
                for (auto v : duty)
                    std::fprintf(channels.get(), ",%.17g", v);
            for (auto v : r.duty)
                std::fprintf(channels.get(), ",%.17g", v);
            std::fprintf(channels.get(), ",%u\n", link.clip);
        }
        if (t >= s.logstart)
        {
            auto& a = r.b;
            auto& u = a.y;
            std::fprintf(f.get(), "%.9g", t);
            if (replay.empty())
                std::fprintf(f.get(), ",%.12g", scr);
            std::fprintf(f.get(), ",%.12g,%.12g,%d,%.12g", a.scr, a.excitation, a.triggered, a.a);
            if (replay.empty())
                for (double v : {z.v.d,
                         z.v.q,
                         z.b.d,
                         z.b.q,
                         z.p.d,
                         z.p.q,
                         eg.d,
                         eg.q,
                         z.peakB,
                         z.peakP / b.ratio,
                         z.meanB.d,
                         z.meanB.q,
                         z.meanP.d,
                         z.meanP.q,
                         z.grid.d,
                         z.grid.q,
                         z.meanGrid.d,
                         z.meanGrid.q,
                         z.cap.d,
                         z.cap.q})
                    std::fprintf(f.get(), ",%.12g", v);
            for (const auto* q : {&u, &r.p.y})
            {
                for (double v : {q->ud,
                         q->uq,
                         q->theta,
                         q->pll,
                         q->omega,
                         q->emf,
                         q->hd,
                         q->hq,
                         q->rd,
                         q->rq,
                         q->zd,
                         q->zq,
                         q->p,
                         q->q})
                    std::fprintf(f.get(), ",%.17g", v);
                std::fprintf(f.get(), ",%d", q->limit);
            }
            std::fprintf(f.get(),
                ",%d,%.10g,%.12g,%.12g,%.12g,%.12g,%.12g,%.10g,%.10g,%.10g,%d,%u",
                a.blocked,
                u.fault,
                u.tvi,
                u.add_d,
                u.add_q,
                u.gate,
                u.window,
                u.before,
                r.p.y.before,
                u.bp,
                a.reverse,
                link.clip);
            for (auto v : r.duty)
                std::fprintf(f.get(), ",%.17g", v);
            std::fputc('\n', f.get());
        }
        if (replay.empty())
        {
            const bool capture = t >= s.rawstart && t < s.rawend;
            z.edge_log = capture ? edge_file.get() : nullptr;
            z.advance_pwm(t, db, dp, eg, grid_x(b, scr), s.steps, s.dc, capture ? scope.get() : nullptr);
        }
        std::copy_n(r.duty.begin(), 3, db.begin());
        std::copy_n(r.duty.begin() + 3, 3, dp.begin());
    }
    link.finish();
    for (auto fp : {f.get(), timefile.get(), channels.get(), scope.get(), edge_file.get()})
        if (fp && (std::fflush(fp) || std::ferror(fp)))
            throw std::runtime_error("trace write failed");
}
} // namespace
int main(int argc, char** argv)
{
    return run_cli(argc, argv, simulate);
}
