#include "pipe.hpp"
#include "../project/cctl/scenario.hpp"
void simulate(Options o, fs::path dir, bool batch)
{
    auto [b, p, lc, pre, post, event, end, ipc, pwm, clamp, dead, bits, bc, rc, diag, noise, rng, gaussian, dc, steps, skip, x0, drop, sag, jump, fault, clear, tones, axis, mag, logstart, filename, raw, rawstart, rawend, compact, method]=parse_scenario(o,batch,false);
    auto& x=b.p; auto& y=p.p;
    if (!o.values.empty())
        throw std::invalid_argument("unknown option " + o.values.begin()->first);
    Node<PV> pn;
    Node<ESS> bn;
#ifdef _WIN32
    Pipe batteryPipe, pc;
    if (ipc)
    {
        batteryPipe.init(dir / "pvess_ess_ctrl.exe", b);
        pc.init(dir / "pvess_pv_ctrl.exe", p);
    }
#else
    if (ipc)
        throw std::invalid_argument("this pipe transport requires Windows");
#endif
    if (!bn.init(b) || !pn.init(p)) throw std::invalid_argument("controller init failed");
    Circuit z(x, y, bc, rc, b.ratio);
    z.dead=dead;
    double dcpu=1.;
    z.rx=1./b.xr;
    const DQ source = lc ? DQ{1 - x0 * (z.rx * z.grid.d - z.grid.q), -x0 * (z.grid.d + z.rx * z.grid.q)}
                         : DQ{1 - drop * z.rx, -drop};
    const DQ faultSource{sag * (source.d * std::cos(jump) - source.q * std::sin(jump)),
                         sag * (source.d * std::sin(jump) + source.q * std::cos(jump))};
    DQ ub{1 + x.r * x.i0, x.x * x.i0}, up{1 + y.r * y.i0, y.x * y.i0};
    auto f = output(filename);
    std::fputs("t,scr,estimate,excitation,fire,a,vd,vq,bd,bq,pd,pq,eg_d,eg_q,peak_b,peak_p,bmd,bmq,pmd,pmq", f.get());
    if (!compact)
        for (auto role : {"b", "p"})
            for (auto signal :
                {"ud", "uq", "angle", "pll", "speed", "emf", "hd", "hq", "rd", "rq", "zd", "zq", "P", "Q", "limit"})
                std::fprintf(f.get(), ",%s_%s", role, signal);
    if (lc || x.damp)
        std::fputs(",gd,gq,gmd,gmq,vcd,vcq,add_d,add_q,gate,window", f.get());
    if (!method.empty())
        std::fputs(",a_sync,raw_d,raw_q,corr_d,corr_q", f.get());
    if (diag) std::fputs(",block,frozen,tvi,b_pre,p_pre,bp,rev,vdc_p,dc_power",f.get());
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
        ps.u = {z.v.d, z.v.q, z.p.d/b.ratio, z.p.q/b.ratio, 0};
        ps.u.dc=dcpu;
        if (noise > 0.)
        {
            vs.u.vd += noise * gaussian(rng);
            vs.u.vq += noise * gaussian(rng);
        }
        if (bits)
        {
            const double lsb=4./(1<<bits);
            for (auto* u:{&vs.u,&ps.u})
                for (auto* v:{&u->id,&u->iq,&u->vd,&u->vq})
                    *v=lsb*std::round(std::clamp(*v,-2.,2.-lsb)/lsb);
        }
        vs.u.vcd=z.cap.d;
        vs.u.vcq=z.cap.q;
        vs.gd = z.grid.d;
        vs.gq = z.grid.q;
        vs.md = z.meanGrid.d;
        vs.mq = z.meanGrid.q;
        Reply rb, rp;
#ifdef _WIN32
        if (ipc)
        {
            batteryPipe.send(vs);
            pc.send(ps);
            rb = batteryPipe.read();
            rp = pc.read();
        }
        else
#endif
        {
            rb = bn.step(vs);
            rp = pn.step(ps);
        }
        const double grid = k < trip || (b.repeat && k>=trip+b.repeat && k<trip+2*b.repeat) ? pre : post;
        DQ eg = (t >= fault && t < clear) ? faultSource : source;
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
                z.peakP/b.ratio);
            std::fprintf(f.get(), ",%.12g,%.12g,%.12g,%.12g", z.meanB.d, z.meanB.q, z.meanP.d, z.meanP.q);
            if (!compact)
            {
                log_controller(f.get(), rb.y);
                log_controller(f.get(), rp.y);
            }
            if (lc || x.damp)
                std::fprintf(f.get(), ",%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g",
                             z.grid.d, z.grid.q, z.meanGrid.d, z.meanGrid.q, z.cap.d, z.cap.q,
                             rb.y.add_d, rb.y.add_q, rb.y.gate, rb.y.window);
            if (!method.empty())
                std::fprintf(f.get(), ",%.12g,%.12g,%.12g,%.12g,%.12g",
                             rb.y.sync, rb.y.raw_d, rb.y.raw_q, rb.y.corr_d, rb.y.corr_q);
            if (diag) std::fprintf(f.get(),",%d,%.10g,%.10g,%.10g,%.10g,%.10g,%d,%.12g,%.12g",rb.blocked,rb.y.fault,rb.y.tvi,
                rb.y.before,rp.y.before,rb.y.bp,rb.reverse,dcpu,z.powerP);
            std::fputs("\n", f.get());
        }
        z.advance(t, ub, up, eg, grid_x(b,clamp,grid), steps, pwm, dc, (t >= rawstart && t < rawend) ? g.get() : nullptr);
        if (y.dc_h>0.)
        {
            const double e=dcpu*dcpu+(y.i0+y.r*y.i0*y.i0-z.powerP)*Ts/y.dc_h;
            if (!(e>0.)) throw std::runtime_error("PV dc link collapsed");
            dcpu=z.dc_pu=std::sqrt(e);
        }
        ub = {rb.y.ud, rb.y.uq};
        up = {rp.y.ud, rp.y.uq};
    }
    if (std::fflush(f.get()) || std::ferror(f.get()) || (g && (std::fflush(g.get()) || std::ferror(g.get()))))
        throw std::runtime_error("trace write failed");
#ifdef _WIN32
    if (ipc)
    {
        batteryPipe.finish();
        pc.finish();
    }
#endif
}

int main(int argc,char** argv) { return run_cli(argc,argv,simulate); }
