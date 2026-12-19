// Open-loop replay of a frozen 20 kHz PWM tape, g1_main_xd or g4_05p15_coop.
#include "../../sil/circuit.hpp"
#include <chrono>
#include <fstream>
#include <string>
#include <iostream>
#include <vector>
namespace {
using namespace pvess;
constexpr int first=8800, last=9200; // [440,460) ms, 400 carriers
const double dc=800./(400.*std::sqrt(2./3));
using Widths=std::array<double,6>;
struct Sampled { double gate,bridge,current; };
struct Capture {
    std::vector<Sampled> samples;
    size_t next=0;
    double dt,previous=0;
    explicit Capture(unsigned ns):samples((last-first)*50000/ns),dt(ns*1.e-9){}
    static void observe(void* ptr,double t0,double t1,unsigned mask,const ABC&,const ABC& vp,const LCPlant& m) {
        auto& s=*static_cast<Capture*>(ptr);
        // Reconstruct only inside a constant-topology interval. No linear
        // interpolation across a switch edge for the digital or voltage trace.
        while (s.next<s.samples.size()) {
            const double t=first*Ts+(s.next+.5)*s.dt;
            if (t>=t1) break;
            const double f=(t-t0)/(t1-t0);
            if (f< -1.e-5 || f>1.00001) throw std::runtime_error("invalid output grid");
            s.samples[s.next++]={double((mask>>3)&1u),vp[0],s.previous+f*(m.ip[0]-s.previous)};
        }
        s.previous=m.ip[0];
    }
};

void run(const Circuit& start,const std::vector<Widths>& tape,DQ source,DQ fault,double xg,
         unsigned steps,unsigned refine,bool snap,unsigned ns,const std::string& name) {
    Circuit z=start;
    Capture cap(ns);
    cap.previous=z.lc.ip[0];
    z.edge_steps=refine;
    z.interval_context=&cap;
    z.on_interval=Capture::observe;
    const auto begin=std::chrono::steady_clock::now();
    size_t count=0;
    for(int i=first;i<last;++i) {
        Widths w=tape[i];
        if (snap) {
            // Negative control: snap the two symmetric edges to the closest
            // base mesh points. A tie rounds the rising edge up.
            for(double& u:w) {
                const double edge=std::round(.5*(1.-u)*steps+1.e-10);
                u=1.-2.*edge/steps;
            }
        }
        z.advance_pwm(i*Ts,{w[0],w[1],w[2]},{w[3],w[4],w[5]},i>=9000?fault:source,xg,steps,dc);
        count+=z.intervals;
    }
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    if (cap.next!=cap.samples.size() || (snap && count!=size_t(steps)*(last-first)))
        throw std::runtime_error("reference step count mismatch");
    static_assert(sizeof(Sampled)==3*sizeof(double));
    std::ofstream out(name+".f64",std::ios::binary);
    out.write(reinterpret_cast<const char*>(cap.samples.data()),cap.next*sizeof(Sampled));
    if(!out.flush()) throw std::runtime_error("write failed");
    std::cout<<name<<','<<steps<<','<<refine<<','<<snap<<','<<ns<<','<<count<<','<<ms<<std::endl;
}
}
int main(int argc,char** argv) {
    try {
        const std::string scenario=argc==3?argv[2]:"main";
        if((argc!=2 && argc!=3) || (scenario!="main" && scenario!="fault")) throw std::runtime_error("pass a binary 9200 x 6 active-duty tape [main|fault]");
        std::ifstream input(argv[1],std::ios::binary);
        std::vector<Widths> tape(last);
        if(!input.read(reinterpret_cast<char*>(tape.data()),last*sizeof(Widths)) || input.peek()!=EOF)
            throw std::runtime_error("invalid PWM tape");
        for(const auto& w:tape) for(double x:w)
            if(!(x>=0 && x<=1) || std::abs(x*2500-std::round(x*2500))>1.e-9)
                throw std::runtime_error("expected 2500-count PWM");
        Params b,p;
        b.x=.115; b.i0=.6; p.x=.05; p.i0=.85;
        Circuit initial(b,p,.06,.1);
        const double post=.5/1.85/std::sqrt(1.01),pre=.5/2.5/std::sqrt(1.01);
        const DQ eg{1-post*(.1*initial.grid.d-initial.grid.q),-post*(initial.grid.d+.1*initial.grid.q)};
        const double a=15*twopi/360;
        const DQ fault=scenario=="main" ? eg :
            DQ{.5*(eg.d*std::cos(a)-eg.q*std::sin(a)),.5*(eg.d*std::sin(a)+eg.q*std::cos(a))};
        Circuit full=initial;
        for (int i=0;i<first;i++) {
            const auto& w=tape[i];
            initial.advance_pwm(i*Ts,{w[0],w[1],w[2]},{w[3],w[4],w[5]},eg,i<8000?pre:post,50,dc);
        }
        std::cout<<"mode,base_steps,edge_steps,snap,sample_ns,intervals,compute_and_capture_ms\n";
        run(initial,tape,eg,fault,post,50000,1,true,1,"ref1ns");
        run(initial,tape,eg,fault,post,5000,1,true,10,"grid10ns");
        run(initial,tape,eg,fault,post,500,1,true,10,"grid100ns");
        run(initial,tape,eg,fault,post,500,1,false,10,"edge100ns");
        for (auto n:{8,50,100}) {
            run(initial,tape,eg,fault,post,n,1,true,10,"grid"+std::to_string(n));
            for (auto m:{1,2,4,8}) run(initial,tape,eg,fault,post,n,m,false,10,"edge"+std::to_string(n)+"x"+std::to_string(m));
        }
        // Independent check of the common warm-up. All 460 ms use 1 ns
        // integration. Retain only the last 20 ms on the common 10 ns grid.
        for (int i=0;i<first;i++) {
            const auto& w=tape[i];
            full.advance_pwm(i*Ts,{w[0],w[1],w[2]},{w[3],w[4],w[5]},eg,i<8000?pre:post,50000,dc);
            if(full.intervals!=50000) throw std::runtime_error("warm-up grid mismatch");
        }
        run(full,tape,eg,fault,post,50000,1,true,10,"full1ns");
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<"\n";return 1;
    }
}
