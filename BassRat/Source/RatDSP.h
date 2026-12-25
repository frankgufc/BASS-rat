#pragma once
#include <algorithm>
#include <cmath>

struct OpAmp { const char* name; double gbw, sr, lossHi, lossLo; };
inline const OpAmp kOps[] = { {"MC1458 (stock)",1e6,0.5,1.5,1.5}, {"LM308 (RAT)",1e6,0.3,1.0,1.0},
  {"OP07",0.6e6,0.3,1.5,1.5}, {"LM358",1e6,0.5,1.5,0.1}, {"JRC4558",3e6,1.7,1.2,1.2},
  {"TL072",3e6,13,1.5,1.5}, {"NE5532",10e6,9,1.2,1.2} };
struct Diode { const char* name; double is, n; };
inline const Diode kDiodes[] = { {"1N4148 (stock)",2.52e-9,1.75}, {"1N4007",7e-9,1.8}, {"1N34A germanium",2e-7,1.3},
  {"BAT41 schottky",1e-7,1.1}, {"2N7000 MOSFET",1e-12,2.0}, {"Red LED",1e-18,2.0}, {"No diodes",0,1.75} };
struct Fet { const char* name; double idss, vp; };
inline const Fet kFets[] = { {"2SK117 (stock)",6e-3,0.9}, {"J201",0.6e-3,0.8}, {"2N5457",3e-3,1.8},
  {"2SK30A",2.6e-3,2.0}, {"BF245A",4e-3,2.0} };
inline const double kR16[] = {47,100,220,560,1000};                  // stock index 2
inline const double kC13[] = {47e-6,10e-6,4.7e-6,2.2e-6,1e-6};       // stock 0
inline const double kC15[] = {10e-9,3.3e-9,22e-9,47e-9};             // stock 0
inline const double kVolts[] = {9,12,18};

struct Settings { float dist=.5f, filter=.3f, level=.7f, blend=.6f, master=.5f; bool rat=true;
                  int op=0, diode=0, fet=0, r16=2, c13=0, c15=0, volt=0; };

struct HP { double a=0, x=0, y=0;
  void set(double fc,double T){ a = 1.0/(1.0+6.283185307*fc*T); }
  double run(double in){ y = a*(y+in-x); x=in; return y; } };

class Rat {
public:
  void prepare(double sr){ T=1.0/sr; in1.set(7.2,T); in2.set(7.2,T); fetHp.set(7.2,T); retHp.set(7.2,T); outHp.set(1.5,T);
                           vo=vf=vc13=vd=vc15=lp=0; }
  static double taper(double x){ return (std::pow(10.0,2.0*x)-1.0)/99.0; }
  double run(double vin, const Settings& s){
    const double node = in1.run(vin);
    double send = node;
    const double drive = in2.run(s.rat ? node : 0.0);
    const double wetOut = distortion(drive, s);
    if (s.rat) send = wetOut;
    const double ret = retHp.run(send);
    // blend pot R27 and summing amp OP1.2
    auto branch=[](double v,double rp){ const double par = rp*47e3/(rp+47e3+1e-9); return v*par/(22e3+par)/47e3; };
    const double i = branch(node,(1.0-s.blend)*50e3) + branch(ret,s.blend*50e3);
    const double rf = 250e3*taper(s.master);
    const double half = kVolts[s.volt]*0.5 - 1.7;
    const double sum = std::clamp(i*rf, -half, half);
    lp += (sum-lp) * T/(T + rf*30e-12 + 1e-12);
    return outHp.run(lp);   // the stage inverts; polarity kept positive for DAW mixing
  }
private:
  double distortion(double in, const Settings& s){
    const OpAmp& op = kOps[s.op];
    // OP2.2: non-inverting stage with finite GBW, slew rate and rails (backward Euler)
    const double rf = std::max(100e3*taper(s.dist), 1.0), rs = kR16[s.r16] + T/kC13[s.c13], cf = 100e-12/T;
    const double g = 1.0/(1.0/rs + 1.0/rf + cf), p = g/rs, q = g*(cf*vf - vc13/rs);
    const double k = 6.283185307*op.gbw*T;
    double v = (vo + k*(in+q)) / (1.0 + k*(1.0-p));
    const double step = op.sr*1e6*T, mid = kVolts[s.volt]*0.5 - 0.25;
    v = vo + std::clamp(v-vo, -step, step);
    vo = std::clamp(v, -(mid-op.lossLo), mid-op.lossHi);
    vf = p*vo + q;
    vc13 += T/kC13[s.c13] * (vo-vf-vc13)/rs;
    // R17 + diodes + Tone pot R18 + C15 (Newton)
    const Diode& d = kDiodes[s.diode];
    const double rt = std::max(100e3*taper(s.filter), 10.0), req = rt + T/kC15[s.c15], nvt = d.n*0.02585;
    for (int it=0; it<30; ++it){
      const double e = std::exp(std::clamp(vd/nvt,-60.0,60.0)), ei = 1.0/e;
      const double f = (vd-vo)/1e3 + d.is*(e-ei) + (vd-vc15)/req;
      const double df = 1e-3 + d.is*(e+ei)/nvt + 1.0/req;
      const double dv = std::clamp(f/df, -2*nvt, 2*nvt);
      vd -= dv; if (std::abs(dv) < 1e-6) break;
    }
    vc15 += T/kC15[s.c15] * (vd-vc15)/req;
    // T1 source follower, self-biased: solve Vs = Rl*Idss*((vg-Vs+Vp)/Vp)^2
    const Fet& j = kFets[s.fet];
    auto source=[&](double vg){ const double u=vg+j.vp; if(u<=0) return 0.0;
      const double a = 10e3*j.idss/(j.vp*j.vp); return u - (std::sqrt(1.0+4*a*u)-1.0)/(2*a); };
    const double follow = fetHp.run(source(vc15) - source(0.0));
    // Level pot R21 loaded by R22 47k
    const double a = taper(s.level), bot = a*100e3, par = bot*47e3/(bot+47e3);
    return follow * par/((1.0-a)*100e3 + par + 1e-9);
  }
  double T=0, vo=0, vf=0, vc13=0, vd=0, vc15=0, lp=0;
  HP in1,in2,fetHp,retHp,outHp;
};
