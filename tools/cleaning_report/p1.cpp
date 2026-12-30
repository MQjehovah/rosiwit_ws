// P1 component probes. No task execution or hardware commands.
#include "../../src/rosiwit_navigation/test/test_cleaning_routes.cpp"
#include "rosiwit_navigation/nav_core/edge_transitions.hpp"
#include "rosiwit_navigation/nav_core/cleaning_motion.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
namespace fs=std::filesystem;

int main(int argc, char **argv) {
  if (argc!=2) return 2;
  fs::path dir(argv[1]);
  fs::create_directories(dir);
  auto open=[&](std::string name){
    std::ofstream f(dir/(name+".csv"));
    f.exceptions(std::ios::badbit|std::ios::failbit);
    f<<std::setprecision(12);
    return f;
  };
  auto turns=open("turns"),curve=open("turn_path"),edge=open("boundary"),motion=open("adaptive");
  turns<<"mode,limit,arcs,pivots,starts,new_m2,length_m\n";
  curve<<"mode,x,y,theta,leg\n";
  ProcessGeometry g;
  g.brush_x=.30;g.brush_width=.50;g.bar_x=-.30;g.bar_width=.81;
  g.arm=.25;g.swing_limit=.52;
  cleaning::WaterPickup pickup(g);
  for(int mode:{0,1,2,3}) {
    Room r(8,6);
    r.cfg.route_budget_ms=0;
    r.cfg.headland_width=1.;
    r.cfg.front=.55;r.cfg.rear=.30;r.cfg.half_width=.405;
    r.cfg.turn_radius=mode==0?0:.7;
    r.cfg.smooth_turns=mode>=2;
    if(mode==3) r.cfg.max_turn_curvature=pickup.curvatureLimit();
    if(!r.init()||!r.plan())return 3;
    int arcs=0;bool turning=false;
    double length=0;
    auto previous=r.start;
    for(size_t i=0;i<r.path.size();++i){
      const auto &p=r.path[i];
      bool arc=r.legs[i]==CleaningLeg::Turn;
      arcs+=int(arc&&!turning);
      turning=arc;
      length+=p.distanceTo(previous);
      previous=p;
      curve<<mode<<","<<p.x<<","<<p.y<<","<<p.theta<<","<<int(r.legs[i])<<"\n";
    }
    auto &m=r.report.cleaning;
    turns<<mode<<","<<r.cfg.max_turn_curvature<<","<<arcs<<","<<m.pivots<<","<<m.starts<<","<<m.new_area<<","<<length<<"\n";
  }
  edge<<"side,scene,tracking,reason,v,w\n";
  EdgeCleaningConfig c;
  c.body={{-.25,.33},{.64,.33},{.64,-.33},{-.25,-.33}};
  c.min_clearance=.04;c.tool_radius=.25;c.tool_x=.30;c.predictive=true;
  for(int s:{1,-1}) for(int mode=0;mode<6;++mode) {
    std::vector<std::pair<double,double>> pts;
    const auto put=[&](double x,double y){pts.emplace_back(x,s*y);};
    if(mode==0) for(int i=-10;i<=25;++i){if(i<3||i>16)put(.05*i,.50);}
    if(mode==1){
      for(int i=-10;i<=18;++i) put(.05*i,.5);
      for(int i=1;i<=9;++i) put(.90,.5-.05*i);
    }
    if(mode==2||mode==3){
      for(int i=-10;i<=2;++i) put(.05*i,.5);
      if(mode==2)for(int i=1;i<=9;++i) put(.10,.5+.05*i);
    }
    if(mode>=4){
      for(int i=-10;i<=30;++i)put(.05*i,.55);
      for(int i=0;i<6;++i)put(.81,.1+.02*i);
      if(mode==5)put(.4,.2);
    }
    EdgeCleaningState state;
    const auto q=followBoundary({},s,pts,1.,c,state);
    edge<<s<<","<<mode<<","<<q.tracking<<","<<q.reason<<","<<q.command.linear_x<<","<<q.command.angular_z<<"\n";
  }
  motion<<"time,difference,speed,turn,accel,confidence,limited\n";
  CleaningMotion m;
  for(int i=0;i<=140;++i){
    const double t=i*.1;
    const bool high=i>=20&&i<32, stale=i>=32&&i<48;
    if (!stale)m.observe(t,high?.9:.1,.1,0,.25,0);
    AdaptiveLimits lim;
    lim.include(m,t);
    motion<<t<<","<<(stale?-1.:high?.8:0.)<<","<<lim.speed<<","<<lim.turn<<","<<lim.acceleration<<","<<lim.confidence<<","<<m.limited()<<"\n";
  }
}
