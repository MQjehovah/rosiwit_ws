// Offline diagnostic only. Exercise the same Room fixture and production library as GTest.
#include "../../src/rosiwit_navigation/test/test_cleaning_routes.cpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace fs=std::filesystem;
void check(bool ok, const std::string &msg) { if (!ok) throw std::runtime_error(msg); }

void dump(const fs::path &dir, std::ofstream &summary, std::string scene, int budget, bool compact=false) {
  const bool rows=scene=="rows", strip=scene=="strip";
  const bool bar=rows || scene=="fixed" || scene=="hinged";
  const int w=rows?5:strip?6:8, h=rows?2:strip?3:bar?6:4;
  Room r(w,h);
  if(rows)r.start.x=1.8;
  const std::string id=scene+(budget?"_best":"_base");
  r.cfg.route_budget_ms=budget;
  const bool body=scene=="body" || scene=="margin";
  if(scene=="island" || body){
    for(int y=49;y<69;++y) for(int x=88;x<109;++x) r.map[y*r.info.width+x]=100;
    if(body) r.cfg.robot_inset=scene=="body"?.405:1.05;
  }
  if(body || (bar && !rows)){
    r.cfg.front=.55; r.cfg.rear=.30; r.cfg.half_width=.405;
  }
  ProcessGeometry g;
  g.brush_width=.5; g.bar_width=.81; g.brush_x=.3; g.bar_x=-.3;
  if(scene=="hinged" || rows) { g.arm=.25;g.swing_limit=.52; }
  if(compact) {
    check(rows,"700 mm fixture only applies to the rows replay");
    g.brush_x=.20; g.bar_x=-.26; g.bar_width=.70;
  }
  cleaning::WaterPickup pickup(g);
  WorkPreview preview;
  if(bar){
    r.cfg.tool_offset_x=g.brush_x;r.cfg.recovery_x=g.bar_x;r.cfg.recovery_width=g.bar_width;
    r.cfg.recovery_arm=g.arm;
    if(!rows)r.cfg.headland_width=1;
    preview=pickup.workPreview();
  }
  check(r.init(),id);
  if(strip){
    check(r.plan(),"initial pass");
    for(size_t i=0;i<r.path.size();++i){
      if(r.legs[i]!=CleaningLeg::Sweep){r.grid.breakSweep();continue;}
      auto p=r.path[i]; if(p.y<1.3)p.y+=.15;
      r.grid.updateCovered(p);
    }
  }
  const auto before=r.grid.encode();
  if(!r.plan(preview)){
    check(body && r.path.empty(),id);
    summary<<id<<","<<w<<","<<h<<","<<r.cfg.robot_inset<<","<<r.grid.stats().uncovered*.0025
           <<",-1,0,,,,,,,,"<<r.report.planning_ms<<","<<r.report.budget_reached<<std::endl;
    return;
  }
  check(before==r.grid.encode(),id);
  auto file=[&](std::string name){
    std::ofstream f(dir/(id+"_"+name+".csv"));
    f.exceptions(std::ios::badbit|std::ios::failbit);
    f<<std::setprecision(17);
    return f;
  };
  auto grid=file("grid"),csv=file("path"),brush=file("brush");
  for(size_t i=0;i<before.size();++i) grid<<int(before[i])<<((i+1)%r.info.width?",":"\n");
  Path path;
  path.points.emplace_back(r.start);
  std::vector<bool> work{false};
  for(size_t i=0;i<r.path.size();++i){
    auto p=r.path[i],a=path.points.back().pose;
    check(r.grid.sweptClear(a,p),"collision");
    path.points.emplace_back(p);
    bool move=a.distanceTo(p)>=.001;
    path.points.back().velocity_x=move?1.:0.;
    work.push_back(move&&(r.legs[i]==CleaningLeg::Sweep||r.legs[i]==CleaningLeg::Edge));
  }
  if(bar)check(pickup.plan(path,work,.15)&&preview(path,work,.15),"work mask");
  csv<<"x,y,yaw,leg,work,pass,pivot\n"<<r.start.x<<","<<r.start.y<<",0,-1,0,0,0\n";
  brush<<"x,y,pass\n";
  std::ofstream trace;
  if(rows){
    trace=file("trace");trace<<"t,x,y,yaw,work,pivot,joint,pending\n";
    check(pickup.observe({r.start,0,0,false,true}),"init");
  }
  double t=0,d=0;
  int pass=0;bool last=false;
  for(size_t i=1;i<path.size();++i){
    const auto &a=path.points[i-1].pose,&b=path.points[i].pose;
    const double ds=a.distanceTo(b), da=std::remainder(b.theta-a.theta,2*M_PI);
    d+=ds;
    const bool active=ds>=.001 && work[bar?i-1:i];
    if(active&&!last)++pass;
    last=active;
    csv<<b.x<<","<<b.y<<","<<b.theta<<","<<int(r.legs[i-1])<<","<<active<<","<<pass<<","<<(ds<.001&&std::abs(da)>.05)<<"\n";
    const double offset=r.cfg.tool_offset_x;
    if(active){
      const int n=std::max(1,int(std::ceil((ds+std::abs(offset*da))/r.info.resolution)));
      for(int j=0;j<=n;++j){
        const double u=double(j)/n,h=a.theta+u*da;
        brush<<a.x+u*(b.x-a.x)+offset*std::cos(h)<<","<<a.y+u*(b.y-a.y)+offset*std::sin(h)<<","<<pass<<"\n";
      }
    }
    if(rows){
      check(ds>=.001 || pickup.pending()==0,"wet pivot");
      const int n=1+int(std::ceil(std::abs(da)/.04+ds/.02));
      for(int j=1;j<=n;++j){
        double u=double(j)/n;
        Pose2D p(a.x+u*(b.x-a.x),a.y+u*(b.y-a.y),a.theta+u*da);
        t+=.05;
        check(pickup.observe({p,t,0,active,true}),"observe");
        trace<<t<<","<<p.x<<","<<p.y<<","<<p.theta<<","<<active<<","<<(ds<.001)<<","<<pickup.jointAngle()<<","<<pickup.pending()<<"\n";
      }
    }
  }
  check(!rows || !pickup.pending(),"unfinished");
  const auto &s=r.report;const auto &m=s.cleaning;
  summary<<id<<","<<w<<","<<h<<","<<r.cfg.robot_inset<<","<<r.grid.stats().uncovered*.0025<<","
    <<s.variant<<","<<s.candidates<<","<<m.new_area<<","<<m.overlap_area<<","<<m.transit_m<<","
    <<m.pivots<<","<<m.starts<<","<<m.seconds<<","<<d<<","<<s.planning_ms<<","<<s.budget_reached<<std::endl;
}

int main(int argc,char**argv) {
  const bool compact=argc==3 && std::string(argv[2])=="--rows-700";
  if(argc!=2 && !compact)return 2;
  fs::create_directories(argv[1]);
  std::ofstream f(fs::path(argv[1])/"metrics.csv");
  f.exceptions(std::ios::badbit|std::ios::failbit);
  f<<"scene,width,height,inset,uncovered_m2,variant,candidates,new_m2,overlap_m2,transit_m,pivots,starts,seconds,length_m,planning_ms,budget_reached\n"<<std::setprecision(10);
  if(compact) {
    dump(argv[1],f,"rows",2000,true);
    return 0;
  }
  for(auto scene:{"room","island","body","margin","strip","fixed","hinged","rows"})
    for(int ms:{0,2000})dump(argv[1],f,scene,ms);
}
