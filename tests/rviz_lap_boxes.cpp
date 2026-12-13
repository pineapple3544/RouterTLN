#include "../scripts/course_rviz/plugin/lap_boxes.hpp"
#include <cassert>
#include <fstream>
#include <iostream>
#include <sstream>

struct Point {double x=0,y=0;};
struct Marker {
  struct { Point position; struct { double z=0,w=1; } orientation; } pose;
  Point scale;
  std::vector<Point> points;
};
using Cache=berlin::LapBoxes<Marker>;

// cube 함수는 KN_Yeon 담당
Marker cube(double x,double y,double size) {
  Marker m;
  m.pose.position={x,y};
  m.scale.x=size;
  return m;
}

// main 함수는 KN_Yeon 담당
int main(int argc,char** argv) {
  assert(argc>=2);
  Cache c;
  if(argc==3) {
    c.load(argv[1]);
    std::ifstream data(argv[2]);
    char kind;
    double x,y,side;
    int crossings=0;
    while(data>>kind>>x>>y) {
      if(kind=='p') {
        const auto n=c.entries().size();
        if(c.beginFrame(x,y)) {
          assert(c.entries().empty());
          ++crossings;
          std::cout<<"reset "<<crossings<<" from "<<n<<" boxes\n";
        } else assert(n==c.entries().size());
      } else {
        data>>side;
        c.observe(cube(x,y,side),Marker{});
      }
    }
    std::cout<<"remaining "<<c.entries().size()<<"\n";
    assert(crossings>=9);
    return 0;
  }
  // Small synthetic loop with a directed finish segment at x=0.
  std::ofstream(argv[1])<<"0 1 1\n0 0 0\n1 0 1\n1 1 2\n0 1 3\n-1 1 4\n-1 0 5\n0 0 6\n";
  c.load(argv[1]);
  const auto a=cube(4,2,.4),b=cube(4.54,2,.4);
  c.beginFrame(-.1,0);
  c.observe(a,{});
  assert(!c.beginFrame(.05,0));
  c.observe(cube(4.02,2,.39),{});
  assert(c.entries().size()==1 && c.entries()[0].pose.position.x==4.02);
  c.observe(b,{});
  assert(c.entries().size()==2);
  for(int frame=0;frame<500;++frame) {
    assert(!c.beginFrame(.1,0));
    assert(c.entries().size()==2);
  }
  for(auto point:std::vector<Point>{{1,0},{1,1},{0,1},{-1,1},{-1,0},{-.1,0}})
    assert(!c.beginFrame(point.x,point.y));
  assert(c.beginFrame(.05,0) && c.entries().empty());
  Marker scan;
  scan.points={{3.8,2},{3.8,2.05}};
  c.observe(a,scan);
  assert(c.entries().empty());
  c.observe(cube(8,3,.2),{});
  assert(c.entries().size()==1);
  c.beginFrame(1,0);
  c.observe(a,{});
  assert(c.entries().size()==1);
  c.observe(a,scan);
  assert(c.entries().size()==2);
  assert(c.beginFrame(5,0) && c.entries().empty());
  c.observe(b,{});
  c.reset();
  assert(c.entries().empty());
}
