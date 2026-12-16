#include "sensor_rig.hpp"
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace {
void Require(bool ok,const std::string& what) {if(!ok)throw std::runtime_error(what);}
void PoseEqual(const drone::SensorPose& a,const drone::SensorPose& b) {
  double dot=0,aa=0,bb=0;
  for(int j=0;j<3;++j)Require(std::abs(a.position[j]-b.position[j])<1e-9,"extrinsic position");
  for(int j=0;j<4;++j){dot+=a.quaternion_xyzw[j]*b.quaternion_xyzw[j];aa+=a.quaternion_xyzw[j]*a.quaternion_xyzw[j];bb+=b.quaternion_xyzw[j]*b.quaternion_xyzw[j];}
  Require(std::abs(std::abs(dot/std::sqrt(aa*bb))-1)<1e-9,"extrinsic rotation");
}
}
int main(int argc,char** argv) {
  try {
    drone::SampleClock clock;int count=0;
    for(int i=0;i<=500;++i){double t=.002*i;count+=clock.Due(t,30);Require(!clock.Due(t,30),"duplicate paused sample");}
    Require(count==31,"30 Hz deadline scheduling");Require(clock.Due(0,30),"clock rollback");
    Require(clock.Due(1000000,30),"large time jump");
    for(int a=1;a<argc;++a) {
      char err[1024]{};mjModel* m=mj_loadXML(argv[a],nullptr,err,sizeof(err));Require(m!=nullptr,err);
      mjData* d=mj_makeData(m);auto c=drone::RigConfig::Default();drone::SensorRig rig;
      Require(m->ncam==3,"exactly three physical cameras");rig.Configure(m,d,c);
      for(int i=0;i<3;++i)PoseEqual(rig.CameraExtrinsic(d,i),c.cameras[i].pose);
      Require(std::abs(rig.StereoBaseline()-.06)<1e-12,"stereo baseline");
      PoseEqual(rig.SiteExtrinsic(m,d,mj_name2id(m,mjOBJ_SITE,"tof")),c.tof_pose);
      d->qpos[0]=0;d->qpos[1]=0;d->qpos[2]=1.5;
      d->qpos[3]=1;d->qpos[4]=d->qpos[5]=d->qpos[6]=0;mj_forward(m,d);
      auto f=rig.SampleTof(m,d);Require(f.rows==8&&f.cols==8&&f.ranges.size()==64,"ToF grid");
      for(size_t i=0;i<64;++i) {
        Require(f.valid[i]==255&&std::isfinite(f.ranges[i]),"valid floor range");
        Require(std::abs(f.points[i][2]-1.455)<2e-5,"range is slant length, floor optical-Z is height");
        double norm=std::sqrt(f.points[i][0]*f.points[i][0]+f.points[i][1]*f.points[i][1]+f.points[i][2]*f.points[i][2]);
        Require(std::abs(norm-f.ranges[i])<1e-5,"point/range consistency");
      }
      d->qpos[2]=.055;mj_forward(m,d);f=rig.SampleTof(m,d);
      for(size_t i=0;i<64;++i)Require(!f.valid[i]&&std::isnan(f.ranges[i]),"below-minimum first return must be invalid");
      d->qpos[2]=10;mj_forward(m,d);f=rig.SampleTof(m,d);
      for(size_t i=0;i<64;++i)Require(!f.valid[i]&&std::isnan(f.points[i][0]),"overrange must be invalid");
      d->qpos[2]=1.5;d->qpos[3]=std::cos(.16);d->qpos[4]=std::sin(.16);mj_forward(m,d);
      for(int i=0;i<3;++i)PoseEqual(rig.CameraExtrinsic(d,i),c.cameras[i].pose);
      auto down=c;for(int i=0;i<2;++i){down.cameras[i].pose.quaternion_xyzw=c.tof_pose.quaternion_xyzw;down.cameras[i].pose.position={0,i==0?.03:-.03,-.045};}
      down.cameras[2].pose=c.cameras[0].pose;down.cameras[2].pose.position={.1,0,0};rig.Configure(m,d,down);
      for(int i=0;i<3;++i)PoseEqual(rig.CameraExtrinsic(d,i),down.cameras[i].pose);
      auto bad=down;bad.cameras[0].pose.quaternion_xyzw={0,0,0,0};
      bool rejected=false;try{rig.Configure(m,d,bad);}catch(const std::invalid_argument&){rejected=true;}
      Require(rejected,"invalid quaternion rejection");
      bad=down;std::swap(bad.cameras[0].pose.position,bad.cameras[1].pose.position);rejected=false;
      try{rig.Configure(m,d,bad);}catch(const std::invalid_argument&){rejected=true;}
      Require(rejected,"reversed stereo rejection");
      mj_deleteData(d);mj_deleteModel(m);std::printf("PASS geometry, layout swap, ToF, timing: %s\n",argv[a]);
    }
    return 0;
  }catch(const std::exception& e){std::fprintf(stderr,"FAIL: %s\n",e.what());return 1;}
}
