#include "camera_renderer.hpp"
#include "sensor_rig.hpp"
#include <cmath>
#include <cstdio>
#include <stdexcept>

extern "C" int rig_render_probe(const char* path,double* result) {
  mjModel* m=nullptr;mjData* d=nullptr;drone::CameraRenderer renderer;
  try {
    char error[1024]{};m=mj_loadXML(path,nullptr,error,sizeof(error));if(!m)throw std::runtime_error(error);
    d=mj_makeData(m);auto c=drone::RigConfig::Default();drone::SensorRig rig;rig.Configure(m,d,c);
    drone::CameraFrame f[3];
    for(int i=0;i<3;++i)if(!renderer.Render(m,d,320,240,f[i],rig.CameraId(i)))throw std::runtime_error("render failed");
    double x[2]{},y[2]{};int count[2]{};
    for(int eye=0;eye<2;++eye)for(int row=0;row<240;++row)for(int col=0;col<320;++col) {
      size_t q=row*320+col;const auto* rgb=&f[eye].rgb[3*q];
      if(f[eye].gray[q]!=uint8_t((77*int(rgb[0])+150*int(rgb[1])+29*int(rgb[2]))>>8))throw std::runtime_error("gray conversion");
      if(rgb[0]>100&&rgb[0]>2*int(rgb[1])+20&&rgb[0]>2*int(rgb[2])+20){x[eye]+=col;y[eye]+=row;++count[eye];}
    }
    if(!count[0]||!count[1])throw std::runtime_error("stereo calibration marker missing");
    for(int i=0;i<2;++i){x[i]/=count[i];y[i]/=count[i];}
    double expected=f[0].fx*.06/1.9;
    if(std::abs((x[0]-x[1])-expected)>.8||std::abs(y[0]-y[1])>.5)throw std::runtime_error("stereo disparity/epipolar mismatch");
    if(std::abs(f[2].depth[120*320+160]-1.455)>.02)throw std::runtime_error("downward mono depth mismatch");
    if(f[0].time!=f[1].time||f[0].width!=f[1].width||f[0].fx!=f[1].fx)throw std::runtime_error("stereo capture mismatch");
    result[0]=x[0]-x[1];result[1]=expected;result[2]=f[2].depth[120*320+160];
    auto tof=rig.SampleTof(m,d);for(float r:tof.ranges)if(!std::isfinite(r)||r<1.4)throw std::runtime_error("ToF self-filter/rigid mount");
    for(int i=0;i<3;++i) {
      double actual[3];mju_copy3(actual,d->cam_xpos+3*rig.CameraId(i));
      auto extrinsic=rig.CameraExtrinsic(d,i);
      for(int j=0;j<3;++j)if(std::abs(actual[j]-extrinsic.position[j]-(j==2?1.5:0))>1e-9)throw std::runtime_error("nested mount extrinsic");
    }
    for(int i=0;i<2;++i){c.cameras[i].pose.quaternion_xyzw=c.tof_pose.quaternion_xyzw;c.cameras[i].pose.position={0,i==0?.03:-.03,-.045};}
    c.cameras[2].pose=drone::RigConfig::Default().cameras[0].pose;c.cameras[2].pose.position={.1,0,0};rig.Configure(m,d,c);
    for(int i=0;i<3;++i)if(!renderer.Render(m,d,320,240,f[i],rig.CameraId(i)))throw std::runtime_error("swapped layout render");
    if(std::abs(f[0].depth[120*320+160]-1.455)>.02)throw std::runtime_error("swapped stereo does not look down");
    renderer.Release();mj_deleteData(d);mj_deleteModel(m);return 0;
  }catch(const std::exception& e){std::fprintf(stderr,"EGL rig probe: %s\n",e.what());renderer.Release();if(d)mj_deleteData(d);if(m)mj_deleteModel(m);return 1;}
}
