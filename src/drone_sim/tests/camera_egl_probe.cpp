#include "camera_renderer.hpp"
#include <cmath>
extern "C" int camera_probe(const char* path,double* result){
 char error[1024]{};mjModel* m=mj_loadXML(path,nullptr,error,sizeof(error));if(!m)return 1;
 mjData* d=mj_makeData(m);d->qpos[2]=1;mj_forward(m,d);
 drone::CameraRenderer renderer;drone::CameraFrame f;
 if(!renderer.Render(m,d,640,480,f)){mj_deleteData(d);mj_deleteModel(m);return 2;}
 result[0]=f.depth[(480/2)*640+640/2];result[1]=f.fx;result[2]=f.fy;
 int code=0;if(f.rgb.size()!=640*480*3||f.gray.size()!=640*480)code=3;
 for(size_t i=0;i<f.gray.size();i++)if(f.gray[i]!=uint8_t((77*int(f.rgb[3*i])+150*int(f.rgb[3*i+1])+29*int(f.rgb[3*i+2]))>>8)){code=4;break;}
 renderer.Release();mj_deleteData(d);mj_deleteModel(m);return code;
}
