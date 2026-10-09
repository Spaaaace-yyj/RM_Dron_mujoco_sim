#include "runtime.hpp"
#include "drone_controller.hpp"
#include <chrono>
#include <thread>
namespace drone {bool RuntimeTestPassed();}
// Test-only entry point, called on a thread with a current EGL/OpenGL context.
extern "C" int ros_test_run(const char* scene,double duration){
 char name[]="integration_runner";char* argv[]={name};drone::RuntimeStart(1,argv);
 char error[1024]{};mjModel* m=mj_loadXML(scene,nullptr,error,sizeof(error));if(!m){drone::RuntimeStop();return 1;}
 mjData* d=mj_makeData(m);drone::ModelLoaded(m,d);drone::RuntimeModelLoaded(m,d);mjcb_control=drone::Control;
 mjrContext context;mjr_defaultContext(&context);mjr_makeContext(m,&context,mjFONTSCALE_100);
 auto started=std::chrono::steady_clock::now();
 while(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()<duration && drone::RuntimeRunning()){
   mj_step(m,d);drone::AfterStep(m,d);drone::RenderSensors(m,d,&context);
   std::this_thread::sleep_until(started+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(d->time)));
 }
 drone::RuntimeStop();mjr_freeContext(&context);mjcb_control=nullptr;mj_deleteData(d);mj_deleteModel(m);return drone::RuntimeTestPassed()?0:3;
}
