#include "runtime.hpp"
#include "drone_controller.hpp"
#include "sensor_faults.hpp"
#include <chrono>
#include <thread>
#include <vector>
#include <string>
namespace drone {bool RuntimeTestPassed();}
// Test-only entry point. The dedicated camera thread creates its own EGL context.
namespace {int Run(const char* scene,double duration,const char* parameters){
 std::vector<std::string> arguments={"integration_runner"};
 if(parameters&&parameters[0])arguments.insert(arguments.end(),{"--ros-args","--params-file",parameters});
 std::vector<char*> argv;for(auto& a:arguments)argv.push_back(a.data());
 drone::RuntimeStart(int(argv.size()),argv.data());
 std::recursive_mutex sim_mutex;
 drone::RuntimeSetSimulationMutex(&sim_mutex);
 char error[1024]{};mjModel* m=mj_loadXML(scene,nullptr,error,sizeof(error));if(!m){drone::RuntimeStop();return 1;}
 mjData* d=mj_makeData(m);
 {
   std::lock_guard<std::recursive_mutex> lock(sim_mutex);
   drone::ModelLoaded(m,d);drone::RuntimeModelLoaded(m,d);
 }
 mjcb_control=drone::Control;
 mjrContext context;mjr_defaultContext(&context);mjr_makeContext(m,&context,mjFONTSCALE_100);
 auto started=std::chrono::steady_clock::now();
 while(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()<duration && drone::RuntimeRunning()){
   {
     std::lock_guard<std::recursive_mutex> lock(sim_mutex);
     mj_step(m,d);drone::AfterStep(m,d);
   }
   std::this_thread::sleep_until(started+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(d->time)));
 }
 drone::RuntimeStop();mjr_freeContext(&context);mjcb_control=nullptr;mj_deleteData(d);mj_deleteModel(m);return drone::RuntimeTestPassed()?0:3;
}}
extern "C" int ros_test_run(const char* scene,double duration){return Run(scene,duration,nullptr);}
extern "C" int ros_test_run_with_params(const char* scene,double duration,const char* parameters){return Run(scene,duration,parameters);}
// Test-only hooks for exercising sensor failure injection through real ROS messages.
extern "C" void ros_test_camera_mode(int index,int mode){drone::SetCameraBlankMode(index,static_cast<drone::CameraBlankMode>(mode));}
extern "C" void ros_test_tof_fault(int failed){drone::SetTofFault(failed!=0);}
