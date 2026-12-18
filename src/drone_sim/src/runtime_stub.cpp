#include "runtime.hpp"
namespace drone {
void RuntimeStart(int,char**){}
void RuntimeStop(){}
bool RuntimeRunning(){return true;}
void RuntimeModelLoaded(mjModel*,mjData*){}
void AfterStep(const mjModel*,mjData*){}
void RuntimeSetSimulationMutex(std::recursive_mutex*){}
void RenderSensors(const mjModel*,mjData*,mjrContext*){}
}
