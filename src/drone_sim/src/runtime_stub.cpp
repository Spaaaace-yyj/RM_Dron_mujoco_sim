#include "runtime.hpp"
namespace drone {
void RuntimeStart(int,char**){}
void RuntimeStop(){}
bool RuntimeRunning(){return true;}
void RuntimeModelLoaded(const mjModel*,mjData*){}
void AfterStep(const mjModel*,mjData*){}
void RenderSensors(const mjModel*,mjData*,mjrContext*){}
}
