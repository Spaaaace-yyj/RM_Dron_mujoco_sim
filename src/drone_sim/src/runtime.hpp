#pragma once
#include <mujoco/mujoco.h>
namespace drone {
void RuntimeStart(int argc,char** argv);
void RuntimeStop();
bool RuntimeRunning();
void RuntimeModelLoaded(mjModel*,mjData*);
void AfterStep(const mjModel*,mjData*);
void RenderSensors(const mjModel*,mjData*,mjrContext* viewer);
}
