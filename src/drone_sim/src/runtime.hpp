#pragma once
#include <mujoco/mujoco.h>
#include <mutex>
namespace drone {
void RuntimeStart(int argc,char** argv);
void RuntimeStop();
bool RuntimeRunning();
void RuntimeModelLoaded(mjModel*,mjData*);
void AfterStep(const mjModel*,mjData*);
// The host physics/render loop must share this mutex with the dedicated camera
// render thread. The viewer passes mj::Simulate::mtx; other loops pass their own.
void RuntimeSetSimulationMutex(std::recursive_mutex*);
// Legacy viewer hook. Camera rendering no longer runs on the viewer UI thread.
void RenderSensors(const mjModel*,mjData*,mjrContext* viewer);
}
