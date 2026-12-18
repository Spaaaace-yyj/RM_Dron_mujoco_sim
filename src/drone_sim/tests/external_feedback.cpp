#include "drone_controller.hpp"
#include <matrix/matrix/math.hpp>
#include <cstdio>
#include <cmath>
#include <cstdlib>

int main(int argc, char **argv)
{
    if (argc != 2)return 2;
    char error[1024]{};
    auto *m = mj_loadXML(argv[1], nullptr, error, sizeof(error));
    if (!m){std::fprintf(stderr, "%s\n", error);return 2;}
    auto *d = mj_makeData(m);
    mjcb_control = drone::Control;
    drone::ConfigureExternalFeedback(true, .3);
    drone::ModelLoaded(m, d);
    double wall = 10.;
    drone::SetClockForTests(wall);
    drone::Setpoint sp;
    sp.position = {0.f, 0.f, -1.f};
    sp.yaw = 1.5707963f;
    drone::Heartbeat(true, false, false, wall);
    drone::ReceiveSetpoint(sp, wall);
    if (drone::RequestMode(drone::Mode::Offboard))return 3;
    const int body = mj_name2id(m, mjOBJ_BODY, "drone");
    auto step = [&](double seconds, bool external, float measured_east_bias)
    {
        const int count = int(seconds / m->opt.timestep);
        for (int i=0; i<count; ++i)
        {
            wall += m->opt.timestep;
            drone::SetClockForTests(wall);
            drone::Heartbeat(true, false, false, wall);
            drone::ReceiveSetpoint(sp, wall);
            // 50 Hz external odometry versus 500 Hz physics control.
            if (external && i % 10 == 0)
            {
                mj_forward(m, d);
                mjtNum velocity[6];
                mj_objectVelocity(m, d, mjOBJ_BODY, body, velocity, 0);
                drone::ExternalOdometry od;
                // Deliberate measurement bias: control must react to external state,
                // not quietly use the physics truth position.
                od.position = {float(d->xpos[3*body+1]), float(d->xpos[3*body])+measured_east_bias,
                               float(-d->xpos[3*body+2])};
                od.velocity = {float(velocity[4]), float(velocity[3]), float(-velocity[5])};
                od.q = {.70710678f, 0.f, 0.f, .70710678f};
                od.timestamp_sample = uint64_t((d->time + m->opt.timestep)*1e6);
                od.reset_counter = 1;
                if (!drone::ReceiveExternalOdometry(od, wall))std::exit(4);
            }
            mj_step(m, d);
            for(int k=0;k<m->nq;++k)if(!std::isfinite(d->qpos[k]))std::exit(5);
        }
        mj_forward(m, d);
    };
    // HOLD truth feedback only bootstraps initialization, before external Offboard.
    drone::SetArmed(true);
    step(6., true, 0.f);
    if (!drone::RequestMode(drone::Mode::Offboard))return 6;
    step(8., true, .4f);
    std::printf("external +0.4 m east measurement bias: truth=(%.4f %.4f %.4f)\n",
                d->qpos[0], d->qpos[1], d->qpos[2]);
    if (std::abs(d->qpos[0]+.4) > .08 || std::abs(d->qpos[1]) > .08 || std::abs(d->qpos[2]-1.) > .1)return 7;
    if (!drone::RequestMode(drone::Mode::Hold))return 16;
    step(1., true, .4f);
    if (std::abs(d->qpos[0]+.4) > .08)return 17;
    // External source loss must not silently switch to truth positioning.
    step(.4, false, 0.f);
    if (drone::GetStatus().mode != drone::Mode::Land)return 8;
    if (drone::RequestMode(drone::Mode::Offboard))return 9;
    step(4., false, 0.f);
    if (drone::GetStatus().armed)return 10;
    for(int i=0;i<4;++i)if(d->ctrl[i] != 0)return 11;
    std::puts("external loss: LAND -> ground contact -> disarmed; no truth position fallback");
    // A disarmed operator reset can establish a new external frame/counter.
    auto ground_reset = drone::GetExternalFeedback().sample;
    ground_reset.timestamp_sample = uint64_t((d->time+m->opt.timestep)*1e6);
    ground_reset.reset_counter++;
    if (!drone::ReceiveExternalOdometry(ground_reset,wall))return 15;
    // Reset-counter change in flight also forces LAND.
    mj_resetData(m,d);
    drone::ModelLoaded(m,d);
    step(1.2,true,0.f);
    if (!drone::RequestMode(drone::Mode::Offboard) || !drone::SetArmed(true))return 12;
    step(.1,true,0.f);
    auto reset = drone::GetExternalFeedback().sample;
    reset.timestamp_sample += 2000;
    reset.reset_counter++;
    if (drone::ReceiveExternalOdometry(reset,wall))return 13;
    step(.02,false,0.f);
    if(drone::GetStatus().mode != drone::Mode::Land)return 14;
    mjcb_control=nullptr;
    mj_deleteData(d);
    mj_deleteModel(m);
    drone::SetClockForTests(-1);
    return 0;
}
