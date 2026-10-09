
#include "drone_controller.hpp"
#include <AttitudeControl.hpp>
#include <PositionControl.hpp>
#include <rate_control.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>

namespace drone
{
    namespace
    {
        std::recursive_mutex mutex;
        double test_clock = -1;

        class Controller
        {
        public:
            PositionControl pos;
            AttitudeControl att;
            RateControl rate;
            Mode mode = Mode::Hold;
            bool armed = false, configured = false;
            bool hb_pos = false, hb_vel = false, hb_acc = false;
            double hb_time = -100, hb_start = -100, sp_time = -100, joy_time = -100;
            double last_time = -1, yaw_hold = 0;
            const mjModel* model = nullptr;
            std::array<double, 3> hold{0, 0, 1};
            std::array<double, 4> joy{0, 0, 0, 0}, output{};
            Setpoint sp;
            matrix::Vector3f previous_velocity{}, previous_rate{};
            double mass = 1, arm = .12, drag = .016, max_motor = 6;
            int ids[4]{}, body = -1;
            matrix::Quatf q_ned{};

            void resetDynamics()
            {
                pos.resetIntegral();
                rate.resetIntegral();
                last_time = -1;
                output.fill(0);
                previous_velocity.setZero();
                previous_rate.setZero();
            }

            bool ready(double now) const
            {
                if (!(now - hb_time < .5 && now - sp_time < .5 && hb_time - hb_start >= 1 && (hb_pos || hb_vel ||
                    hb_acc)))return false;
                for (int i = 0; i < 3; i++)if (!((hb_pos && std::isfinite(sp.position[i])) || ((hb_pos || hb_vel) &&
                    std::isfinite(sp.velocity[i])) || std::isfinite(sp.acceleration[i])))return false;
                return true;
            }

            bool joyReady(double now) const { return now - joy_time < .5; }

            void load(const mjModel* m)
            {
                model = m;
                configured = false;
                armed = false;
                mode = Mode::Hold;
                resetDynamics();
                hb_time = hb_start = sp_time = joy_time = -100;
                body = mj_name2id(m, mjOBJ_BODY, "drone");
                int meta = mj_name2id(m, mjOBJ_NUMERIC, "drone_parameters");
                if (body < 0 || meta < 0 || m->numeric_size[meta] != 3)return;
                const auto* p = m->numeric_data + m->numeric_adr[meta];
                mass = p[0];
                arm = p[1];
                drag = p[2];
                const char* n[] = {"rotor_1", "rotor_2", "rotor_3", "rotor_4"};
                for (int i = 0; i < 4; i++)
                {
                    ids[i] = mj_name2id(m, mjOBJ_ACTUATOR, n[i]);
                    if (ids[i] < 0)return;
                }
                max_motor = m->actuator_ctrlrange[2 * ids[0] + 1];
                if (mass <= 0 || arm <= 0 || drag <= 0 || max_motor <= 0)return;
                pos.setPositionGains({1.2f, 1.2f, 1.5f});
                pos.setVelocityGains({2.5f, 2.5f, 3.5f}, {.2f, .2f, .5f}, {.05f, .05f, .05f});
                pos.setVelocityLimits(3, 2, 1.5f);
                pos.setThrustLimits(.03f, .95f);
                pos.setHorizontalThrustMargin(.15f);
                pos.setTiltLimit(.55f);
                pos.setHoverThrust(float(mass * 9.81 / (4 * max_motor)));
                att.setProportionalGain({5.f, 5.f, 2.5f}, .5f);
                att.setRateLimit({4.f, 4.f, 2.f});
                // RateControl output here is calibrated in N*m (gains tuned for this model).
                rate.setGains({.045f, .045f, .07f}, {.008f, .008f, .012f}, {.001f, .001f, .001f});
                rate.setIntegratorLimit({.05f, .05f, .05f});
                rate.setFeedForwardGain({0, 0, 0});
                configured = true;
            }

            void step(const mjModel* m, mjData* d)
            {
                if (model != m)load(m);
                if (!configured)return;
                if (last_time >= 0 && d->time < last_time)
                {
                    // viewer reset/history rollback
                    armed = false;
                    mode = Mode::Hold;
                    resetDynamics();
                    hb_time = hb_start = sp_time = joy_time = -100;
                }
                // mj_forward while paused and repeated evaluations do not integrate PID twice.
                if (last_time == d->time)
                {
                    for (int i = 0; i < 4; i++)d->ctrl[ids[i]] = output[i];
                    return;
                }
                float dt = float(last_time < 0 ? m->opt.timestep : std::clamp(d->time - last_time, .0001, .02));
                double now = WallTime();
                mjtNum wv[6], bv[6];
                mj_objectVelocity(m, d, mjOBJ_BODY, body, wv, 0);
                mj_objectVelocity(m, d, mjOBJ_BODY, body, bv, 1);
                matrix::Vector3f ned_p{
                    float(d->xpos[3 * body + 1]), float(d->xpos[3 * body]), float(-d->xpos[3 * body + 2])
                };
                matrix::Vector3f ned_v{float(wv[4]), float(wv[3]), float(-wv[5])};
                matrix::Vector3f omega{float(bv[0]), float(-bv[1]), float(-bv[2])};
                matrix::Dcmf R;
                const auto* r = d->xmat + 9 * body;
                // R_NED_FRD = R_NED_ENU * R_ENU_FLU * diag(1,-1,-1).
                int rows[3] = {1, 0, 2};
                float rs[3] = {1, 1, -1}, cs[3] = {1, -1, -1};
                for (int i = 0; i < 3; i++)for (int j = 0; j < 3; j++)R(i, j) = float(
                    rs[i] * r[3 * rows[i] + j] * cs[j]);
                q_ned = matrix::Quatf(R);
                if ((mode == Mode::Offboard && !ready(now)) || (mode == Mode::RC && !joyReady(now)))
                {
                    mode = Mode::Hold;
                    hold = {d->xpos[3 * body], d->xpos[3 * body + 1], std::max(.3, double(d->xpos[3 * body + 2]))};
                    pos.resetIntegral();
                    rate.resetIntegral();
                    std::puts("[drone] input timeout -> HOLD");
                }
                double thrust = 0;
                matrix::Quatf qd;
                float yaw_feed = 0;
                if (!armed)
                {
                    output.fill(0);
                    pos.resetIntegral();
                    rate.resetIntegral();
                }
                else if (mode == Mode::RC)
                {
                    yaw_hold += -joy[2] * 1.5 * dt; // RC yaw positive is left in FLU; convert to FRD/NED.
                    qd = matrix::Quatf(matrix::Eulerf(float(joy[0] * .5), float(-joy[1] * .5), float(yaw_hold)));
                    yaw_feed = float(-joy[2] * 1.5);
                    thrust = 4 * max_motor * joy[3];
                }
                else
                {
                    trajectory_setpoint_s input = PositionControl::empty_trajectory_setpoint;
                    if (mode == Mode::Offboard)
                    {
                        for (int i = 0; i < 3; i++)
                        {
                            input.position[i] = hb_pos ? sp.position[i] : NAN;
                            input.velocity[i] = (hb_pos || hb_vel) ? sp.velocity[i] : NAN;
                            input.acceleration[i] = sp.acceleration[i];
                        }
                        input.yaw = sp.yaw;
                        input.yawspeed = sp.yaw_rate;
                    }
                    else
                    {
                        input.position[0] = float(hold[1]);
                        input.position[1] = float(hold[0]);
                        input.position[2] = float(-hold[2]);
                        input.yaw = float(yaw_hold);
                    }
                    PositionControlStates state{};
                    state.position = ned_p;
                    state.velocity = ned_v;
                    state.acceleration = last_time < 0 ? matrix::Vector3f{} : (ned_v - previous_velocity) / dt;
                    state.yaw = matrix::Eulerf(q_ned).psi();
                    pos.setState(state);
                    pos.setInputSetpoint(input);
                    if (!pos.update(dt))
                    {
                        mode = Mode::Hold;
                        hold = {d->xpos[3 * body], d->xpos[3 * body + 1], std::max(.3, double(d->xpos[3 * body + 2]))};
                        output.fill(0);
                        armed = false;
                        std::puts("[drone] invalid setpoint -> disarmed");
                    }
                    else
                    {
                        vehicle_attitude_setpoint_s asp{};
                        pos.getAttitudeSetpoint(asp);
                        qd = matrix::Quatf(asp.q_d);
                        yaw_feed = asp.yaw_sp_move_rate;
                        thrust = -asp.thrust_body[2] * 4 * max_motor;
                    }
                }
                if (armed)
                {
                    att.setAttitudeSetpoint(qd, yaw_feed);
                    auto rate_sp = att.update(q_ned);
                    auto accel = last_time < 0 ? matrix::Vector3f{} : (omega - previous_rate) / dt;
                    auto torque_frd = rate.update(omega, rate_sp, accel, dt, thrust < .2);
                    double torque[3] = {torque_frd(0), -torque_frd(1), -torque_frd(2)};
                    double x[4] = {arm, -arm, -arm, arm}, y[4] = {arm, arm, -arm, -arm}, s[4] = {1, -1, 1, -1};
                    matrix::Vector3f applied{};
                    for (int i = 0; i < 4; i++)
                    {
                        double f = thrust / 4 + y[i] * torque[0] / (4 * arm * arm) - x[i] * torque[1] / (4 * arm * arm)
                            + s[i] * torque[2] / (4 * drag);
                        output[i] = std::clamp(f, 0., max_motor);
                        applied(0) += float(y[i] * output[i]);
                        applied(1) += float(x[i] * output[i]);
                        applied(2) += float(-s[i] * drag * output[i]);
                    }
                    for (int j = 0; j < 3; j++)
                    {
                        rate.setPositiveSaturationFlag(j, torque_frd(j) - applied(j) > .002f);
                        rate.setNegativeSaturationFlag(j, torque_frd(j) - applied(j) < -.002f);
                    }
                }
                for (int i = 0; i < 4; i++)d->ctrl[ids[i]] = output[i];
                previous_velocity = ned_v;
                previous_rate = omega;
                last_time = d->time;
                int goal = mj_name2id(m, mjOBJ_BODY, "goal");
                if (goal >= 0 && m->body_mocapid[goal] >= 0)
                {
                    int adr = 3 * m->body_mocapid[goal];
                    if (mode == Mode::Offboard && hb_pos)
                    {
                        d->mocap_pos[adr] = sp.position[1];
                        d->mocap_pos[adr + 1] = sp.position[0];
                        d->mocap_pos[adr + 2] = -sp.position[2];
                    }
                    else for (int i = 0; i < 3; i++)d->mocap_pos[adr + i] = hold[i];
                }
            }
        } c;
    }

    double WallTime()
    {
        if (test_clock >= 0)return test_clock;
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void SetClockForTests(double t)
    {
        std::lock_guard<std::recursive_mutex> l(mutex);
        test_clock = t;
    }

    void ModelLoaded(const mjModel* m, mjData*)
    {
        std::lock_guard<std::recursive_mutex> l(mutex);
        c.load(m);
    }

    void Control(const mjModel* m, mjData* d)
    {
        std::lock_guard<std::recursive_mutex> l(mutex);
        c.step(m, d);
    }

    void SetTarget(double x, double y, double z)
    {
        std::lock_guard<std::recursive_mutex> l(mutex);
        c.hold = {x, y, z};
    }

    Status GetStatus()
    {
        std::lock_guard<std::recursive_mutex> l(mutex);
        return {c.mode, c.armed, c.ready(WallTime()), c.joyReady(WallTime())};
    }

    bool RequestMode(Mode mode)
    {
        std::lock_guard<std::recursive_mutex> l(mutex);
        if (mode == Mode::Offboard && !c.ready(WallTime()))return false;
        if (mode == Mode::RC && !c.joyReady(WallTime()))return false;
        if (c.mode != mode)
        {
            c.mode = mode;
            c.pos.resetIntegral();
            c.rate.resetIntegral();
            c.yaw_hold = matrix::Eulerf(c.q_ned).psi();
        }
        return true;
    }

    bool SetArmed(bool armed)
    {
        std::lock_guard<std::recursive_mutex> l(mutex);
        if (armed && !c.configured)return false;
        if (armed && c.mode == Mode::RC && (!c.joyReady(WallTime()) || c.joy[3] > .1))return false;
        c.armed = armed;
        c.pos.resetIntegral();
        c.rate.resetIntegral();
        return true;
    }

    void Heartbeat(bool p, bool v, bool a, double now)
    {
        std::lock_guard<std::recursive_mutex> l(mutex);
        if (now - c.hb_time > .5)c.hb_start = now;
        c.hb_time = now;
        c.hb_pos = p;
        c.hb_vel = v;
        c.hb_acc = a;
    }

    bool ReceiveSetpoint(const Setpoint& sp, double now)
    {
        std::lock_guard<std::recursive_mutex> l(mutex);
        auto valid = [](float x) { return std::isfinite(x) || std::isnan(x); };
        for (int i = 0; i < 3; i++)if (!valid(sp.position[i]) || !valid(sp.velocity[i]) || !valid(sp.acceleration[i]))
            return false;
        if (!valid(sp.yaw) || !valid(sp.yaw_rate))return false;
        for (int i = 0; i < 3; i++)if (!(std::isfinite(sp.position[i]) || std::isfinite(sp.velocity[i]) ||
            std::isfinite(sp.acceleration[i])))return false;
        for (const auto* field : {&sp.position, &sp.velocity, &sp.acceleration})if (std::isfinite((*field)[0]) !=
            std::isfinite((*field)[1]))return false;
        c.sp = sp;
        c.sp_time = now;
        return true;
    }

    void ReceiveJoy(double r, double p, double y, double t, double now)
    {
        std::lock_guard<std::recursive_mutex> l(mutex);
        if (!std::isfinite(r) || !std::isfinite(p) || !std::isfinite(y) || !std::isfinite(t))return;
        c.joy = {std::clamp(r, -1., 1.), std::clamp(p, -1., 1.), std::clamp(y, -1., 1.), std::clamp(t, 0., 1.)};
        c.joy_time = now;
    }
}
