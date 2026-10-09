#include "runtime.hpp"
#include "drone_controller.hpp"
#include "camera_renderer.hpp"
#ifdef DRONE_ROS_INTEGRATION_TEST
#include "ros_probe.hpp"
#endif
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <matrix/matrix/math.hpp>
#include <atomic>
#include <thread>
#include <memory>
#include <cstring>
#include <algorithm>

namespace drone
{
    namespace
    {
        using Sensor = px4_msgs::msg::SensorCombined;
        using Command = px4_msgs::msg::VehicleCommand;
        using Ack = px4_msgs::msg::VehicleCommandAck;
        using VS = px4_msgs::msg::VehicleStatus;

        builtin_interfaces::msg::Time Stamp(double t)
        {
            int64_t ns = int64_t(std::max(0., t) * 1e9);
            builtin_interfaces::msg::Time s;
            s.sec = int32_t(ns / 1000000000);
            s.nanosec = uint32_t(ns % 1000000000);
            return s;
        }

        class Bridge : public rclcpp::Node
        {
        public:
            Bridge() : Node("drone_sim", rclcpp::NodeOptions().use_intra_process_comms(true))
            {
                width = declare_parameter("camera.width", 640);
                height = declare_parameter("camera.height", 480);
                fps = declare_parameter("camera.fps", 20.);
                imu_hz = declare_parameter("imu.hz", 500.);
                camera_enabled = declare_parameter("camera.enabled", true);
                for (int i = 0; i < 4; i++)
                {
                    const char* names[] = {"roll", "pitch", "yaw", "throttle"};
                    const int defaults[] = {0, 1, 3, 2};
                    const double signs[] = {1, -1, 1, 1};
                    axes[i] = declare_parameter(std::string("joy.axis.") + names[i], defaults[i]);
                    sign[i] = declare_parameter(std::string("joy.sign.") + names[i], signs[i]);
                }
                deadzone = declare_parameter("joy.deadzone", .05);
                arm_button = declare_parameter("joy.arm_button", -1);
                mode_button = declare_parameter("joy.mode_button", -1);
                width = std::clamp(width, 64, 1920);
                height = std::clamp(height, 48, 1080);
                fps = std::clamp(fps, 1., 60.);
                imu_hz = std::clamp(imu_hz, 1., 500.);
                deadzone = std::clamp(deadzone, 0., .5);
                auto sensor_qos = rclcpp::SensorDataQoS().keep_last(5);
                imu = create_publisher<sensor_msgs::msg::Imu>("/imu/data", sensor_qos);
                combined = create_publisher<Sensor>("/fmu/out/sensor_combined", sensor_qos);
                local = create_publisher<px4_msgs::msg::VehicleLocalPosition>(
                    "/fmu/out/vehicle_local_position", sensor_qos);
                attitude = create_publisher<px4_msgs::msg::VehicleAttitude>("/fmu/out/vehicle_attitude", sensor_qos);
                status = create_publisher<VS>("/fmu/out/vehicle_status", sensor_qos);
                ack = create_publisher<Ack>("/fmu/out/vehicle_command_ack", 10);
                odom = create_publisher<nav_msgs::msg::Odometry>("/ground_truth/odometry", sensor_qos);
                clock_pub = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
                rgb = create_publisher<sensor_msgs::msg::Image>("/camera/rgb/image_raw", sensor_qos);
                gray = create_publisher<sensor_msgs::msg::Image>("/camera/gray/image_raw", sensor_qos);
                depth = create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_raw", sensor_qos);
                info = create_publisher<sensor_msgs::msg::CameraInfo>("/camera/camera_info", sensor_qos);
                tf = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
                static_tf = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
                subs.push_back(create_subscription<sensor_msgs::msg::Joy>(
                    "/joy", sensor_qos, [this](sensor_msgs::msg::Joy::ConstSharedPtr j) { OnJoy(*j); }));
                subs.push_back(create_subscription<px4_msgs::msg::OffboardControlMode>(
                    "/fmu/in/offboard_control_mode", sensor_qos,
                    [](px4_msgs::msg::OffboardControlMode::ConstSharedPtr h)
                    {
                        Heartbeat(h->position, h->velocity, h->acceleration, WallTime());
                    }));
                subs.push_back(create_subscription<px4_msgs::msg::TrajectorySetpoint>(
                    "/fmu/in/trajectory_setpoint", sensor_qos, [](px4_msgs::msg::TrajectorySetpoint::ConstSharedPtr s)
                    {
                        Setpoint sp;
                        sp.position = s->position;
                        sp.velocity = s->velocity;
                        sp.acceleration = s->acceleration;
                        sp.yaw = s->yaw;
                        sp.yaw_rate = s->yawspeed;
                        ReceiveSetpoint(sp, WallTime());
                    }));
                subs.push_back(create_subscription<Command>("/fmu/in/vehicle_command", sensor_qos,
                                                            [this](Command::ConstSharedPtr c) { OnCommand(*c); }));
                Service("~/arm", [] { return SetArmed(true); });
                Service("~/disarm", [] { return SetArmed(false); });
                Service("~/mode_hold", [] { return RequestMode(Mode::Hold); });
                Service("~/mode_rc", [] { return RequestMode(Mode::RC); });
                Service("~/mode_offboard", [] { return RequestMode(Mode::Offboard); });
                RCLCPP_INFO(get_logger(),
                            "PX4 1.14 control cores; messages require px4_msgs release/1.14. Startup disarmed.");
            }

            template <class F>
            void Service(const char* name, F function)
            {
                services.push_back(create_service<std_srvs::srv::Trigger>(
                    name, [function](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                     std::shared_ptr<std_srvs::srv::Trigger::Response> res)
                    {
                        res->success = function();
                        res->message = res->success
                                           ? "accepted"
                                           : "rejected: check heartbeat/setpoint, RC connection/throttle or model";
                    }));
            }

            void OnCommand(const Command& c)
            {
                if ((c.target_system != 0 && c.target_system != 1) || (c.target_component != 0 && c.target_component !=
                    1))return;
                uint8_t result = Ack::VEHICLE_CMD_RESULT_UNSUPPORTED;
                if (c.command == Command::VEHICLE_CMD_COMPONENT_ARM_DISARM)
                {
                    if (std::isfinite(c.param1) && (std::abs(c.param1) < .1 || std::abs(c.param1 - 1) < .1))
                    {
                        bool ok = SetArmed(c.param1 > .5f);
                        result = ok ? Ack::VEHICLE_CMD_RESULT_ACCEPTED : Ack::VEHICLE_CMD_RESULT_DENIED;
                    }
                }
                if (c.command == Command::VEHICLE_CMD_DO_SET_MODE)
                {
                    bool supported = std::isfinite(c.param1) && std::isfinite(c.param2) && std::abs(c.param1 - 1) < .1;
                    bool ok = false;
                    if (supported && std::abs(c.param2 - 6) < .1)ok = RequestMode(Mode::Offboard);
                    else if (supported && std::abs(c.param2 - 3) < .1)ok = RequestMode(Mode::Hold);
                    else if (supported && std::abs(c.param2 - 7) < .1)ok = RequestMode(Mode::RC);
                    else supported = false;
                    result = !supported
                                 ? Ack::VEHICLE_CMD_RESULT_UNSUPPORTED
                                 : ok
                                 ? Ack::VEHICLE_CMD_RESULT_ACCEPTED
                                 : Ack::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED;
                }
                Ack a;
                a.timestamp = last_us.load();
                a.command = c.command;
                a.result = result;
                a.target_system = c.source_system;
                a.target_component = c.source_component;
                ack->publish(a);
            }

            void OnJoy(const sensor_msgs::msg::Joy& j)
            {
                double value[4];
                for (int i = 0; i < 4; i++)
                {
                    if (axes[i] < 0 || axes[i] >= int(j.axes.size()) || !std::isfinite(j.axes[axes[i]]))
                    {
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                             "Joy mapping invalid; inspect /joy and config/sim.yaml");
                        return;
                    }
                    value[i] = std::clamp(double(j.axes[axes[i]]) * sign[i], -1., 1.);
                    if (i < 3)
                    {
                        if (std::abs(value[i]) < deadzone)value[i] = 0;
                        else value[i] = std::copysign((std::abs(value[i]) - deadzone) / (1 - deadzone), value[i]);
                    }
                }
                ReceiveJoy(value[0], value[1], value[2], (value[3] + 1) * .5, WallTime());
                auto pressed = [&](int i) { return i >= 0 && i < int(j.buttons.size()) && j.buttons[i] != 0; };
                bool a = pressed(arm_button), b = pressed(mode_button);
                if (buttons_initialized)
                {
                    if (a && !last_arm)SetArmed(!GetStatus().armed);
                    if (b && !last_mode)RequestMode(GetStatus().mode == Mode::RC ? Mode::Offboard : Mode::RC);
                }
                last_arm = a;
                last_mode = b;
                buttons_initialized = true;
            }

            void Loaded(const mjModel* m, const mjData* d)
            {
                generation.fetch_add(1);
                last_imu = last_state = last_clock = -1;
                next_imu = 0;
                imu_dt = 0;
                sum_gyro.fill(0);
                sum_acc.fill(0);
                last_us = 0;
                int b = mj_name2id(m, mjOBJ_BODY, "drone"), i = mj_name2id(m, mjOBJ_SITE, "imu"), cam = mj_name2id(
                        m, mjOBJ_CAMERA, "front");
                if (b < 0 || i < 0 || cam < 0)return;
                std::vector<geometry_msgs::msg::TransformStamped> frames;
                geometry_msgs::msg::TransformStamped ti;
                ti.header.stamp = Stamp(d->time);
                ti.header.frame_id = "base_link";
                ti.child_frame_id = "imu_link";
                ti.transform.translation.x = m->site_pos[3 * i];
                ti.transform.translation.y = m->site_pos[3 * i + 1];
                ti.transform.translation.z = m->site_pos[3 * i + 2];
                ti.transform.rotation.w = m->site_quat[4 * i];
                ti.transform.rotation.x = m->site_quat[4 * i + 1];
                ti.transform.rotation.y = m->site_quat[4 * i + 2];
                ti.transform.rotation.z = m->site_quat[4 * i + 3];
                frames.push_back(ti);
                geometry_msgs::msg::TransformStamped tc;
                tc.header = ti.header;
                tc.child_frame_id = "camera_optical_frame";
                tc.transform.translation.x = m->cam_pos[3 * cam];
                tc.transform.translation.y = m->cam_pos[3 * cam + 1];
                tc.transform.translation.z = m->cam_pos[3 * cam + 2];
                mjtNum flip[4] = {0, 1, 0, 0}, q[4];
                mju_mulQuat(q, m->cam_quat + 4 * cam, flip);
                tc.transform.rotation.w = q[0];
                tc.transform.rotation.x = q[1];
                tc.transform.rotation.y = q[2];
                tc.transform.rotation.z = q[3];
                frames.push_back(tc);
                static_tf->sendTransform(frames);
            }

            void Observe(const mjModel* m, mjData* d)
            {
                if (d->time < last_clock)
                {
                    last_clock = last_imu = last_state = -1;
                    next_imu = 0;
                    imu_dt = 0;
                    sum_gyro.fill(0);
                    sum_acc.fill(0);
                    generation.fetch_add(1);
                }
                if (last_clock == d->time)return;
                // Recompute poses and IMU at the state whose timestamp is being published.
                double sample_dt = last_clock < 0 ? m->opt.timestep : d->time - last_clock;
                mj_forward(m, d);
                last_clock = d->time;
                last_us = uint64_t(d->time * 1e6);
                auto stamp = Stamp(d->time);
                rosgraph_msgs::msg::Clock c;
                c.clock = stamp;
                clock_pub->publish(c);
                int b = mj_name2id(m, mjOBJ_BODY, "drone"), gyro = mj_name2id(m, mjOBJ_SENSOR, "gyro"), acc =
                        mj_name2id(m, mjOBJ_SENSOR, "accel");
                if (b < 0 || gyro < 0 || acc < 0)return;
                const auto* gyro_sample = d->sensordata + m->sensor_adr[gyro];
                const auto* acc_sample = d->sensordata + m->sensor_adr[acc];
                for (int k = 0; k < 3; k++)
                {
                    sum_gyro[k] += gyro_sample[k] * sample_dt;
                    sum_acc[k] += acc_sample[k] * sample_dt;
                }
                imu_dt += sample_dt;
                if (d->time >= next_imu - 1e-8)
                {
                    Sensor s;
                    s.timestamp = last_us.load();
                    s.gyro_integral_dt = s.accelerometer_integral_dt = uint32_t(imu_dt * 1e6 + .5);
                    mjtNum g[3], a[3];
                    for (int k = 0; k < 3; k++)
                    {
                        g[k] = sum_gyro[k] / imu_dt;
                        a[k] = sum_acc[k] / imu_dt;
                    }
                    // gyro/accel measurements are in the same imu site frame. Rotate into body before FRD conversion.
                    int site = m->sensor_objid[gyro];
                    mjtNum rot[9], gb[3], ab[3];
                    mju_quat2Mat(rot, m->site_quat + 4 * site);
                    mju_mulMatVec(gb, rot, g, 3, 3);
                    mju_mulMatVec(ab, rot, a, 3, 3);
                    for (int k = 0; k < 3; k++)
                    {
                        s.gyro_rad[k] = float((k ? -1 : 1) * gb[k]);
                        s.accelerometer_m_s2[k] = float((k ? -1 : 1) * ab[k]);
                    }
                    combined->publish(s);
                    sensor_msgs::msg::Imu im;
                    im.header.stamp = stamp;
                    im.header.frame_id = "imu_link";
                    im.orientation_covariance[0] = -1;
                    im.angular_velocity.x = g[0];
                    im.angular_velocity.y = g[1];
                    im.angular_velocity.z = g[2];
                    im.linear_acceleration.x = a[0];
                    im.linear_acceleration.y = a[1];
                    im.linear_acceleration.z = a[2];
                    imu->publish(im);
                    last_imu = d->time;
                    sum_gyro.fill(0);
                    sum_acc.fill(0);
                    imu_dt = 0;
                    do { next_imu += 1 / imu_hz; }
                    while (next_imu <= d->time + 1e-8);
                }
                if (last_state < 0 || d->time - last_state >= .02 - 1e-8)
                {
                    auto st = GetStatus();
                    VS vs;
                    vs.timestamp = last_us.load();
                    vs.arming_state = st.armed ? VS::ARMING_STATE_ARMED : VS::ARMING_STATE_STANDBY;
                    vs.nav_state = st.mode == Mode::Offboard
                                       ? VS::NAVIGATION_STATE_OFFBOARD
                                       : st.mode == Mode::RC
                                       ? VS::NAVIGATION_STATE_STAB
                                       : VS::NAVIGATION_STATE_POSCTL;
                    vs.nav_state_user_intention = vs.nav_state;
                    status->publish(vs);
                    const auto* r = d->xmat + 9 * b;
                    matrix::Dcmf R;
                    int row[3] = {1, 0, 2};
                    float rs[3] = {1, 1, -1}, cs[3] = {1, -1, -1};
                    for (int i = 0; i < 3; i++)for (int j = 0; j < 3; j++)R(i, j) = float(
                        rs[i] * r[3 * row[i] + j] * cs[j]);
                    matrix::Quatf q(R);
                    px4_msgs::msg::VehicleAttitude at;
                    at.timestamp = at.timestamp_sample = last_us.load();
                    for (int i = 0; i < 4; i++)at.q[i] = q(i);
                    attitude->publish(at);
                    mjtNum vel[6];
                    mj_objectVelocity(m, d, mjOBJ_BODY, b, vel, 0);
                    px4_msgs::msg::VehicleLocalPosition lp;
                    lp.timestamp = lp.timestamp_sample = last_us.load();
                    lp.x = float(d->xpos[3 * b + 1]);
                    lp.y = float(d->xpos[3 * b]);
                    lp.z = float(-d->xpos[3 * b + 2]);
                    lp.vx = float(vel[4]);
                    lp.vy = float(vel[3]);
                    lp.vz = float(-vel[5]);
                    lp.xy_valid = lp.z_valid = lp.v_xy_valid = lp.v_z_valid = true;
                    lp.heading = matrix::Eulerf(q).psi();
                    local->publish(lp);
                    geometry_msgs::msg::TransformStamped transform;
                    transform.header.stamp = stamp;
                    transform.header.frame_id = "map";
                    transform.child_frame_id = "base_link";
                    transform.transform.translation.x = d->xpos[3 * b];
                    transform.transform.translation.y = d->xpos[3 * b + 1];
                    transform.transform.translation.z = d->xpos[3 * b + 2];
                    transform.transform.rotation.w = d->xquat[4 * b];
                    transform.transform.rotation.x = d->xquat[4 * b + 1];
                    transform.transform.rotation.y = d->xquat[4 * b + 2];
                    transform.transform.rotation.z = d->xquat[4 * b + 3];
                    tf->sendTransform(transform);
                    nav_msgs::msg::Odometry od;
                    od.header = transform.header;
                    od.child_frame_id = "base_link";
                    od.pose.pose.position.x = transform.transform.translation.x;
                    od.pose.pose.position.y = transform.transform.translation.y;
                    od.pose.pose.position.z = transform.transform.translation.z;
                    od.pose.pose.orientation = transform.transform.rotation;
                    mjtNum bodyvel[6];
                    mj_objectVelocity(m, d, mjOBJ_BODY, b, bodyvel, 1);
                    od.twist.twist.angular.x = bodyvel[0];
                    od.twist.twist.angular.y = bodyvel[1];
                    od.twist.twist.angular.z = bodyvel[2];
                    od.twist.twist.linear.x = bodyvel[3];
                    od.twist.twist.linear.y = bodyvel[4];
                    od.twist.twist.linear.z = bodyvel[5];
                    odom->publish(od);
                    last_state = d->time;
                }
            }

            void Render(const mjModel* m, mjData* d, mjrContext* viewer)
            {
                if (!camera_enabled)return;
                int gen = generation.load();
                if (gen != render_generation)
                {
                    renderer.Release();
                    render_generation = gen;
                    last_camera = -1;
                }
                if (d->time < last_camera)last_camera = -1;
                if (last_camera >= 0 && d->time - last_camera < 1 / fps - 1e-8)return;
                CameraFrame f;
                if (renderer.Render(m, d, width, height, f))
                {
                    auto image = [&](const char* enc, int step, const void* data, size_t bytes)
                    {
                        sensor_msgs::msg::Image i;
                        i.header.stamp = Stamp(f.time);
                        i.header.frame_id = "camera_optical_frame";
                        i.width = f.width;
                        i.height = f.height;
                        i.encoding = enc;
                        i.step = step;
                        i.is_bigendian = false;
                        i.data.resize(bytes);
                        std::memcpy(i.data.data(), data, bytes);
                        return i;
                    };
                    rgb->publish(image("rgb8", f.width * 3, f.rgb.data(), f.rgb.size()));
                    gray->publish(image("mono8", f.width, f.gray.data(), f.gray.size()));
                    depth->publish(image("32FC1", f.width * 4, f.depth.data(), f.depth.size() * sizeof(float)));
                    sensor_msgs::msg::CameraInfo ci;
                    ci.header.stamp = Stamp(f.time);
                    ci.header.frame_id = "camera_optical_frame";
                    ci.width = f.width;
                    ci.height = f.height;
                    ci.distortion_model = "plumb_bob";
                    ci.d = {0, 0, 0, 0, 0};
                    ci.k = {f.fx, 0, f.cx, 0, f.fy, f.cy, 0, 0, 1};
                    ci.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
                    ci.p = {f.fx, 0, f.cx, 0, 0, f.fy, f.cy, 0, 0, 0, 1, 0};
                    info->publish(ci);
                    last_camera = d->time;
                }
                mjr_setBuffer(mjFB_WINDOW, viewer);
            }

            void ReleaseCamera() { renderer.Release(); }

        private:
            int width, height, axes[4], arm_button, mode_button;
            double sign[4], fps, imu_hz, deadzone;
            bool camera_enabled, buttons_initialized = false, last_arm = false, last_mode = false;
            double last_imu = -1, last_state = -1, last_clock = -1, last_camera = -1, next_imu = 0, imu_dt = 0;
            std::array<double, 3> sum_gyro{}, sum_acc{};
            std::atomic<uint64_t> last_us{0};
            std::atomic<int> generation{0};
            int render_generation = -1;
            CameraRenderer renderer;
            std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
            std::vector<rclcpp::ServiceBase::SharedPtr> services;
            rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu;
            rclcpp::Publisher<Sensor>::SharedPtr combined;
            rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local;
            rclcpp::Publisher<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude;
            rclcpp::Publisher<VS>::SharedPtr status;
            rclcpp::Publisher<Ack>::SharedPtr ack;
            rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom;
            rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub;
            rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb, gray, depth;
            rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info;
            std::unique_ptr<tf2_ros::TransformBroadcaster> tf;
            std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf;
        };

        std::shared_ptr<Bridge> bridge;
        std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
        std::thread ros_thread;
#ifdef DRONE_ROS_INTEGRATION_TEST
        std::shared_ptr<RosProbe> probe;
        bool probe_passed = false;
#endif
    }

    void RuntimeStart(int argc, char** argv)
    {
        rclcpp::init(argc, argv);
        bridge = std::make_shared<Bridge>();
        executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor->add_node(bridge);
#ifdef DRONE_ROS_INTEGRATION_TEST
        probe = std::make_shared<RosProbe>();executor->add_node(probe);
#endif
        ros_thread = std::thread([] { executor->spin(); });
    }
#ifdef DRONE_ROS_INTEGRATION_TEST
    bool RuntimeTestPassed() { return probe_passed; }
#endif
    bool RuntimeRunning() { return rclcpp::ok(); }

    void RuntimeStop()
    {
        if (bridge)bridge->ReleaseCamera();
        if (executor)executor->cancel();
        if (ros_thread.joinable())ros_thread.join();
#ifdef DRONE_ROS_INTEGRATION_TEST
        if (probe)
        {
            probe->Report();
            probe_passed = probe->Passed();
            probe.reset();
        }
#endif
        bridge.reset();
        executor.reset();
        rclcpp::shutdown();
    }

    void RuntimeModelLoaded(const mjModel* m, mjData* d) { if (bridge)bridge->Loaded(m, d); }

    void AfterStep(const mjModel* m, mjData* d)
    {
        if (bridge && rclcpp::ok())
        {
            try { bridge->Observe(m, d); }
            catch (const rclcpp::exceptions::RCLError&) { if (rclcpp::ok())throw; }
        }
    }

    void RenderSensors(const mjModel* m, mjData* d, mjrContext* viewer)
    {
        if (bridge && rclcpp::ok())
        {
            try { bridge->Render(m, d, viewer); }
            catch (const rclcpp::exceptions::RCLError&) { if (rclcpp::ok())throw; }
        }
    }
}
