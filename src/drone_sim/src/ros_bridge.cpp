#include "runtime.hpp"
#include "drone_controller.hpp"
#include "camera_renderer.hpp"
#include "sensor_rig.hpp"
#include "imu_noise.hpp"
#include "sensor_faults.hpp"
#ifdef DRONE_ROS_INTEGRATION_TEST
#include "ros_probe.hpp"
#endif
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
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
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <atomic>
#include <thread>
#include <memory>
#include <cstring>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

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

        sensor_msgs::msg::Image Image(const std::string& frame, double time, int width, int height,
                                     const char* encoding, int step, const void* data, size_t bytes)
        {
            sensor_msgs::msg::Image out;
            out.header.stamp=Stamp(time);out.header.frame_id=frame;
            out.width=width;out.height=height;out.encoding=encoding;out.step=step;
            out.is_bigendian=false;out.data.resize(bytes);std::memcpy(out.data.data(),data,bytes);
            return out;
        }
        sensor_msgs::msg::CameraInfo CameraInfo(const std::string& frame, double time, int width, int height,
                                               double fx, double fy, double cx, double cy, double tx=0)
        {
            sensor_msgs::msg::CameraInfo ci;
            ci.header.stamp=Stamp(time);ci.header.frame_id=frame;ci.width=width;ci.height=height;
            ci.distortion_model="plumb_bob";ci.d={0,0,0,0,0};
            ci.k={fx,0,cx,0,fy,cy,0,0,1};ci.r={1,0,0,0,1,0,0,0,1};
            ci.p={fx,0,cx,tx,0,fy,cy,0,0,0,1,0};return ci;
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
                imu_noise_config.enabled = declare_parameter("imu.noise.enabled", imu_noise_config.enabled);
                const int noise_seed = declare_parameter("imu.noise.seed", 0);
                if (noise_seed < 0) throw std::invalid_argument("imu.noise.seed must be non-negative");
                imu_noise_config.seed = static_cast<uint32_t>(noise_seed);
                imu_noise_config.gyro_noise_density = declare_parameter(
                    "imu.noise.gyro_noise_density", imu_noise_config.gyro_noise_density);
                imu_noise_config.accel_noise_density = declare_parameter(
                    "imu.noise.accel_noise_density", imu_noise_config.accel_noise_density);
                imu_noise_config.gyro_turn_on_bias_std = declare_parameter(
                    "imu.noise.gyro_turn_on_bias_std", imu_noise_config.gyro_turn_on_bias_std);
                imu_noise_config.accel_turn_on_bias_std = declare_parameter(
                    "imu.noise.accel_turn_on_bias_std", imu_noise_config.accel_turn_on_bias_std);
                imu_noise_config.gyro_bias_instability = declare_parameter(
                    "imu.noise.gyro_bias_instability", imu_noise_config.gyro_bias_instability);
                imu_noise_config.accel_bias_instability = declare_parameter(
                    "imu.noise.accel_bias_instability", imu_noise_config.accel_bias_instability);
                imu_noise_config.gyro_bias_tau = declare_parameter(
                    "imu.noise.gyro_bias_tau", imu_noise_config.gyro_bias_tau);
                imu_noise_config.accel_bias_tau = declare_parameter(
                    "imu.noise.accel_bias_tau", imu_noise_config.accel_bias_tau);
                imu_noise_config.gyro_scale_error = declare_parameter(
                    "imu.noise.gyro_scale_error", imu_noise_config.gyro_scale_error);
                imu_noise_config.accel_scale_error = declare_parameter(
                    "imu.noise.accel_scale_error", imu_noise_config.accel_scale_error);
                imu_noise_config.gyro_quantization = declare_parameter(
                    "imu.noise.gyro_quantization", imu_noise_config.gyro_quantization);
                imu_noise_config.accel_quantization = declare_parameter(
                    "imu.noise.accel_quantization", imu_noise_config.accel_quantization);
                imu_noise_config.gyro_range = declare_parameter("imu.noise.gyro_range", imu_noise_config.gyro_range);
                imu_noise_config.accel_range = declare_parameter("imu.noise.accel_range", imu_noise_config.accel_range);
                imu_noise.Configure(imu_noise_config);
                camera_enabled = declare_parameter("camera.enabled", true);
                stereo_fps=declare_parameter("camera.stereo_fps",fps);
                mono_fps=declare_parameter("camera.mono_fps",fps);
                legacy_topics=declare_parameter("camera.publish_legacy_topics",true);
                legacy_depth=declare_parameter("camera.publish_depth",true);
                publish_truth_tf=declare_parameter("ground_truth.publish_tf",false);
                tof_enabled=declare_parameter("tof.enabled",true);
                tof_hz=declare_parameter("tof.hz",15.);
                rig_config=RigConfig::Default();
                rig_config.base_body=declare_parameter("rig.base_body",rig_config.base_body);
                const char* prefixes[]={"rig.stereo.left","rig.stereo.right","rig.mono"};
                for(int i=0;i<3;++i) {
                    const std::string prefix=prefixes[i];
                    camera_on[i]=declare_parameter(prefix+".enabled",true);
                    rig_config.cameras[i].name=declare_parameter(prefix+".camera",rig_config.cameras[i].name);
                    ReadPose(prefix,rig_config.cameras[i].pose);
                }
                double sfov=declare_parameter("rig.stereo.fovy_deg",80.);
                rig_config.cameras[0].fovy_deg=rig_config.cameras[1].fovy_deg=sfov;
                rig_config.cameras[2].fovy_deg=declare_parameter("rig.mono.fovy_deg",80.);
                rig_config.tof_site=declare_parameter("rig.tof.site",rig_config.tof_site);
                ReadPose("rig.tof",rig_config.tof_pose);
                rig_config.tof_rows=declare_parameter("tof.rows",8);
                rig_config.tof_cols=declare_parameter("tof.cols",8);
                rig_config.tof_fov_x_deg=declare_parameter("tof.fov_x_deg",45.);
                rig_config.tof_fov_y_deg=declare_parameter("tof.fov_y_deg",45.);
                rig_config.tof_min_range=declare_parameter("tof.min_range",.05);
                rig_config.tof_max_range=declare_parameter("tof.max_range",4.);
                rig_config.tof_include_visual_geoms=declare_parameter("tof.include_visual_geoms",false);
                for(double rate:{stereo_fps,mono_fps,tof_hz})
                    if(!std::isfinite(rate)||rate<=0||rate>500)throw std::invalid_argument("Sensor rates must be finite and in (0,500] Hz");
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
                const char* topics[]={"/sensors/stereo/left","/sensors/stereo/right","/sensors/mono"};
                for(int i=0;i<3;++i) {
                    std::string prefix=topics[i];
                    cameras[i].gray=create_publisher<sensor_msgs::msg::Image>(prefix+"/image_raw",sensor_qos);
                    cameras[i].color=create_publisher<sensor_msgs::msg::Image>(prefix+"/image_color",sensor_qos);
                    cameras[i].info=create_publisher<sensor_msgs::msg::CameraInfo>(prefix+"/camera_info",sensor_qos);
                }
                tof_range=create_publisher<sensor_msgs::msg::Image>("/sensors/tof/range",sensor_qos);
                tof_valid=create_publisher<sensor_msgs::msg::Image>("/sensors/tof/valid",sensor_qos);
                tof_info=create_publisher<sensor_msgs::msg::CameraInfo>("/sensors/tof/camera_info",sensor_qos);
                tof_points=create_publisher<sensor_msgs::msg::PointCloud2>("/sensors/tof/points",sensor_qos);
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

            void ReadPose(const std::string& prefix,SensorPose& pose)
            {
                auto p=declare_parameter(prefix+".position",std::vector<double>(pose.position.begin(),pose.position.end()));
                auto q=declare_parameter(prefix+".quaternion_xyzw",std::vector<double>(pose.quaternion_xyzw.begin(),pose.quaternion_xyzw.end()));
                if(p.size()!=3||q.size()!=4)throw std::invalid_argument(prefix+": position needs 3 values, quaternion_xyzw needs 4");
                std::copy(p.begin(),p.end(),pose.position.begin());std::copy(q.begin(),q.end(),pose.quaternion_xyzw.begin());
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

            void Loaded(mjModel* m, mjData* d)
            {
                rig.Configure(m,d,rig_config);
                generation.fetch_add(1);
                last_imu = last_state = last_clock = -1;
                next_imu = 0;imu_dt = 0;
                sum_gyro.fill(0);sum_acc.fill(0);last_us = 0;
                tof_clock.Reset();
                imu_noise.Reset();
                int imu_site=mj_name2id(m,mjOBJ_SITE,"imu");
                if(imu_site<0)throw std::invalid_argument("Missing imu site");
                std::vector<geometry_msgs::msg::TransformStamped> frames;
                auto append=[&](const std::string& child,const SensorPose& p,const std::string& parent="base_link") {
                    geometry_msgs::msg::TransformStamped t;
                    t.header.stamp=Stamp(d->time);t.header.frame_id=parent;t.child_frame_id=child;
                    t.transform.translation.x=p.position[0];t.transform.translation.y=p.position[1];t.transform.translation.z=p.position[2];
                    t.transform.rotation.x=p.quaternion_xyzw[0];t.transform.rotation.y=p.quaternion_xyzw[1];
                    t.transform.rotation.z=p.quaternion_xyzw[2];t.transform.rotation.w=p.quaternion_xyzw[3];frames.push_back(t);
                };
                auto ip=rig.SiteExtrinsic(m,d,imu_site);append("imu_link",ip);
                mjtNum iq[4]={ip.quaternion_xyzw[3],ip.quaternion_xyzw[0],ip.quaternion_xyzw[1],ip.quaternion_xyzw[2]};
                mju_quat2Mat(imu_to_base.data(),iq);
                for(int i=0;i<3;++i)append(camera_frames[i],rig.CameraExtrinsic(d,i));
                append("tof_optical_frame",rig.SiteExtrinsic(m,d,mj_name2id(m,mjOBJ_SITE,rig_config.tof_site.c_str())));
                if(legacy_topics)append("camera_optical_frame",SensorPose{},camera_frames[0]);
                static_tf->sendTransform(frames);
                RCLCPP_INFO(get_logger(),"Sensor rig ready: stereo baseline %.4f m, mono + %dx%d ToF. Extrinsics on /tf_static.",
                            rig.StereoBaseline(),rig_config.tof_cols,rig_config.tof_rows);
            }

            void PublishTof(const TofFrame& f)
            {
                const std::string frame="tof_optical_frame";
                tof_range->publish(Image(frame,f.time,f.cols,f.rows,"32FC1",4*f.cols,f.ranges.data(),4*f.ranges.size()));
                tof_valid->publish(Image(frame,f.time,f.cols,f.rows,"mono8",f.cols,f.valid.data(),f.valid.size()));
                tof_info->publish(CameraInfo(frame,f.time,f.cols,f.rows,f.fx,f.fy,f.cx,f.cy));
                sensor_msgs::msg::PointCloud2 cloud;
                cloud.header.stamp=Stamp(f.time);cloud.header.frame_id=frame;cloud.width=f.cols;cloud.height=f.rows;
                cloud.is_bigendian=false;cloud.is_dense=std::all_of(f.valid.begin(),f.valid.end(),[](uint8_t v){return v!=0;});
                cloud.point_step=16;cloud.row_step=cloud.point_step*f.cols;cloud.data.resize(cloud.row_step*f.rows);
                const char* names[]={"x","y","z","range"};
                for(int j=0;j<4;++j) {
                    sensor_msgs::msg::PointField field;field.name=names[j];field.offset=4*j;
                    field.datatype=sensor_msgs::msg::PointField::FLOAT32;field.count=1;cloud.fields.push_back(field);
                }
                for(size_t q=0;q<f.points.size();++q) {
                    float point[4]={f.points[q][0],f.points[q][1],f.points[q][2],f.ranges[q]};
                    std::memcpy(cloud.data.data()+16*q,point,sizeof(point));
                }
                tof_points->publish(cloud);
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
                    imu_noise.Reset();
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
                if(tof_enabled && rig.Ready() && tof_clock.Due(d->time,tof_hz))
                {
                    auto tof = rig.SampleTof(m,d);
                    if(GetTofFault())ApplyTofFault(tof);
                    PublishTof(tof);
                }
                int b = rig.BaseBody(), gyro = mj_name2id(m, mjOBJ_SENSOR, "gyro"), acc =
                        mj_name2id(m, mjOBJ_SENSOR, "accel");
                if (b < 0 || gyro < 0 || acc < 0)return;
                const auto* gyro_sample = d->sensordata + m->sensor_adr[gyro];
                const auto* acc_sample = d->sensordata + m->sensor_adr[acc];
                double noisy_gyro[3], noisy_accel[3];
                imu_noise.Apply(gyro_sample, acc_sample, sample_dt, noisy_gyro, noisy_accel);
                for (int k = 0; k < 3; k++)
                {
                    sum_gyro[k] += noisy_gyro[k] * sample_dt;
                    sum_acc[k] += noisy_accel[k] * sample_dt;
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
                    mjtNum gb[3], ab[3];
                    mju_mulMatVec(gb, imu_to_base.data(), g, 3, 3);
                    mju_mulMatVec(ab, imu_to_base.data(), a, 3, 3);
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
                    if(publish_truth_tf) {
                        auto truth_transform=transform;truth_transform.child_frame_id="ground_truth_base_link";
                        tf->sendTransform(truth_transform);
                    }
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

            // Called only from the dedicated EGL camera thread while holding the
            // shared simulation mutex. The viewer UI loop never runs this.
            void RenderCameras(const mjModel* m, mjData* d)
            {
                if (!camera_enabled || !rig.Ready())return;
                const auto faults = GetSensorFaultState();
                int gen=generation.load();
                if(gen!=render_generation) {
                    renderer.Release();render_generation=gen;stereo_clock.Reset();mono_clock.Reset();
                }
                bool stereo_due=stereo_clock.Due(d->time,stereo_fps);
                bool mono_due=mono_clock.Due(d->time,mono_fps);
                for(int index=0;index<3;++index) {
                    if(!camera_on[index] || !(index==2?mono_due:stereo_due))continue;
                    CameraFrame f;
                    if(!renderer.Render(m,d,width,height,f,rig.CameraId(index)))continue;
                    ApplyCameraFault(f,faults.cameras[index]);
                    const auto& frame=camera_frames[index];
                    auto gray_image=Image(frame,f.time,f.width,f.height,"mono8",f.width,f.gray.data(),f.gray.size());
                    auto color_image=Image(frame,f.time,f.width,f.height,"rgb8",3*f.width,f.rgb.data(),f.rgb.size());
                    auto ci=CameraInfo(frame,f.time,f.width,f.height,f.fx,f.fy,f.cx,f.cy,index==1?-f.fx*rig.StereoBaseline():0);
                    cameras[index].gray->publish(gray_image);cameras[index].color->publish(color_image);cameras[index].info->publish(ci);
                    if(index==0&&legacy_topics) {
                        gray_image.header.frame_id=color_image.header.frame_id=ci.header.frame_id="camera_optical_frame";
                        gray->publish(gray_image);rgb->publish(color_image);info->publish(ci);
                        if(legacy_depth)depth->publish(Image("camera_optical_frame",f.time,f.width,f.height,"32FC1",
                                                           4*f.width,f.depth.data(),4*f.depth.size()));
                    }
                }
            }

            void ReleaseCamera() { renderer.Release(); }

        private:
            int width, height, axes[4], arm_button, mode_button;
            double sign[4], fps, imu_hz, deadzone;
            double stereo_fps=30,mono_fps=30,tof_hz=15;
            bool legacy_topics=true,legacy_depth=true,publish_truth_tf=false,tof_enabled=true;
            std::array<bool,3> camera_on{true,true,true};
            ImuNoiseConfig imu_noise_config;
            MemsImuNoise imu_noise;
            const std::array<std::string,3> camera_frames{"stereo_left_optical_frame","stereo_right_optical_frame","mono_optical_frame"};
            struct CameraPublishers {
                rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr gray,color;
                rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info;
            };
            std::array<CameraPublishers,3> cameras;
            RigConfig rig_config;
            SensorRig rig;
            SampleClock stereo_clock,mono_clock,tof_clock;
            std::array<mjtNum,9> imu_to_base{};
            rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr tof_range,tof_valid;
            rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr tof_info;
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr tof_points;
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
        std::atomic<std::recursive_mutex*> simulation_mutex{nullptr};
        std::atomic<const mjModel*> camera_model{nullptr};
        std::atomic<mjData*> camera_data{nullptr};
        std::atomic<bool> camera_stop{false};
        std::thread camera_thread;
#ifdef DRONE_ROS_INTEGRATION_TEST
        std::shared_ptr<RosProbe> probe;
        bool probe_passed = false;
#endif

        struct EglCameraContext
        {
            EGLDisplay display = EGL_NO_DISPLAY;
            EGLContext context = EGL_NO_CONTEXT;
        };

        bool MakeEglCameraContext(EglCameraContext& state)
        {
            auto query_devices = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(
                eglGetProcAddress("eglQueryDevicesEXT"));
            auto get_platform_display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
                eglGetProcAddress("eglGetPlatformDisplayEXT"));
            if (!query_devices || !get_platform_display) return false;
            EGLDeviceEXT devices[8];
            EGLint device_count = 0;
            if (!query_devices(8, devices, &device_count) || device_count <= 0) return false;
            int first = 0;
            if (const char* env = std::getenv("MUJOCO_EGL_DEVICE_ID"))
            {
                const int selected = std::atoi(env);
                if (selected >= 0 && selected < device_count) first = selected;
            }
            const EGLint attributes[] = {
                EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
                EGL_DEPTH_SIZE, 24, EGL_STENCIL_SIZE, 8, EGL_COLOR_BUFFER_TYPE, EGL_RGB_BUFFER,
                EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE
            };
            for (int i = first; i < device_count; ++i)
            {
                const EGLDisplay display = get_platform_display(EGL_PLATFORM_DEVICE_EXT, devices[i], nullptr);
                if (display == EGL_NO_DISPLAY) continue;
                if (!eglInitialize(display, nullptr, nullptr)) continue;
                EGLConfig config{};
                EGLint config_count = 0;
                if (!eglChooseConfig(display, attributes, &config, 1, &config_count) || config_count < 1) continue;
                if (!eglBindAPI(EGL_OPENGL_API)) continue;
                const EGLContext context = eglCreateContext(display, config, EGL_NO_CONTEXT, nullptr);
                if (context == EGL_NO_CONTEXT) continue;
                if (!eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, context))
                {
                    eglDestroyContext(display, context);
                    continue;
                }
                state.display = display;
                state.context = context;
                return true;
            }
            return false;
        }

        void DestroyEglCameraContext(EglCameraContext& state)
        {
            if (state.display == EGL_NO_DISPLAY) return;
            eglMakeCurrent(state.display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
            if (state.context != EGL_NO_CONTEXT) eglDestroyContext(state.display, state.context);
            // Do not eglTerminate: other EGL contexts in the process (tests, tools) may own the display.
            eglReleaseThread();
            state = {};
        }

        // The camera renderer must not depend on the viewer window refresh rate.
        // On Wayland/XWayland an occluded or non-visible window can be throttled
        // to ~1 Hz while physics continues; that used to drop /sensors/* to 1 Hz.
        void CameraLoop()
        {
            EglCameraContext egl;
            if (!MakeEglCameraContext(egl))
            {
                std::fprintf(stderr, "[drone] camera renderer: failed to create EGL context; camera topics disabled\n");
                return;
            }
            while (!camera_stop.load())
            {
                auto* mutex = simulation_mutex.load();
                if (!mutex)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    continue;
                }
                {
                    std::lock_guard<std::recursive_mutex> lock(*mutex);
                    const mjModel* m = camera_model.load();
                    mjData* d = camera_data.load();
                    if (m && d && bridge && rclcpp::ok())
                    {
                        try { bridge->RenderCameras(m, d); }
                        catch (const rclcpp::exceptions::RCLError&) { if (!rclcpp::ok()) break; }
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            if (bridge) bridge->ReleaseCamera();
            DestroyEglCameraContext(egl);
        }
    }

    void RuntimeSetSimulationMutex(std::recursive_mutex* mutex)
    {
        simulation_mutex.store(mutex);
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
        camera_stop.store(false);
        camera_thread = std::thread(CameraLoop);
    }
#ifdef DRONE_ROS_INTEGRATION_TEST
    bool RuntimeTestPassed() { return probe_passed; }
#endif
    bool RuntimeRunning() { return rclcpp::ok(); }

    void RuntimeStop()
    {
        camera_stop.store(true);
        if (camera_thread.joinable()) camera_thread.join();
        camera_model.store(nullptr);
        camera_data.store(nullptr);
        simulation_mutex.store(nullptr);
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

    void RuntimeModelLoaded(mjModel* m, mjData* d)
    {
        if (bridge)bridge->Loaded(m, d);
        camera_model.store(m);
        camera_data.store(d);
    }

    void AfterStep(const mjModel* m, mjData* d)
    {
        if (bridge && rclcpp::ok())
        {
            try { bridge->Observe(m, d); }
            catch (const rclcpp::exceptions::RCLError&) { if (rclcpp::ok())throw; }
        }
    }

    // Camera rendering now runs on the dedicated EGL camera thread.
    void RenderSensors(const mjModel*, mjData*, mjrContext*) {}
}
