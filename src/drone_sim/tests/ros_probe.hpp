#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <chrono>
#include <cmath>
#include <vector>
#include <set>
class RosProbe: public rclcpp::Node {
 public:
  RosProbe():Node("ros_probe",rclcpp::NodeOptions().use_intra_process_comms(true)),start(std::chrono::steady_clock::now()){
    auto q=rclcpp::SensorDataQoS().keep_last(5);
    Subscribe<px4_msgs::msg::SensorCombined>("/fmu/out/sensor_combined",q,[this](const auto& m){if(m.gyro_integral_dt>0&&std::isfinite(m.accelerometer_m_s2[2]))sensor_ok=true;});
    Subscribe<sensor_msgs::msg::Imu>("/imu/data",q,[this](const auto& m){if(m.header.frame_id=="imu_link"&&m.orientation_covariance[0]==-1)imu_ok=true;});
    const char* topics[]={"/camera/rgb/image_raw","/camera/gray/image_raw","/camera/depth/image_raw"};
    const char* enc[]={"rgb8","mono8","32FC1"};const int bytes[]={3,1,4};
    for(int i=0;i<3;i++)Subscribe<sensor_msgs::msg::Image>(topics[i],q,[this,i,enc,bytes](const auto& m){if(m.encoding==enc[i]&&m.width>0&&m.step==m.width*bytes[i]&&m.data.size()==m.height*m.step&&m.header.frame_id=="camera_optical_frame")image_ok[i]=true;});
    Subscribe<sensor_msgs::msg::CameraInfo>("/camera/camera_info",q,[this](const auto& m){if(m.k[0]>0&&m.k[4]>0&&m.width>0)info_ok=true;});
    const char* rig_topics[]={"/sensors/stereo/left/image_raw","/sensors/stereo/right/image_raw","/sensors/mono/image_raw"};
    const char* rig_frames[]={"stereo_left_optical_frame","stereo_right_optical_frame","mono_optical_frame"};
    for(int i=0;i<3;++i)Subscribe<sensor_msgs::msg::Image>(rig_topics[i],q,[this,i,rig_frames](const auto& m){
      if(m.encoding=="mono8"&&m.header.frame_id==rig_frames[i]&&m.data.size()==m.width*m.height) {
        rig_images[i]=true;
        if(i<2){auto t=int64_t(m.header.stamp.sec)*1000000000+m.header.stamp.nanosec;rig_stamps[i].insert(t);
          if(rig_stamps[1-i].count(t))rig_sync=true;if(rig_stamps[i].size()>128)rig_stamps[i].erase(rig_stamps[i].begin());}
      }});
    Subscribe<sensor_msgs::msg::CameraInfo>("/sensors/stereo/right/camera_info",q,[this](const auto& m){if(m.header.frame_id=="stereo_right_optical_frame"&&m.p[3]<0&&m.k[0]>0)rig_projection=true;});
    Subscribe<sensor_msgs::msg::Image>("/sensors/tof/range",q,[this](const auto& m){if(m.width==8&&m.height==8&&m.step==32&&m.data.size()==256&&m.encoding=="32FC1"&&m.header.frame_id=="tof_optical_frame")tof_image=true;});
    Subscribe<sensor_msgs::msg::PointCloud2>("/sensors/tof/points",q,[this](const auto& m){if(m.width==8&&m.height==8&&m.point_step==16&&m.data.size()==1024&&m.header.frame_id=="tof_optical_frame")tof_cloud=true;});
    auto tq=rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local();
    Subscribe<tf2_msgs::msg::TFMessage>("/tf_static",tq,[this](const auto& m){
      for(const auto& t:m.transforms)if(t.header.frame_id=="base_link")rig_tf_frames.insert(t.child_frame_id);
      rig_tf=rig_tf_frames.count("imu_link")&&rig_tf_frames.count("stereo_left_optical_frame")&&rig_tf_frames.count("stereo_right_optical_frame")&&rig_tf_frames.count("mono_optical_frame")&&rig_tf_frames.count("tof_optical_frame");});
    Subscribe<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status",q,[this](const auto& m){last_status=m;have_status=true;
      if(m.nav_state==px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_STAB)rc_ok=true;
      if(m.nav_state==px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_STAB&&m.arming_state==2)rc_armed_ok=true;
      if(m.nav_state==14)offboard_ok=true;if(m.arming_state==2&&m.nav_state==14)armed_ok=true;if(Elapsed()>10&&m.nav_state==2&&armed_ok)timeout_ok=true;});
    Subscribe<px4_msgs::msg::VehicleCommandAck>("/fmu/out/vehicle_command_ack",q,[this](const auto& m){if(m.result==0)ack_ok=true;if(m.command==400&&m.result==2&&Elapsed()<1)rc_gate_ok=true;});
    joy=create_publisher<sensor_msgs::msg::Joy>("/joy",q);
    hb=create_publisher<px4_msgs::msg::OffboardControlMode>("/fmu/in/offboard_control_mode",q);
    sp=create_publisher<px4_msgs::msg::TrajectorySetpoint>("/fmu/in/trajectory_setpoint",q);
    cmd=create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command",q);
    timer=create_wall_timer(std::chrono::milliseconds(50),[this]{Tick();});
  }
  template<class M,class F>void Subscribe(const char* topic,const rclcpp::QoS& q,F f){
    rclcpp::SubscriptionOptions options;
    // Humble IPC supports volatile durability only; latched static TF uses DDS.
    if(q.get_rmw_qos_profile().durability!=RMW_QOS_POLICY_DURABILITY_VOLATILE)
      options.use_intra_process_comm=rclcpp::IntraProcessSetting::Disable;
    subs.push_back(create_subscription<M>(topic,q,[f](typename M::ConstSharedPtr m){f(*m);},options));
  }
  double Elapsed()const{return std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();}
  bool Passed()const{return sensor_ok&&imu_ok&&info_ok&&image_ok[0]&&image_ok[1]&&image_ok[2]&&offboard_ok&&armed_ok&&ack_ok&&timeout_ok&&rc_ok&&rc_gate_ok&&rc_armed_ok&&rig_images[0]&&rig_images[1]&&rig_images[2]&&rig_sync&&rig_projection&&tof_image&&tof_cloud&&rig_tf;}
  void Report()const{std::printf("ROS intra-process: sensor=%d imu=%d images=%d%d%d info=%d RC=%d RC_high_throttle_gate=%d RC_arm=%d offboard=%d armed=%d ack=%d timeout=%d\n",sensor_ok,imu_ok,image_ok[0],image_ok[1],image_ok[2],info_ok,rc_ok,rc_gate_ok,rc_armed_ok,offboard_ok,armed_ok,ack_ok,timeout_ok);std::printf("rig images=%d%d%d sync=%d projection=%d ToF=%d/%d TF=%d\n",rig_images[0],rig_images[1],rig_images[2],rig_sync,rig_projection,tof_image,tof_cloud,rig_tf);}
 private:
  bool rig_images[3]{},rig_sync=false,rig_projection=false,tof_image=false,tof_cloud=false,rig_tf=false;
  std::set<int64_t>rig_stamps[2];std::set<std::string>rig_tf_frames;
  void Command(int code,float p1,float p2=0){px4_msgs::msg::VehicleCommand c;c.command=code;c.param1=p1;c.param2=p2;c.target_system=c.target_component=c.source_system=c.source_component=1;cmd->publish(c);}
  void Tick(){double t=Elapsed();if(t<1.5){sensor_msgs::msg::Joy j;j.axes={0,0,(t>=.45&&t<.8)?1.f:-1.f,0};joy->publish(j);
      if(t>.3&&!rc_requested){rc_requested=true;Command(176,1,7);}
      if(t>.65&&!high_arm_requested){high_arm_requested=true;Command(400,1);}
      if(t>1.0&&!low_arm_requested){low_arm_requested=true;Command(400,1);}
      if(t>1.2&&!disarm_requested){disarm_requested=true;Command(400,0);}}
    if(t<9){px4_msgs::msg::OffboardControlMode h;h.position=true;hb->publish(h);px4_msgs::msg::TrajectorySetpoint s;s.position={0,0,-1.5};s.velocity={NAN,NAN,NAN};s.acceleration={NAN,NAN,NAN};s.yaw=1.5707963f;sp->publish(s);
    if(t>1.6&&have_status&&t-last_cmd>.3){last_cmd=t;if(last_status.nav_state!=14)Command(176,1,6);else if(last_status.arming_state!=2)Command(400,1);}}
  }
  std::chrono::steady_clock::time_point start;double last_cmd=0;
  bool sensor_ok=false,imu_ok=false,image_ok[3]{},info_ok=false,offboard_ok=false,armed_ok=false,ack_ok=false,timeout_ok=false,have_status=false;
  bool rc_ok=false,rc_gate_ok=false,rc_armed_ok=false,rc_requested=false,high_arm_requested=false,low_arm_requested=false,disarm_requested=false;
  px4_msgs::msg::VehicleStatus last_status{};
  std::vector<rclcpp::SubscriptionBase::SharedPtr>subs;rclcpp::TimerBase::SharedPtr timer;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr hb;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr sp;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr cmd;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy;
};
