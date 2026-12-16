#include "sensor_rig.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace drone {
namespace {
constexpr double pi = 3.14159265358979323846;
bool Descendant(const mjModel* m, int body, int root) {
  while (body > 0 && body != root) body = m->body_parentid[body];
  return body == root;
}
void CheckRigid(const mjModel* m, int body, int root) {
  if (!Descendant(m, body, root)) throw std::invalid_argument("Sensor must be on the base body or a rigid descendant");
  while (body != root) {
    if (m->body_jntnum[body]) throw std::invalid_argument("Sensor mount must not have moving joints");
    body = m->body_parentid[body];
  }
}
void CheckPose(const SensorPose& p) {
  for (double v : p.position) if (!std::isfinite(v)) throw std::invalid_argument("Non-finite sensor position");
  double norm = 0;
  for (double v : p.quaternion_xyzw) {
    if (!std::isfinite(v)) throw std::invalid_argument("Non-finite sensor quaternion");
    norm += v*v;
  }
  if (norm < 1e-12) throw std::invalid_argument("Zero sensor quaternion");
}
void LocalPose(const mjData* d, int base, int parent, const SensorPose& pose,
               bool camera, mjtNum* pos, mjtNum* quat) {
  mjtNum offset[3], world[3], qbase_inverse[4], qworld[4], qlocal[4];
  mju_mulMatVec(offset, d->xmat+9*base, pose.position.data(), 3, 3);
  for (int j=0; j<3; ++j) world[j] = d->xpos[3*base+j]+offset[j]-d->xpos[3*parent+j];
  mju_mulMatTVec(pos, d->xmat+9*parent, world, 3, 3);
  mjtNum qsensor[4] = {pose.quaternion_xyzw[3], pose.quaternion_xyzw[0],
                       pose.quaternion_xyzw[1], pose.quaternion_xyzw[2]};
  mju_normalize4(qsensor);
  if (camera) {
    // MuJoCo cameras look along -Z, with +Y up; ROS optical +Z forward, +Y down.
    mjtNum flip[4] = {0, 1, 0, 0}, qgl[4];
    mju_mulQuat(qgl, qsensor, flip); mju_copy4(qsensor, qgl);
  }
  mju_mulQuat(qworld, d->xquat+4*base, qsensor);
  qbase_inverse[0]=d->xquat[4*parent];
  for(int j=1;j<4;++j) qbase_inverse[j]=-d->xquat[4*parent+j];
  mju_mulQuat(qlocal, qbase_inverse, qworld); mju_copy4(quat, qlocal);
}
SensorPose RelativePose(const mjData* d, int base, const mjtNum* pos,
                        const mjtNum* mat, bool camera) {
  SensorPose result;
  mjtNum delta[3], qworld[4], inverse[4], qrelative[4];
  for (int j=0;j<3;++j) delta[j]=pos[j]-d->xpos[3*base+j];
  mju_mulMatTVec(result.position.data(),d->xmat+9*base,delta,3,3);
  mju_mat2Quat(qworld,mat);
  inverse[0]=d->xquat[4*base];
  for(int j=1;j<4;++j) inverse[j]=-d->xquat[4*base+j];
  mju_mulQuat(qrelative,inverse,qworld);
  if (camera) {
    mjtNum flip[4]={0,1,0,0}, qopt[4];
    mju_mulQuat(qopt,qrelative,flip);mju_copy4(qrelative,qopt);
  }
  result.quaternion_xyzw={qrelative[1],qrelative[2],qrelative[3],qrelative[0]};
  return result;
}
}

RigConfig RigConfig::Default() {
  RigConfig c;
  const std::array<double,4> front{-0.5,0.5,-0.5,0.5};
  const double s=std::sqrt(0.5);
  const std::array<double,4> down{s,-s,0,0};
  c.cameras[0]={"stereo_left",{{0.10,0.03,0},front},80};
  c.cameras[1]={"stereo_right",{{0.10,-0.03,0},front},80};
  c.cameras[2]={"mono",{{0,0,-0.045},down},80};
  c.tof_pose={{0.035,0,-0.045},down};
  return c;
}

bool SampleClock::Due(double time,double hz) {
  if (!std::isfinite(time)||!std::isfinite(hz)||hz<=0) throw std::invalid_argument("Invalid sampling time/rate");
  if (next_<0||time<last_-1e-9) next_=time;
  last_=time;
  if (time+1e-9<next_) return false;
  // Jump over missed deadlines in O(1); acquire one sample at the actual state.
  next_+=(std::floor(std::max(0.,(time+1e-9-next_)*hz))+1)/hz;
  return true;
}
void SampleClock::Reset() { next_=last_=-1; }

void SensorRig::Configure(mjModel* m,mjData* d,const RigConfig& c) {
  base_=-1;
  if (c.tof_rows<1||c.tof_rows>64||c.tof_cols<1||c.tof_cols>64)
    throw std::invalid_argument("ToF grid must be 1..64 in each dimension");
  for(double f:{c.tof_fov_x_deg,c.tof_fov_y_deg})
    if(!std::isfinite(f)||f<=0||f>=170) throw std::invalid_argument("ToF FoV must be between 0 and 170 degrees");
  if(!std::isfinite(c.tof_min_range)||!std::isfinite(c.tof_max_range)||c.tof_min_range<0||c.tof_max_range<=c.tof_min_range)
    throw std::invalid_argument("Invalid ToF range limits");
  int base=mj_name2id(m,mjOBJ_BODY,c.base_body.c_str());
  if(base<1) throw std::invalid_argument("Missing sensor base body: "+c.base_body);
  std::array<int,3> ids;
  for(int i=0;i<3;++i) {
    CheckPose(c.cameras[i].pose);
    if(!std::isfinite(c.cameras[i].fovy_deg)||c.cameras[i].fovy_deg<=0||c.cameras[i].fovy_deg>=170)
      throw std::invalid_argument("Camera vertical FoV must be between 0 and 170 degrees");
    ids[i]=mj_name2id(m,mjOBJ_CAMERA,c.cameras[i].name.c_str());
    if(ids[i]<0) throw std::invalid_argument("Missing rig camera: "+c.cameras[i].name);
    for(int j=0;j<i;++j) if(ids[i]==ids[j]) throw std::invalid_argument("Rig camera names must be distinct");
    CheckRigid(m,m->cam_bodyid[ids[i]],base);
    if(m->cam_mode[ids[i]]!=mjCAMLIGHT_FIXED) throw std::invalid_argument("Rig cameras must use fixed mode");
  }
  CheckPose(c.tof_pose);
  // The pair is a conventional, parallel, already rectified ideal pinhole stereo rig.
  mjtNum leftq[4]={c.cameras[0].pose.quaternion_xyzw[3],c.cameras[0].pose.quaternion_xyzw[0],
                   c.cameras[0].pose.quaternion_xyzw[1],c.cameras[0].pose.quaternion_xyzw[2]};
  mjtNum rightq[4]={c.cameras[1].pose.quaternion_xyzw[3],c.cameras[1].pose.quaternion_xyzw[0],
                    c.cameras[1].pose.quaternion_xyzw[1],c.cameras[1].pose.quaternion_xyzw[2]};
  mju_normalize4(leftq);mju_normalize4(rightq);
  double dot=0;for(int j=0;j<4;++j)dot+=leftq[j]*rightq[j];
  mjtNum lr[9],delta[3],baseline[3];mju_quat2Mat(lr,leftq);
  for(int j=0;j<3;++j)delta[j]=c.cameras[1].pose.position[j]-c.cameras[0].pose.position[j];
  mju_mulMatTVec(baseline,lr,delta,3,3);
  if(std::abs(dot)<1-1e-9||baseline[0]<=1e-6||std::abs(baseline[1])>1e-7||std::abs(baseline[2])>1e-7||
     std::abs(c.cameras[0].fovy_deg-c.cameras[1].fovy_deg)>1e-9)
    throw std::invalid_argument("Stereo cameras need equal orientation/FoV and a positive left-to-right optical-X baseline");
  int tof=mj_name2id(m,mjOBJ_SITE,c.tof_site.c_str());
  if(tof<0) throw std::invalid_argument("Missing ToF site: "+c.tof_site);
  CheckRigid(m,m->site_bodyid[tof],base);
  // Validate before mutating the model. No joint/IMU/control parameters change.
  std::vector<int> geoms;
  for(int i=0;i<m->ngeom;++i) {
    if(Descendant(m,m->geom_bodyid[i],base)) continue;
    if(!c.tof_include_visual_geoms&&!m->geom_contype[i]&&!m->geom_conaffinity[i]) continue;
    if(m->geom_type[i]==mjGEOM_SDF) throw std::invalid_argument("ToF does not support SDF geoms");
    geoms.push_back(i);
  }
  mj_forward(m,d);
  for(int i=0;i<3;++i) {
    LocalPose(d,base,m->cam_bodyid[ids[i]],c.cameras[i].pose,true,m->cam_pos+3*ids[i],m->cam_quat+4*ids[i]);
    m->cam_fovy[ids[i]]=c.cameras[i].fovy_deg;
  }
  LocalPose(d,base,m->site_bodyid[tof],c.tof_pose,false,m->site_pos+3*tof,m->site_quat+4*tof);
  // A zero-pose XML site may have been compiled as identical to its parent.
  // Disable that shortcut after overriding its actual pose.
  m->site_sameframe[tof]=0;
  mj_forward(m,d);
  config_=c;base_=base;tof_=tof;cameras_=ids;ray_geoms_=std::move(geoms);
  rays_.clear();
  for(int row=0;row<c.tof_rows;++row) for(int col=0;col<c.tof_cols;++col) {
    std::array<mjtNum,3> ray{(2.*(col+.5)/c.tof_cols-1)*std::tan(c.tof_fov_x_deg*pi/360),
                            (2.*(row+.5)/c.tof_rows-1)*std::tan(c.tof_fov_y_deg*pi/360),1};
    mju_normalize3(ray.data());rays_.push_back(ray);
  }
}

SensorPose SensorRig::CameraExtrinsic(const mjData* d,int i) const {
  if(!Ready()) throw std::logic_error("Sensor rig is not configured");
  int id=cameras_.at(i);return RelativePose(d,base_,d->cam_xpos+3*id,d->cam_xmat+9*id,true);
}
double SensorRig::StereoBaseline() const {
  const auto& a=config_.cameras[0].pose.position;const auto& b=config_.cameras[1].pose.position;
  return std::sqrt((a[0]-b[0])*(a[0]-b[0])+(a[1]-b[1])*(a[1]-b[1])+(a[2]-b[2])*(a[2]-b[2]));
}
SensorPose SensorRig::SiteExtrinsic(const mjModel* m,const mjData* d,int site) const {
  if(!Ready()||site<0||site>=m->nsite) throw std::logic_error("Invalid sensor site");
  CheckRigid(m,m->site_bodyid[site],base_);
  return RelativePose(d,base_,d->site_xpos+3*site,d->site_xmat+9*site,false);
}

TofFrame SensorRig::SampleTof(const mjModel* m,const mjData* d) const {
  if(!Ready()) throw std::logic_error("Sensor rig is not configured");
  TofFrame f;f.time=d->time;f.rows=config_.tof_rows;f.cols=config_.tof_cols;
  f.fx=f.cols/(2*std::tan(config_.tof_fov_x_deg*pi/360));
  f.fy=f.rows/(2*std::tan(config_.tof_fov_y_deg*pi/360));
  f.cx=(f.cols-1)*.5;f.cy=(f.rows-1)*.5;
  float nan=std::numeric_limits<float>::quiet_NaN();
  f.ranges.assign(rays_.size(),nan);f.valid.assign(rays_.size(),0);f.points.assign(rays_.size(),{nan,nan,nan});
  const mjtNum* origin=d->site_xpos+3*tof_;
  for(size_t q=0;q<rays_.size();++q) {
    mjtNum direction[3];mju_mulMatVec(direction,d->site_xmat+9*tof_,rays_[q].data(),3,3);
    mjtNum nearest=-1;
    // Per-geom raycast excludes the complete robot subtree, including rigid mounts.
    // mj_ray's bodyexclude alone excludes only one exact body in MuJoCo 3.3.7.
    for(int geom:ray_geoms_) {
      int mat=m->geom_matid[geom];
      if((mat<0&&m->geom_rgba[4*geom+3]==0)||(mat>=0&&m->mat_rgba[4*mat+3]==0)) continue;
      mjtNum hit;
      if(m->geom_type[geom]==mjGEOM_MESH) hit=mj_rayMesh(m,d,geom,origin,direction);
      else if(m->geom_type[geom]==mjGEOM_HFIELD) hit=mj_rayHfield(m,d,geom,origin,direction);
      else hit=mju_rayGeom(d->geom_xpos+3*geom,d->geom_xmat+9*geom,m->geom_size+3*geom,origin,direction,m->geom_type[geom]);
      if(hit>=0&&(nearest<0||hit<nearest)) nearest=hit;
    }
    // A below-minimum first return is invalid; do not see through it to a farther surface.
    if(nearest<config_.tof_min_range||nearest>config_.tof_max_range) continue;
    f.ranges[q]=float(nearest);f.valid[q]=255;
    for(int j=0;j<3;++j) f.points[q][j]=float(nearest*rays_[q][j]);
  }
  return f;
}
}  // namespace drone
