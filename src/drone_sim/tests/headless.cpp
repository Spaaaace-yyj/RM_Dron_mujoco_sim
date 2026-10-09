#include "drone_controller.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
int main(int argc,char** argv){
 if(argc!=2)return 2;
 char err[1024]{};mjModel* m=mj_loadXML(argv[1],nullptr,err,sizeof(err));
 if(!m){std::fprintf(stderr,"%s\n",err);return 2;}
 mjData* d=mj_makeData(m);if(!d)return 2;
 drone::ModelLoaded(m,d);mjcb_control=drone::Control;
 double wall=10;drone::SetClockForTests(wall);
 auto run=[&](double seconds,bool hb=false,bool joy=false){int n=int(seconds/m->opt.timestep);for(int i=0;i<n;i++){
   wall+=m->opt.timestep;drone::SetClockForTests(wall);
   if(hb){drone::Heartbeat(true,false,false,wall);drone::Setpoint sp;sp.position={0,.7f,-1.3f};sp.yaw=1.5707963f;drone::ReceiveSetpoint(sp,wall);}
   if(joy)drone::ReceiveJoy(0,0,0,9.81/24,wall);
   mj_step(m,d);for(int j=0;j<m->nq;j++)if(!std::isfinite(d->qpos[j]))std::exit(3);
 }mj_forward(m,d);};
 auto check=[&](const char* name,double x,double y,double z){double e=std::sqrt(std::pow(d->qpos[0]-x,2)+std::pow(d->qpos[1]-y,2)+std::pow(d->qpos[2]-z,2));std::printf("%s: (%.4f %.4f %.4f), error=%.6f m\n",name,d->qpos[0],d->qpos[1],d->qpos[2],e);if(e>.12)std::exit(4);};
 drone::Setpoint invalid;if(drone::ReceiveSetpoint(invalid,wall))return 13;invalid.position={0,0,INFINITY};if(drone::ReceiveSetpoint(invalid,wall))return 14;
 if(drone::RequestMode(drone::Mode::Offboard)||drone::RequestMode(drone::Mode::RC))return 5;
 if(!drone::SetArmed(true))return 6;
 run(10);check("PX4 takeoff/hover",0,0,1);
 run(1.2,true);if(!drone::RequestMode(drone::Mode::Offboard))return 7;
 run(10,true);check("NED offboard target",.7,0,1.3);
 int body=mj_name2id(m,mjOBJ_BODY,"drone");d->xfrc_applied[6*body]=2;run(.3,true);d->xfrc_applied[6*body]=0;run(8,true);check("PX4 disturbance recovery",.7,0,1.3);
 // Velocity-only NED input must move north (world +Y), not world +X.
 double before_y=d->qpos[1];
 for(int i=0;i<1000;i++){
   wall+=m->opt.timestep;drone::SetClockForTests(wall);drone::Heartbeat(false,true,false,wall);
   drone::Setpoint vs;vs.velocity={.3f,0,0};vs.yaw=1.5707963f;drone::ReceiveSetpoint(vs,wall);mj_step(m,d);
 }
 if(d->qpos[1]-before_y<.2)return 15;
 std::printf("velocity-only NED north displacement=%.4f m\n",d->qpos[1]-before_y);
 run(.7);if(drone::GetStatus().mode!=drone::Mode::Hold)return 8;
 drone::ReceiveJoy(0,0,0,0,wall);if(!drone::RequestMode(drone::Mode::RC))return 9;
 run(.1,false,true);run(.7);if(drone::GetStatus().mode!=drone::Mode::Hold)return 10;
 mj_resetData(m,d);run(.01);if(drone::GetStatus().armed)return 11;
 drone::SetTarget(0,0,1);drone::RequestMode(drone::Mode::Hold);drone::SetArmed(true);
 d->qpos[3]=std::cos(.1);d->qpos[4]=std::sin(.1);run(10);check("reset and tilt",0,0,1);
 drone::SetArmed(false);run(.004);for(int i=0;i<4;i++)if(d->ctrl[i]!=0)return 12;
 mjcb_control=nullptr;mj_deleteData(d);mj_deleteModel(m);drone::SetClockForTests(-1);return 0;
}
