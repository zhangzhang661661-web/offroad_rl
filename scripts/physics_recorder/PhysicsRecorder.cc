// Read-only instrumentation. Never writes forces, poses, or velocities.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/double.pb.h>
namespace offroad_test {
class PhysicsRecorder : public gz::sim::System,
 public gz::sim::ISystemConfigure, public gz::sim::ISystemConfigurePriority,
 public gz::sim::ISystemPreUpdate, public gz::sim::ISystemPostUpdate {
 std::array<gz::sim::Link,5> links;
 std::array<gz::sim::Joint,4> joints;
 std::array<gz::sim::Entity,5> collisions;
 std::array<double,5> masses{};
 std::array<double,4> tau{}, omegaBefore{};
 std::ofstream file;
 gz::transport::Node node;
 gz::transport::Node::Publisher clock;
 gz::math::Vector3d prevV, prevComV, normal, tangent;
 double mass=0, radius=0, width=0, previousTime=0;
 bool previous=false;
 public: gz::sim::System::PriorityType ConfigurePriority() override {return 100;}
 public: void Configure(const gz::sim::Entity &entity,
 const std::shared_ptr<const sdf::Element> &sdf,
 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
  gz::sim::Model model(entity);
  const double angle=sdf->Get<double>("slope_rad");
  normal={-std::sin(angle),0,std::cos(angle)}; tangent={std::cos(angle),0,std::sin(angle)};
  radius=sdf->Get<double>("radius"); width=sdf->Get<double>("width");
  const std::array<std::string,5> names{"chassis","fl","fr","rl","rr"};
  for(size_t i=0;i<5;++i) {
   links[i]=gz::sim::Link(model.LinkByName(ecm,names[i]));
   if(!links[i].Valid(ecm)) throw std::runtime_error("Missing link");
   links[i].EnableVelocityChecks(ecm);
   masses[i]=ecm.Component<gz::sim::components::Inertial>(links[i].Entity())->Data().MassMatrix().Mass();
   mass+=masses[i];
   collisions[i]=links[i].CollisionByName(ecm,names[i]+"_collision");
   if(!collisions[i]) throw std::runtime_error("Missing collision");
   ecm.CreateComponent(collisions[i],gz::sim::components::ContactSensorData());
   if(i) {
    joints[i-1]=gz::sim::Joint(model.JointByName(ecm,names[i]+"_joint"));
    joints[i-1].EnableVelocityCheck(ecm);
   }
  }
  file.open(sdf->Get<std::string>("csv"));
  if(!file) throw std::runtime_error("Cannot open recorder CSV");
  file<<std::setprecision(15);
  file<<"t,x,y,z,roll,pitch,yaw,vx_world,vy_world,vz_world,vx_body,vy_body,vz_body,wx_body,wy_body,wz_body,ax_world,ay_world,az_world,ax_body,com_v_long,com_a_long,chassis_contacts";
  for(size_t i=1;i<5;++i) for(const auto *s:{"omega","omega_before","tau","contacts","clearance","penetration","raw_fx","raw_fy","raw_fz","normal_N","traction_N"}) file<<","<<names[i]<<"_"<<s;
  file<<"\n";
  clock=node.Advertise<gz::msgs::Double>("/physics_test/time");
 }
 public: void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override {
  if(info.paused) return;
  // Priority 100: after the unchanged vehicle actuator's priority 0 PreUpdate.
  // Capture before Physics::Update clears JointForceCmd.
  for(size_t i=0;i<4;++i) {
   auto f=ecm.Component<gz::sim::components::JointForceCmd>(joints[i].Entity());
   tau[i]=f&&!f->Data().empty()?f->Data()[0]:std::numeric_limits<double>::quiet_NaN();
   auto w=joints[i].Velocity(ecm); omegaBefore[i]=w&&!w->empty()?(*w)[0]:0;
  }
 }
 public: void PostUpdate(const gz::sim::UpdateInfo &info,const gz::sim::EntityComponentManager &ecm) override {
  const double t=std::chrono::duration<double>(info.simTime).count();
  if(info.paused) {gz::msgs::Double msg;msg.set_data(t);clock.Publish(msg);return;}
  auto p=links[0].WorldPose(ecm); auto v=links[0].WorldLinearVelocity(ecm); auto w=links[0].WorldAngularVelocity(ecm);
  if(!p||!v||!w) throw std::runtime_error("Missing physical chassis state");
  gz::math::Vector3d comV;
  for(size_t i=0;i<5;++i) {
   auto lv=links[i].WorldLinearVelocity(ecm);
   if(!lv) throw std::runtime_error("Missing physical link velocity");
   comV+=*lv*masses[i]; // All local inertial origins coincide with link origins.
  }
  comV/=mass;
  const double dt=t-previousTime;
  const double nan=std::numeric_limits<double>::quiet_NaN();
  auto a=previous?(*v-prevV)/dt:gz::math::Vector3d(nan,nan,nan);
  auto ca=previous?(comV-prevComV)/dt:gz::math::Vector3d(nan,nan,nan);
  auto bv=p->Rot().RotateVectorReverse(*v), bw=p->Rot().RotateVectorReverse(*w), ba=p->Rot().RotateVectorReverse(a);
  auto e=p->Rot().Euler();
  file<<t<<","<<p->Pos().X()<<","<<p->Pos().Y()<<","<<p->Pos().Z()<<","<<e.X()<<","<<e.Y()<<","<<e.Z();
  for(auto vec:{*v,bv,bw,a}) file<<","<<vec.X()<<","<<vec.Y()<<","<<vec.Z();
  auto chassisContacts=ecm.Component<gz::sim::components::ContactSensorData>(collisions[0]);
  file<<","<<ba.X()<<","<<comV.Dot(tangent)<<","<<ca.Dot(tangent)<<","<<chassisContacts->Data().contact_size();
  for(size_t i=0;i<4;++i) {
   auto vel=joints[i].Velocity(ecm); auto wp=links[i+1].WorldPose(ecm);
   if(!vel||vel->empty()||!wp) throw std::runtime_error("Missing wheel state");
   const auto axis=wp->Rot().RotateVector(gz::math::Vector3d::UnitZ);
   const double dot=std::clamp(axis.Dot(normal),-1.0,1.0);
   const double clearance=wp->Pos().Dot(normal)-radius*std::sqrt(1-dot*dot)-width/2*std::abs(dot);
   const auto &contacts=ecm.Component<gz::sim::components::ContactSensorData>(collisions[i+1])->Data();
   double depth=0,load=0,traction=0; gz::math::Vector3d raw;
   for(const auto &c:contacts.contact()) {
    for(double d:c.depth()) depth=std::max(depth,d);
    for(const auto &cw:c.wrench()) {
     auto f=cw.body_1_wrench().force(); gz::math::Vector3d fv(f.x(),f.y(),f.z()); raw+=fv;
     // This Sim version may expose the engine pair ordering in the wrench.
     // For the sole plane-wheel contact, select the compressive force on the wheel.
     // Keep raw values too; validate the resulting force against COM momentum.
     if(fv.Dot(normal)<0) fv=-fv;
     load+=fv.Dot(normal); traction+=fv.Dot(tangent);
    }
   }
   file<<","<<(*vel)[0]<<","<<omegaBefore[i]<<","<<tau[i]<<","<<contacts.contact_size()<<","<<clearance<<","<<depth<<","<<raw.X()<<","<<raw.Y()<<","<<raw.Z()<<","<<load<<","<<traction;
  }
  file<<"\n"; file.flush();
  prevV=*v;prevComV=comV;previousTime=t;previous=true;
  gz::msgs::Double msg;msg.set_data(t);clock.Publish(msg);
 }
};
}
GZ_ADD_PLUGIN(offroad_test::PhysicsRecorder,gz::sim::System,gz::sim::ISystemConfigure,gz::sim::ISystemConfigurePriority,gz::sim::ISystemPreUpdate,gz::sim::ISystemPostUpdate)
