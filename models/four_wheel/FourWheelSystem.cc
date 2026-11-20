// Original Offroad RL stage-2 implementation. SI units throughout.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Joint.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/common/Console.hh>
namespace offroad {
class FourWheelSystem : public gz::sim::System,
 public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
 public gz::sim::ISystemPostUpdate, public gz::sim::ISystemReset {
 std::array<gz::sim::Joint,4> joints;
 gz::sim::Link chassis;
 gz::transport::Node node;
 gz::transport::Node::Publisher velocityPub, torquePub, commandPub, statePub;
 std::mutex mutex;
 std::array<double,8> commands{}, receivedAt{};
 double now=0, driveMax=0, brakeMax=0, epsilon=0, timeout=0;
 std::array<double,4> applied{};
 bool ready=false;
 void Command(const gz::msgs::Double &msg, size_t index) {
  if (!std::isfinite(msg.data())) return;
  std::lock_guard<std::mutex> lock(mutex);
  commands[index]=index<4?std::clamp(msg.data(),-driveMax,driveMax):std::clamp(msg.data(),0.0,brakeMax);
  receivedAt[index]=now;
 }
 public: void Configure(const gz::sim::Entity &entity,
 const std::shared_ptr<const sdf::Element> &sdf,
 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
  driveMax=sdf->Get<double>("max_drive_nm"); brakeMax=sdf->Get<double>("max_brake_nm");
  epsilon=sdf->Get<double>("brake_regularization_rad_s"); timeout=sdf->Get<double>("command_timeout_sim_s");
  if (!(driveMax>0 && brakeMax>0 && epsilon>0 && timeout>0)) throw std::runtime_error("Invalid actuator parameters");
  gz::sim::Model model(entity); chassis=gz::sim::Link(model.LinkByName(ecm,"chassis"));
  if (!chassis.Valid(ecm)) throw std::runtime_error("Missing chassis");
  chassis.EnableVelocityChecks(ecm);
  const std::array<std::string,4> names{"fl","fr","rl","rr"};
  for(size_t i=0;i<4;++i) {
   joints[i]=gz::sim::Joint(model.JointByName(ecm,names[i]+"_joint"));
   if (!joints[i].Valid(ecm)) throw std::runtime_error("Missing wheel joint");
   joints[i].EnableVelocityCheck(ecm);
   for(size_t mode=0;mode<2;++mode) {
    size_t index=i+4*mode;
    std::function<void(const gz::msgs::Double&)> callback=[this,index](const gz::msgs::Double &m){Command(m,index);};
    if (!node.Subscribe("/four_wheel/"+names[i]+(mode?"/brake_nm":"/drive_nm"),callback)) throw std::runtime_error("Subscribe failed");
   }
  }
  velocityPub=node.Advertise<gz::msgs::Twist>("/four_wheel/body_twist");
  torquePub=node.Advertise<gz::msgs::Double_V>("/four_wheel/applied_nm");
  commandPub=node.Advertise<gz::msgs::Double_V>("/four_wheel/accepted_commands");
  statePub=node.Advertise<gz::msgs::Float_V>("/four_wheel/applied_state");
  ready=true; gzmsg << "FourWheelSystem ready: 4 torque joints, 8 command subscriptions; no velocity actuation\n";
 }
 public: void Reset(const gz::sim::UpdateInfo &,gz::sim::EntityComponentManager &ecm) override {
  std::lock_guard<std::mutex> lock(mutex); commands.fill(0); receivedAt.fill(0); applied.fill(0); now=0;
  for(auto &joint:joints) joint.SetForce(ecm,{0});
 }
 public: void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override {
  if(!ready) return;
  std::lock_guard<std::mutex> lock(mutex);
  now=std::chrono::duration<double>(info.simTime).count();
  if(info.paused) return;
  for(size_t i=0;i<4;++i) {
   auto velocity=joints[i].Velocity(ecm);
   const double omega=velocity && !velocity->empty()?(*velocity)[0]:0.0;
   double drive=now-receivedAt[i]<=timeout?commands[i]:0;
   double brake=now-receivedAt[i+4]<=timeout?commands[i+4]:0;
   // Smooth dissipative brake: tau_b*omega <= 0. No static parking lock.
   applied[i]=drive-brake*std::tanh(omega/epsilon);
   joints[i].SetForce(ecm,{applied[i]});
  }
 }
 public: void PostUpdate(const gz::sim::UpdateInfo &info,const gz::sim::EntityComponentManager &ecm) override {
  if(!ready) return;
  auto linear=chassis.WorldLinearVelocity(ecm); auto angular=chassis.WorldAngularVelocity(ecm); auto pose=chassis.WorldPose(ecm);
  // Never fabricate zero velocity when the physics state is unavailable.
  if(linear && angular && pose) {
   const auto v=pose->Rot().RotateVectorReverse(*linear), w=pose->Rot().RotateVectorReverse(*angular);
   gz::msgs::Twist msg;
   const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
   msg.mutable_header()->mutable_stamp()->set_sec(ns/1000000000);
   msg.mutable_header()->mutable_stamp()->set_nsec(ns%1000000000);
   auto data=msg.mutable_header()->add_data(); data->set_key("frame_id"); data->add_value("four_wheel/chassis");
   msg.mutable_linear()->set_x(v.X()); msg.mutable_linear()->set_y(v.Y()); msg.mutable_linear()->set_z(v.Z());
   msg.mutable_angular()->set_x(w.X()); msg.mutable_angular()->set_y(w.Y()); msg.mutable_angular()->set_z(w.Z()); velocityPub.Publish(msg);
  }
  gz::msgs::Double_V torques, accepted;
  {std::lock_guard<std::mutex> lock(mutex); for(double x:applied) torques.add_data(x); for(double x:commands) accepted.add_data(x);}
  torquePub.Publish(torques); commandPub.Publish(accepted);
  // Observation only: last applied torques and current joint velocities.
  // Float_V has a Header; the legacy Double_V feedback remains available.
  gz::msgs::Float_V state;
  const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
  state.mutable_header()->mutable_stamp()->set_sec(ns/1000000000);
  state.mutable_header()->mutable_stamp()->set_nsec(ns%1000000000);
  for(double value:torques.data()) state.add_data(value);
  for(const auto &joint:joints) {
   const auto velocity=joint.Velocity(ecm);
   if(!velocity || velocity->empty()) return;
   state.add_data((*velocity)[0]);
  }
  statePub.Publish(state);
 }
};
}
GZ_ADD_PLUGIN(offroad::FourWheelSystem,gz::sim::System,gz::sim::ISystemConfigure,gz::sim::ISystemPreUpdate,gz::sim::ISystemPostUpdate,gz::sim::ISystemReset)
