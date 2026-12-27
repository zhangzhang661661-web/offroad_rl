// 四轮车辆插件：接收轮端扭矩指令，向Gazebo关节施加力矩，并发布车辆物理状态。
// 数据流：Python发送指令 -> Command保存 -> PreUpdate施加力矩 ->
//         Gazebo物理引擎计算运动 -> PostUpdate读取并发布结果。
// 本插件不直接设置车辆速度或位姿。单位：m、s、rad、N·m、rad/s。
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/common/Console.hh>

namespace offroad {
// Gazebo在不同阶段调用下面四个函数：
// Configure：加载插件时初始化；Reset：重置仿真时清理控制状态；
// PreUpdate：物理更新前施加力矩；PostUpdate：物理更新后读取状态。
class FourWheelSystem : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate, public gz::sim::ISystemReset {
    // std::array是固定长度数组；所有四轮数组都按fl、fr、rl、rr排列。
    // fl/fr/rl/rr分别是左前、右前、左后、右后。
    std::array<gz::sim::Joint,4> joints;
    gz::sim::Link chassis;  // 车身链接，用于读取物理速度和位姿。
    gz::transport::Node node;  // Gazebo通信节点，负责订阅和发布消息。
    gz::transport::Node::Publisher velocityPub, torquePub, commandPub, statePub;
    gz::transport::Node::Publisher posePub, contactPub;
    // 每个车轮可能有多个碰撞体，所以数组的每一项又是一个vector列表。
    std::array<std::vector<gz::sim::Entity>,4> wheelCollisions;
    // 通信回调和仿真更新可能在不同线程运行；mutex保护共享的控制数据。
    std::mutex mutex;
    // commands[0..3]：四轮驱动扭矩；commands[4..7]：四轮制动扭矩。
    // receivedAt保存各条指令收到时记录的仿真时间，不是电脑的实际时间。
    std::array<double,8> commands{}, receivedAt{};
    // now：当前记录的仿真秒数；driveMax/brakeMax：单轮扭矩限值；
    // epsilon：制动低速平滑参数；timeout：指令允许保持的仿真时长。
    double now=0, driveMax=0, brakeMax=0, epsilon=0, timeout=0;
    // applied是最近一次向关节写入的合成力矩，不是测量得到的轮地接触力。
    std::array<double,4> applied{};
    bool ready=false;

    // 每次收到某个drive_nm或brake_nm话题的消息时，通信回调调用此函数。
    // &表示引用；const表示这里不修改传入的消息。
    void Command(const gz::msgs::Double &msg, size_t index) {
        // 拒绝NaN、无穷大；lock_guard在离开函数时自动释放互斥锁。
        if (!std::isfinite(msg.data())) return;
        std::lock_guard<std::mutex> lock(mutex);
        // clamp负责限幅。插件允许正负驱动扭矩；制动指令只能是非负大小。
        // 这里的负驱动力矩与制动不是同一种接口；归一化动作到二者的映射在Python中处理。
        commands[index]=index<4?std::clamp(msg.data(),-driveMax,driveMax):std::clamp(msg.data(),0.0,brakeMax);
        // now由PreUpdate更新，因此这里记录的是最近一次更新的仿真时间。
        receivedAt[index]=now;
    }

    // 判断一个碰撞体是否属于指定地面模型。
    // Entity是Gazebo实体编号；ecm管理各实体的组件，例如名称、父实体、接触数据。
    // 从碰撞体沿父级向上查找：collision -> link -> model，直到找到ground或没有父级。
    bool IsGroundCollision(gz::sim::Entity collision, gz::sim::Entity ground,
                           const gz::sim::EntityComponentManager &ecm) const {
        while (collision != gz::sim::kNullEntity) {
            if (collision == ground) return true;
            const auto *parent = ecm.Component<gz::sim::components::ParentEntity>(collision);
            if (!parent) break;
            collision = parent->Data();
        }
        return false;
    }

public:
    // sdf是model.sdf中这个插件的配置，不是整个场景文件。
    void Configure(const gz::sim::Entity &entity,
        const std::shared_ptr<const sdf::Element> &sdf,
        gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
        // 读取执行器参数；非法参数或缺少必要车体/关节时，抛出错误停止初始化。
        driveMax=sdf->Get<double>("max_drive_nm"); brakeMax=sdf->Get<double>("max_brake_nm");
        epsilon=sdf->Get<double>("brake_regularization_rad_s"); timeout=sdf->Get<double>("command_timeout_sim_s");
        if (!(driveMax>0 && brakeMax>0 && epsilon>0 && timeout>0)) throw std::runtime_error("Invalid actuator parameters");
        gz::sim::Model model(entity); chassis=gz::sim::Link(model.LinkByName(ecm,"chassis"));
        if (!chassis.Valid(ecm)) throw std::runtime_error("Missing chassis");
        // 启用速度状态读取；这一步不会给车身设置速度。
        chassis.EnableVelocityChecks(ecm);
        const std::array<std::string,4> names{"fl","fr","rl","rr"};
        for(size_t i=0;i<4;++i) {
            joints[i]=gz::sim::Joint(model.JointByName(ecm,names[i]+"_joint"));
            if (!joints[i].Valid(ecm)) throw std::runtime_error("Missing wheel joint");
            joints[i].EnableVelocityCheck(ecm);

            // 通过车轮关节的child link找到车轮，再取得它的碰撞体。
            // ContactSensorData组件用于让物理系统提供接触记录，不会改变碰撞几何。
            // 创建组件本身不代表已经收到有效接触数据。
            const auto childName = joints[i].ChildLinkName(ecm);
            if (childName) {
                gz::sim::Link wheel(model.LinkByName(ecm, *childName));
                if (wheel.Valid(ecm)) {
                    wheelCollisions[i] = wheel.Collisions(ecm);
                    for (const auto collision : wheelCollisions[i]) {
                        if (!ecm.Component<gz::sim::components::ContactSensorData>(collision)) {
                            ecm.CreateComponent(collision, gz::sim::components::ContactSensorData());
                        }
                    }
                }
            }
            if (wheelCollisions[i].empty())
                gzwarn << "No wheel collision found for " << names[i] << "; contact unknown\n";

            for(size_t mode=0;mode<2;++mode) {
                // mode=0订阅驱动，mode=1订阅制动；每轮两个话题，共八个。
                size_t index=i+4*mode;
                // [this,index]让回调知道当前插件对象，以及本话题对应的指令下标。
                std::function<void(const gz::msgs::Double&)> callback=[this,index](const gz::msgs::Double &m){Command(m,index);};
                if (!node.Subscribe("/four_wheel/"+names[i]+(mode?"/brake_nm":"/drive_nm"),callback)) throw std::runtime_error("Subscribe failed");
            }
        }
        // 发布话题的内容：
        // body_twist：车身坐标系线速度、角速度；applied_nm：四轮合成关节力矩指令；
        // accepted_commands：限幅后保存的八条指令，超时后该缓存仍可保留旧值；
        // applied_state：[四轮合成力矩指令，四轮实际关节角速度]，共八个数。
        velocityPub=node.Advertise<gz::msgs::Twist>("/four_wheel/body_twist");
        torquePub=node.Advertise<gz::msgs::Double_V>("/four_wheel/applied_nm");
        commandPub=node.Advertise<gz::msgs::Double_V>("/four_wheel/accepted_commands");
        statePub=node.Advertise<gz::msgs::Float_V>("/four_wheel/applied_state");
        // Float_V是带消息头的浮点数组；位姿和接触消息在发布时写入仿真时间戳。
        posePub=node.Advertise<gz::msgs::Float_V>("/four_wheel/body_pose");
        contactPub=node.Advertise<gz::msgs::Float_V>("/four_wheel/wheel_contact");
        ready=true; gzmsg << "FourWheelSystem ready: 4 torque joints, 8 command subscriptions; no velocity actuation\n";
    }

    void Reset(const gz::sim::UpdateInfo &,gz::sim::EntityComponentManager &ecm) override {
        // 清空控制缓存、接收时间和合成力矩，再向四个关节写入零力矩。
        // 此处没有主动清空ContactSensorData；接触数据的重置有效性仍需专项验证。
        std::lock_guard<std::mutex> lock(mutex); commands.fill(0); receivedAt.fill(0); applied.fill(0); now=0;
        for(auto &joint:joints) joint.SetForce(ecm,{0});
    }

    void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override {
        if(!ready) return;
        std::lock_guard<std::mutex> lock(mutex);
        now=std::chrono::duration<double>(info.simTime).count();
        // 暂停时不重新施加力矩；指令超时依据仿真时间判断。
        if(info.paused) return;
        for(size_t i=0;i<4;++i) {
            auto velocity=joints[i].Velocity(ecm);
            // 单轴车轮关节取第一个角速度；此处读不到时暂按0计算制动力矩。
            const double omega=velocity && !velocity->empty()?(*velocity)[0]:0.0;
            // 驱动和制动各自检查是否超时；超时按0执行，但不改写commands缓存。
            // 所以外部程序需要定期刷新指令，不能只发送一次。
            double drive=now-receivedAt[i]<=timeout?commands[i]:0;
            double brake=now-receivedAt[i+4]<=timeout?commands[i+4]:0;
            // 合成力矩 = 驱动 - 制动大小*tanh(轮速/epsilon)。
            // 正转时制动力矩为负，反转时为正，总是反对旋转；tanh让过零变化平滑。
            // 轮速为0时制动力矩也为0，因此这不是静态驻车锁止。
            applied[i]=drive-brake*std::tanh(omega/epsilon);
            // 将力矩交给物理引擎，速度和位置由物理引擎计算，不在这里指定。
            joints[i].SetForce(ecm,{applied[i]});
        }
    }

    void PostUpdate(const gz::sim::UpdateInfo &info,const gz::sim::EntityComponentManager &ecm) override {
        if(!ready) return;
        // 以下World...接口读取Gazebo车身物理状态，返回值可能不可用。
        auto linear=chassis.WorldLinearVelocity(ecm); auto angular=chassis.WorldAngularVelocity(ecm); auto pose=chassis.WorldPose(ecm);
        // 状态不全时不发布速度，避免用人为的0冒充实际测量。
        if(linear && angular && pose) {
            // 世界坐标系速度 -> 车身坐标系速度；只转换表达坐标，不改变实际运动。
            // 因而body_twist.linear.x是沿车头方向的实际纵向速度，单位m/s。
            const auto v=pose->Rot().RotateVectorReverse(*linear), w=pose->Rot().RotateVectorReverse(*angular);
            gz::msgs::Twist msg;
            // 时间戳拆成整秒sec和剩余纳秒nsec；1秒=10^9纳秒。
            // mutable_*是消息接口，用于填写相应字段；Publish才把消息发出去。
            const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
            msg.mutable_header()->mutable_stamp()->set_sec(ns/1000000000);
            msg.mutable_header()->mutable_stamp()->set_nsec(ns%1000000000);
            auto data=msg.mutable_header()->add_data(); data->set_key("frame_id"); data->add_value("four_wheel/chassis");
            msg.mutable_linear()->set_x(v.X()); msg.mutable_linear()->set_y(v.Y()); msg.mutable_linear()->set_z(v.Z());
            msg.mutable_angular()->set_x(w.X()); msg.mutable_angular()->set_y(w.Y()); msg.mutable_angular()->set_z(w.Z()); velocityPub.Publish(msg);
        }
        gz::msgs::Double_V torques, accepted;
        // 加锁复制控制数据后再发布，缩短占用锁的时间。
        {std::lock_guard<std::mutex> lock(mutex); for(double x:applied) torques.add_data(x); for(double x:commands) accepted.add_data(x);}
        torquePub.Publish(torques); commandPub.Publish(accepted);

        const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();

        // 世界坐标系下的车身位姿：[x,y,z,roll,pitch,yaw]。
        // 位置单位m，横滚/俯仰/偏航角单位rad；车身俯仰角不等于道路坡角。
        if (pose) {
            gz::msgs::Float_V bodyPose;
            bodyPose.mutable_header()->mutable_stamp()->set_sec(ns/1000000000);
            bodyPose.mutable_header()->mutable_stamp()->set_nsec(ns%1000000000);
            bodyPose.add_data(pose->Pos().X());
            bodyPose.add_data(pose->Pos().Y());
            bodyPose.add_data(pose->Pos().Z());
            bodyPose.add_data(pose->Rot().Roll());
            bodyPose.add_data(pose->Rot().Pitch());
            bodyPose.add_data(pose->Rot().Yaw());
            posePub.Publish(bodyPose);
        }

        // 只将名为ground的模型及其子实体视为地面，其他物体的碰撞不计为轮地接触。
        // 当前接触判定的含义（不是距离测量）：
        //  1：记录中找到轮地接触；0：没有报告轮地接触；-1：条件不足或数据未知。
        // 空记录不能证明车轮真实离地，也不能证明接触数据已在本步有效更新。
        const auto ground = ecm.EntityByComponents(gz::sim::components::Model(),
                                                    gz::sim::components::Name("ground"));
        gz::msgs::Float_V wheelContact;
        wheelContact.mutable_header()->mutable_stamp()->set_sec(ns/1000000000);
        wheelContact.mutable_header()->mutable_stamp()->set_nsec(ns%1000000000);
        for (size_t i=0; i<4; ++i) {
            int contact = -1;
            // 暂停、仿真初始时刻、非正向时间步、找不到地面或车轮碰撞体时保留-1。
            if (!info.paused && ns > 0 && info.dt > std::chrono::steady_clock::duration::zero() &&
                ground != gz::sim::kNullEntity && !wheelCollisions[i].empty()) {
                bool missingData = false;
                bool touchesGround = false;
                for (const auto collision : wheelCollisions[i]) {
                    // auto自动推导类型；这里contacts是组件指针，使用前先检查是否为空。
                    const auto *contacts = ecm.Component<gz::sim::components::ContactSensorData>(collision);
                    if (!contacts) {
                        missingData = true;
                        continue;
                    }
                    for (const auto &c : contacts->Data().contact()) {
                        // 一条接触记录包含两个碰撞体，先确认其中哪个是本车轮。
                        gz::sim::Entity other = gz::sim::kNullEntity;
                        if (c.collision1().id() == collision) other = c.collision2().id();
                        else if (c.collision2().id() == collision) other = c.collision1().id();
                        else { missingData = true; continue; }
                        if (other == gz::sim::kNullEntity) { missingData = true; continue; }
                        // 再检查另一碰撞体是否属于ground模型。
                        if (IsGroundCollision(other, ground, ecm)) touchesGround = true;
                    }
                }
                // 只要找到轮地接触就记1；没找到且没有发现缺失项才记0，否则保留-1。
                // 注意：存在组件但接触列表为空时，当前逻辑仍会记0。
                if (touchesGround) contact = 1;
                else if (!missingData) contact = 0;
            }
            wheelContact.add_data(contact);
        }
        contactPub.Publish(wheelContact);

        // 带时间戳的反馈：[tau_fl,tau_fr,tau_rl,tau_rr,omega_fl,omega_fr,omega_rl,omega_rr]。
        // tau来自最近写入的关节力矩指令（N·m）；omega来自实际关节状态（rad/s）。
        // 这不是轮胎接触力测量，也不是根据车速v/r反算轮速。
        gz::msgs::Float_V state;
        state.mutable_header()->mutable_stamp()->set_sec(ns/1000000000);
        state.mutable_header()->mutable_stamp()->set_nsec(ns%1000000000);
        for(double value:torques.data()) state.add_data(value);
        for(const auto &joint:joints) {
            const auto velocity=joint.Velocity(ecm);
            // 任一关节角速度不可用时，整条applied_state不发布，不人为补零。
            if(!velocity || velocity->empty()) return;
            state.add_data((*velocity)[0]);
        }
        statePub.Publish(state);
    }
};
}
// 向Gazebo注册插件及其支持的四种生命周期接口，使SDF能够加载这个类。
GZ_ADD_PLUGIN(offroad::FourWheelSystem,gz::sim::System,gz::sim::ISystemConfigure,gz::sim::ISystemPreUpdate,gz::sim::ISystemPostUpdate,gz::sim::ISystemReset)
