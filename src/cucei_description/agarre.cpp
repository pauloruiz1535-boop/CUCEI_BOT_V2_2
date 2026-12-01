#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/DetachableJoint.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include <ignition/msgs/stringmsg.pb.h>
#include <mutex>
#include <ignition/math/Vector3.hh>
#include <memory>
#include <sdf/Element.hh>
#include <sstream>
#include <string>

namespace sim = ignition::gazebo;
namespace c = sim::components;
using String = ignition::msgs::StringMsg;

class Acople : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate {
  ignition::transport::Node bus;
  ignition::transport::Node::Publisher status;
  std::mutex mutex;
  std::string pending, last, reply;
  sim::Entity joint = sim::kNullEntity;
  sim::Entity held = sim::kNullEntity;
  void receive(const String &m) {
    std::lock_guard<std::mutex> lock(mutex);
    pending = m.data();
  }
public:
  void Configure(const sim::Entity &, const std::shared_ptr<const sdf::Element> &,
                 sim::EntityComponentManager &, sim::EventManager &) override {
    status = bus.Advertise<String>("/acople/estado");
    bus.Subscribe("/acople/orden", &Acople::receive, this);
  }
  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    std::string cmd;
    { std::lock_guard<std::mutex> lock(mutex); cmd.swap(pending); }
    if (cmd.empty()) return;
    if (cmd != last) {
      last = cmd;
      reply = "error";
      const auto robot = ecm.EntityByComponents(c::Model(), c::Name("cucei_bot"));
      const auto wrist = ecm.EntityByComponents(c::Link(), c::ParentEntity(robot), c::Name("link_4"));
      const auto split = cmd.find(' ');
      const auto verb = split == std::string::npos ? std::string() : cmd.substr(split + 1);
      if (verb == "abrir") {
        if (joint != sim::kNullEntity) ecm.RequestRemoveEntity(joint);
        joint = sim::kNullEntity;
        held = sim::kNullEntity;
        reply = "ok";
      } else if (verb == "verificar" && wrist != sim::kNullEntity &&
                 held != sim::kNullEntity && joint != sim::kNullEntity &&
                 ecm.Component<c::DetachableJoint>(joint) && ecm.Component<c::Link>(held)) {
        const auto pose = sim::worldPose(wrist, ecm);
        const auto tip = pose.Pos() + pose.Rot().RotateVector(ignition::math::Vector3d(0,0,0.16));
        const auto center = sim::worldPose(held, ecm).Pos();
        // A la altura HIGH la pieza debe haber salido físicamente de la mesa.
        if (center.Z() > 0.38 && tip.Distance(center) < 0.055) reply = "ok";
      } else if (verb == "cerrar" && wrist != sim::kNullEntity && joint == sim::kNullEntity) {
        const auto pose = sim::worldPose(wrist, ecm);
        const auto tip = pose.Pos() + pose.Rot().RotateVector(ignition::math::Vector3d(0,0,0.16));
        double nearest = 0.040;
        sim::Entity chosen = sim::kNullEntity;
        ecm.Each<c::Model,c::Name>([&](const sim::Entity &model, const c::Model *, const c::Name *name) {
          if (name->Data().find("pieza_") != 0) return true;
          auto link = ecm.EntityByComponents(c::Link(), c::ParentEntity(model), c::Name("cuerpo"));
          if (link == sim::kNullEntity) return true;
          auto center = sim::worldPose(link,ecm).Pos();
          double d = tip.Distance(center);
          if (d < nearest && tip.Z() > center.Z()) { chosen = link; nearest = d; }
          return true;
        });
        if (chosen != sim::kNullEntity) {
          joint = ecm.CreateEntity();
          ecm.CreateComponent(joint, c::DetachableJoint(c::DetachableJointInfo{wrist, chosen, "fixed"}));
          held = chosen;
          reply = "ok";
        }
      }
    }
    String m; m.set_data(last + " " + reply); status.Publish(m);
  }
};
IGNITION_ADD_PLUGIN(Acople, sim::System, sim::ISystemConfigure, sim::ISystemPreUpdate)
