// Synchronous Gazebo physics readback. ROS and image transport stay in Python.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Name.hh>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace sim = gz::sim;
namespace py = pybind11;
using Scalars = std::map<std::string,double>;
using Vectors = std::map<std::string,std::vector<double>>;
using ECM = sim::EntityComponentManager;

class Native {
 public:
  Native(const std::string &sdfPath, Scalars home, Scalars gains, Scalars damping,
         Scalars limits, Scalars rateLimits) : home(std::move(home)), kp(std::move(gains)),
         kd(std::move(damping)), rated(std::move(limits)), speeds(std::move(rateLimits)) {
    sim::ServerConfig config;
    config.SetSdfFile(sdfPath);
    config.SetHeadlessRendering(true);
    config.SetPhysicsEngine("gz-physics-bullet-featherstone-plugin");
    config.SetUpdateRate(0);
    fixture = std::make_unique<sim::TestFixture>(config);
    fixture->OnPreUpdate([this](const sim::UpdateInfo &info, ECM &ecm) {
      if (joints.empty()) initialize(ecm);
      const double dt = std::chrono::duration<double>(info.dt).count();
      for (const auto &[name, gain] : kp) {
        auto &joint = joints.at(name);
        const double dx = std::clamp(target.at(name) - drive[name], -speeds[name]*dt, speeds[name]*dt);
        drive[name] += dx;
        const auto position = joint.Position(ecm), velocity = joint.Velocity(ecm);
        if (!position || !velocity || position->empty() || velocity->empty()) continue;
        const double torque = gain*(drive[name]-position->at(0)) - kd[name]*velocity->at(0);
        forces[name] = std::clamp(torque, -effort.at(name), effort.at(name));
        // The source PD demand determines the maximum motor impulse (|tau| * dt).
        // Stop applying that impulse when the coupled contact solver reaches the
        // zero-torque velocity Kp*(target-q)/Kd within the same physics step.
        const double cap = std::abs(forces[name]);
        joint.SetEffortLimits(ecm, {{-cap, cap}});
        joint.SetVelocity(ecm, {gain*(drive[name]-position->at(0))/kd[name]});
      }
    });
    fixture->OnPostUpdate([this](const sim::UpdateInfo &info, const ECM &ecm) {
      stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
      for (const auto &[name,joint] : joints) {
        auto q=joint.Position(ecm), v=joint.Velocity(ecm);
        if (q && v && !q->empty() && !v->empty()) {
          position[name]=q->at(0); velocity[name]=v->at(0);
        }
      }
      for (const auto &[name,link] : links) {
        const auto p=sim::worldPose(link.Entity(),ecm);
        poses[name]={p.Pos().X(),p.Pos().Y(),p.Pos().Z(),p.Rot().X(),p.Rot().Y(),p.Rot().Z(),p.Rot().W()};
      }
      if (links.count("red_cube")) {
        const auto &object=links.at("red_cube");
        auto v=object.WorldLinearVelocity(ecm), w=object.WorldAngularVelocity(ecm);
        if (v && w) {objectV={v->X(),v->Y(),v->Z()}; objectW={w->X(),w->Y(),w->Z()};}
        contacts.clear();
        auto component=ecm.Component<sim::components::ContactSensorData>(objectCollision);
        if (component) {
          for (const auto &c : component->Data().contact()) {
            for (const auto id : {c.collision1().id(), c.collision2().id()}) {
              auto link = colliderLinks.find(id);
              if (link != colliderLinks.end() && link->second != "red_cube") contacts.insert(link->second);
            }
          }
        }
      }
    });
    fixture->Finalize();
  }
  void run(const Scalars &commands, const Scalars &limits, int steps) {
    if(steps<1) throw std::invalid_argument("steps must be positive");
    for(const auto &[name,x]:commands) {
      if(!kp.count(name)||!std::isfinite(x)) throw std::invalid_argument("invalid target: "+name);
      target[name]=x;
    }
    for(const auto &[name,x]:limits) {
      if(!rated.count(name)||!(x>0 && x<=rated.at(name))) throw std::invalid_argument("invalid effort: "+name);
      effort[name]=x;
    }
    if(!fixture->Server()->Run(true,steps,false)) throw std::runtime_error("Gazebo server failed to step");
  }
  py::dict state() const {
    py::dict d;
    d["stamp_ns"]=stamp; d["sim_time"]=stamp*1e-9; d["positions"]=position; d["velocities"]=velocity;
    d["poses"]=poses; d["contacts"]=contacts; d["object_linear_velocity"]=objectV; d["object_angular_velocity"]=objectW;
    d["pd_demand_nm"]=forces; d["drive_targets_rad"]=drive; d["effort_limits_nm"]=effort;
    return d;
  }
 private:
  void initialize(ECM &ecm) {
    sim::World world(sim::worldEntity(ecm));
    sim::Model robot(world.ModelByName(ecm,"jetmax"));
    if (!robot.Valid(ecm)) throw std::runtime_error("jetmax model missing");
    for (const auto entity : robot.Joints(ecm)) {
      sim::Joint joint(entity); const auto name=joint.Name(ecm).value();
      if (!home.count(name)) continue;
      joints[name]=joint; joint.EnablePositionCheck(ecm); joint.EnableVelocityCheck(ecm);
      if(home.at(name)!=0) joint.ResetPosition(ecm,{home.at(name)});
    }
    for(const auto modelId:world.Models(ecm)) {
      sim::Model model(modelId); const auto modelName=model.Name(ecm);
      for(const auto entity:model.Links(ecm)) {
        sim::Link link(entity); auto name=modelName=="jetmax"?link.Name(ecm).value():modelName;
        links[name]=link;
        for(auto col:link.Collisions(ecm)) {
          colliderLinks[col]=name;
          if(name=="red_cube") {
            objectCollision=col;
            if(!ecm.Component<sim::components::ContactSensorData>(col)) ecm.CreateComponent(col,sim::components::ContactSensorData());
          }
        }
        if(name=="red_cube") link.EnableVelocityChecks(ecm);
      }
    }
    for(const auto &[name,gain]:kp) {
      if(!joints.count(name)) throw std::runtime_error("missing drive "+name);
      drive[name]=home[name]; target.try_emplace(name,home[name]); effort.try_emplace(name,rated[name]);
    }
  }
  Scalars home,kp,kd,rated,speeds,drive,forces,target,effort,position,velocity;
  std::map<std::string,sim::Joint> joints;
  std::map<std::string,sim::Link> links;
  std::map<sim::Entity,std::string> colliderLinks;
  sim::Entity objectCollision{0};
  std::set<std::string> contacts;
  std::vector<double> objectV,objectW;
  Vectors poses;
  int64_t stamp{0};
  std::unique_ptr<sim::TestFixture> fixture;
};
PYBIND11_MODULE(_gazebo_native,m) {
  py::class_<Native>(m,"Native").def(py::init<const std::string&,Scalars,Scalars,Scalars,Scalars,Scalars>())
    .def("run",&Native::run,py::call_guard<py::gil_scoped_release>()).def("state",&Native::state);
}
