// Fixed-wrist bench using the existing six rotary coordinates and one motor.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/JointVelocityCmd.hh>

#include "ContactNormal.hh"

namespace bench {
class RotaryLinkage final : public gz::sim::System,
                            public gz::sim::ISystemConfigure,
                            public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm,
                 gz::sim::EventManager &) override {
    gz::sim::Model model(entity);
    constexpr std::array<const char *, 6> names{
        "gripper_joint_1", "gripper_joint_2", "gripper_joint_3",
        "gripper_joint_4", "gripper_guide_left_joint", "gripper_guide_right_joint"};
    for (size_t i = 0; i < joints.size(); ++i) {
      joints[i] = gz::sim::Joint(model.JointByName(ecm, names[i]));
      if (!joints[i].Valid(ecm)) throw std::runtime_error("Missing rotary joint");
      joints[i].EnablePositionCheck(ecm);
      joints[i].EnableVelocityCheck(ecm);
    }
    hasCylinder = sdf->Get<bool>("has_cylinder");
    pullTest = sdf->Get<bool>("pull_test", false).first;
    positionGain = sdf->Get<double>("position_gain", .8).first;
    if (!(positionGain > 0 && positionGain <= 3))
      throw std::runtime_error("Invalid rotary bench gain");
    for (size_t i = 0; i < pads.size(); ++i) {
      const std::string name = "finger_" + std::to_string(i + 1);
      const gz::sim::Link finger(model.LinkByName(ecm, name));
      pads[i] = finger.CollisionByName(ecm, name + "_box_collision_collision");
      if (pads[i] == gz::sim::kNullEntity)
        throw std::runtime_error("Missing fixed-wrist finger collision");
      ecm.CreateComponent(pads[i], gz::sim::components::ContactSensorData());
    }
    std::ifstream input(sdf->Get<std::string>("curve"));
    Row row;
    while (input >> row.theta >> row.follower[0] >> row.follower[1] >>
           row.follower[2] >> row.follower[3] >> row.follower[4]) {
      if (!std::isfinite(row.theta) || (!curve.empty() && row.theta <= curve.back().theta) ||
          !std::all_of(row.follower.begin(), row.follower.end(), [](double x) { return std::isfinite(x); }))
        throw std::runtime_error("Invalid rotary curve");
      curve.push_back(row);
    }
    if (curve.size() < 2 || curve.front().theta != 0.0)
      throw std::runtime_error("Missing rotary curve");
    stiffness = sdf->Get<double>("stiffness");
    if (!(stiffness > 0 && stiffness <= 10)) throw std::runtime_error("Invalid bench stiffness");
    output.open(sdf->Get<std::string>("output"));
    if (!output) throw std::runtime_error("Cannot open rotary bench trace");
    output.precision(12);
    output << "time,theta,target,servo_torque,max_linkage_error,peak_speed,"
              "motor_work,spring_work,spring_energy,damping_work,numerical_added_energy";
    for (const auto *name : names) output << ',' << name;
    output << ",cylinder_x,cylinder_y,cylinder_z,cylinder_tilt,left_normal,right_normal,payload_test_force\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || info.dt <= std::chrono::steady_clock::duration::zero()) return;
    const double time = std::chrono::duration<double>(info.simTime).count();
    std::array<double, 6> q{}, qd{}, spring{}, damping{};
    for (size_t i = 0; i < joints.size(); ++i) {
      if (ecm.Component<gz::sim::components::JointVelocityCmd>(joints[i].Entity()))
        throw std::runtime_error("Unexpected rotary velocity actuator");
      const auto pos = joints[i].Position(ecm);
      const auto vel = joints[i].Velocity(ecm);
      if (!pos || pos->empty() || !vel || vel->empty()) return;
      q[i] = (*pos)[0];
      qd[i] = (*vel)[0];
      if (!std::isfinite(q[i]) || !std::isfinite(qd[i]) || std::abs(qd[i]) > 50)
        throw std::runtime_error("Rotary physics outside bench safety envelope");
    }
    const double theta = -q[0];
    auto upper = std::upper_bound(curve.begin(), curve.end(), theta,
        [](double value, const Row &row) { return value < row.theta; });
    if (upper == curve.begin()) ++upper;
    if (upper == curve.end()) --upper;
    const Row &a = *(upper - 1);
    const Row &b = *upper;
    double potential = 0, maxError = 0, maxSpeed = 0;
    for (size_t i = 1; i < joints.size(); ++i) {
      const double slope = (b.follower[i-1] - a.follower[i-1]) / (b.theta - a.theta);
      const double error = q[i] - (a.follower[i-1] + slope*(theta - a.theta));
      const double speed = qd[i] + slope*qd[0];
      spring[i] = -std::clamp(stiffness*error, -springCap, springCap);
      damping[i] = -std::clamp(constraintDamping*speed, -0.01, 0.01);
      // q0 = -theta, so dC/dq0 = follower slope.
      spring[0] += slope*spring[i];
      damping[0] += slope*damping[i];
      const double capAngle = springCap/stiffness;
      const double magnitude = std::abs(error);
      potential += magnitude <= capAngle ? .5*stiffness*error*error
                                        : springCap*(magnitude - .5*capAngle);
      maxError = std::max(maxError, magnitude);
      maxSpeed = std::max(maxSpeed, std::abs(qd[i]));
    }
    if (havePrevious) {
      double deltaWork = 0;
      for (size_t i = 0; i < joints.size(); ++i) {
        deltaWork += lastSpring[i]*(q[i] - lastQ[i]);
        dampingWork += lastDamping[i]*(q[i] - lastQ[i]);
      }
      springWork += deltaWork;
      addedEnergy += std::max(0.0, deltaWork + potential - lastPotential);
      motorWork -= lastTorque*(q[0] - lastQ[0]);
    }
    const double target = .83809 * (std::clamp((time - .25)/2., 0., 1.) -
                                    std::clamp((time - 5.)/2., 0., 1.));
    const double motor = std::clamp(positionGain*(target - theta) + .003*qd[0], -.17, .17);
    for (size_t i = 0; i < joints.size(); ++i)
      joints[i].SetForce(ecm, {spring[i] + damping[i] - (i == 0 ? motor : 0.0)});
    gz::math::Pose3d payloadPose;
    double payloadForce = 0.0;
    if (hasCylinder) {
      if (payload == gz::sim::kNullEntity) {
        const auto cylinder = ecm.EntityByComponents(gz::sim::components::Model(),
            gz::sim::components::Name("sorting_cylinder"));
        payload = gz::sim::Model(cylinder).LinkByName(ecm, "cylinder_link");
        if (payload == gz::sim::kNullEntity)
          throw std::runtime_error("Missing fixed-wrist cylinder");
      }
      payloadPose = gz::sim::worldPose(payload, ecm);
      if (payloadPose.Pos().Z() > .053) slipped = true;
      if (pullTest && !slipped && time >= 3.1 && time < 4.9) {
        payloadForce = .22 + .10 * std::floor((time - 3.1) / .35);
        gz::sim::Link(payload).AddWorldForce(ecm, {0, 0, payloadForce});
      }
    }
    if (time - lastOutput >= .0049) {
      const auto axis = payloadPose.Rot().RotateVector(gz::math::Vector3d::UnitZ);
      const double tilt = std::acos(std::clamp(axis.Z(), -1.0, 1.0));
      output << time << ',' << theta << ',' << target << ',' << motor << ',' << maxError
             << ',' << std::max(maxSpeed, std::abs(qd[0])) << ',' << motorWork
             << ',' << springWork << ',' << potential << ',' << dampingWork << ',' << addedEnergy;
      for (double angle : q) output << ',' << angle;
      output << ',' << payloadPose.Pos().X() << ',' << payloadPose.Pos().Y() << ','
             << payloadPose.Pos().Z() << ',' << tilt << ',' << ContactNormal(ecm, pads[0])
             << ',' << ContactNormal(ecm, pads[1]) << ',' << payloadForce << '\n';
      output.flush();
      lastOutput = time;
    }
    havePrevious = true;
    lastQ = q;
    lastSpring = spring;
    lastDamping = damping;
    lastPotential = potential;
    lastTorque = motor;
  }

 private:
  struct Row { double theta; std::array<double, 5> follower; };
  static constexpr double springCap = .15;
  static constexpr double constraintDamping = .00010;
  double stiffness = .15;
  std::vector<Row> curve;
  std::array<gz::sim::Joint, 6> joints{
      gz::sim::Joint(0), gz::sim::Joint(0), gz::sim::Joint(0),
      gz::sim::Joint(0), gz::sim::Joint(0), gz::sim::Joint(0)};
  std::ofstream output;
  std::array<gz::sim::Entity, 2> pads{};
  gz::sim::Entity payload = gz::sim::kNullEntity;
  bool hasCylinder = false, pullTest = false, slipped = false;
  double positionGain = .8;
  std::array<double, 6> lastQ{}, lastSpring{}, lastDamping{};
  bool havePrevious = false;
  double lastOutput = -1, lastTorque = 0, lastPotential = 0;
  double motorWork = 0, springWork = 0, dampingWork = 0, addedEnergy = 0;
};
}  // namespace bench
GZ_ADD_PLUGIN(bench::RotaryLinkage, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
