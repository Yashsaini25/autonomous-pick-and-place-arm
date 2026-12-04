// Isolated force-only bench for a single virtual gripper servo.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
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
class SingleActuator final : public gz::sim::System,
                             public gz::sim::ISystemConfigure,
                             public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm,
                 gz::sim::EventManager &) override {
    gz::sim::Model model(entity);
    for (int i = 0; i < 2; ++i) {
      const std::string name = i == 0 ? "left" : "right";
      joints[i] = gz::sim::Joint(model.JointByName(ecm, name));
      gz::sim::Link link(model.LinkByName(ecm, name + "_pad"));
      if (!joints[i].Valid(ecm) || !link.Valid(ecm))
        throw std::runtime_error("Missing bench jaw joint or link");
      joints[i].EnablePositionCheck(ecm);
      joints[i].EnableVelocityCheck(ecm);
      pads[i] = link.CollisionByName(ecm, "pad");
      if (pads[i] == gz::sim::kNullEntity)
        throw std::runtime_error("Missing bench pad collision");
      ecm.CreateComponent(pads[i], gz::sim::components::ContactSensorData());
    }

    std::ifstream input(sdf->Get<std::string>("curve"));
    double angle, gap, difference;
    while (input >> angle >> gap >> difference) {
      if (!std::isfinite(angle) || !std::isfinite(gap) || !std::isfinite(difference) || gap < 0 ||
          (!curve.empty() && (angle <= curve.back().angle || gap >= curve.back().gap)))
        throw std::runtime_error("Invalid aperture curve");
      curve.push_back({angle, gap, difference});
    }
    if (curve.size() < 2 || curve.front().angle != 0.0)
      throw std::runtime_error("Missing aperture curve");
    scenario = sdf->Get<std::string>("scenario");
    if (scenario != "unloaded" && scenario != "loads" &&
        scenario != "centered" && scenario != "offset" &&
        scenario != "friction" && scenario != "friction_control")
      throw std::runtime_error("Unknown bench scenario");
    output.open(sdf->Get<std::string>("output"));
    if (!output)
      throw std::runtime_error("Cannot open bench measurement file");
    output.precision(12);
    output << "time,theta,target,gap,left,right,vleft,vright,torque,motor_force,linkage_error,"
              "spring_force,damping_force,left_load,right_load,left_normal,right_normal,"
              "motor_work,mapped_work,load_work,spring_work,spring_energy,"
              "coupling_added_energy,coupling_damping_work,rail_damping_work,kinetic_energy,cylinder_x,cylinder_z,payload_test_force,payload_test_work\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || info.dt <= std::chrono::steady_clock::duration::zero())
      return;
    const double dt = std::chrono::duration<double>(info.dt).count();
    const double time = std::chrono::duration<double>(info.simTime).count();
    std::array<double, 2> position{}, velocity{};
    for (int i = 0; i < 2; ++i) {
      if (ecm.Component<gz::sim::components::JointVelocityCmd>(joints[i].Entity()))
        throw std::runtime_error("Unexpected independent jaw velocity command");
      const auto pos = joints[i].Position(ecm);
      const auto vel = joints[i].Velocity(ecm);
      if (!pos || pos->empty() || !vel || vel->empty()) return;
      position[i] = (*pos)[0];
      velocity[i] = (*vel)[0];
    }
    const double gap = curve.front().gap - position[0] - position[1];
    const auto [theta, lever, difference, slope] = ReadCurve(gap);
    const double e = position[0] - position[1] - difference;
    const std::array<double, 2> gradient{1.0 - slope, -1.0 - slope};
    const double relativeSpeed = gradient[0]*velocity[0] + gradient[1]*velocity[1];
    if (dt > 0.00101 || !std::isfinite(theta) || !std::isfinite(gap) ||
        !std::isfinite(relativeSpeed) || std::abs(e) > 0.02)
      throw std::runtime_error("Bench integration exceeded its numerical envelope");
    const double springEnergy = SpringEnergy(e);
    if (havePrevious) {
      const double dxLeft = position[0] - lastPosition[0];
      const double dxRight = position[1] - lastPosition[1];
      const double constraintStep = lastGradient[0]*dxLeft + lastGradient[1]*dxRight;
      const double springStep = lastSpring * constraintStep;
      motorWork += lastTorque * (theta - lastTheta);
      mappedWork += lastMotorForce * (dxLeft + dxRight);
      springWork += springStep;
      // Positive residual is numerical injection by explicit spring updates.
      couplingAdded += std::max(0.0, springStep + springEnergy - lastSpringEnergy);
      couplingDampingWork += lastDamping * constraintStep;
      railDampingWork -= railDamping * (lastVelocity[0] * dxLeft + lastVelocity[1] * dxRight);
      loadWork -= lastLoad[0] * dxLeft + lastLoad[1] * dxRight;
    }

    // One torque channel. The same force on both rails gives
    // F*(vL+vR) = torque*theta_dot. The difference coordinate is passive.
    const double target = Target(time);
    const double thetaVelocity = (velocity[0] + velocity[1]) / lever;
    const double torque = std::clamp(0.65 * (target - theta) - 0.0015 * thetaVelocity,
                                     -0.17, 0.17);
    const double motorForce = torque / lever;
    const double spring = -std::clamp(stiffness * e, -springCap, springCap);
    const double damping = -std::clamp(4.0 * relativeSpeed, -4.0, 4.0);
    std::array<double, 2> load{};
    if (scenario == "loads") {
      if (time >= 3 && time < 5) load = {1.0, 1.0};
      if (time >= 5 && time < 7) load = {4.0, 4.0};
      if (time >= 7 && time < 9) load = {2.0, 0.0};
    }
    joints[0].SetForce(ecm, {motorForce + (spring + damping)*gradient[0] - load[0]});
    joints[1].SetForce(ecm, {motorForce + (spring + damping)*gradient[1] - load[1]});

    gz::math::Pose3d payloadPose;
    double payloadForce = 0.0;
    if (scenario == "centered" || scenario == "offset" ||
        scenario == "friction" || scenario == "friction_control") {
      if (payload == gz::sim::kNullEntity) {
        const auto payloadModel = ecm.EntityByComponents(gz::sim::components::Model(),
            gz::sim::components::Name("sorting_cylinder"));
        payload = gz::sim::Model(payloadModel).LinkByName(ecm, "cylinder_link");
      }
      if (payload == gz::sim::kNullEntity)
        throw std::runtime_error("Expected free cylinder is missing");
      payloadPose = gz::sim::worldPose(payload, ecm);
      payloadWork += lastPayloadForce * (payloadPose.Pos().Z() - lastPayloadZ);
      lastPayloadZ = payloadPose.Pos().Z();
      if (payloadPose.Pos().Z() > 0.013) slipped = true;
      // Compression is unchanged. Pull against pad friction with known lift
      // in excess of gravity. A floor cannot resist the upward pull.
      if (!slipped && time >= 3.0 && time < 5.0 &&
          (scenario == "friction" || scenario == "friction_control")) {
        payloadForce = 0.4 + std::floor((time - 3.0) / 0.25) * 0.55;
        gz::sim::Link(payload).AddWorldForce(ecm, {0, 0, payloadForce});
      }
      lastPayloadForce = payloadForce;
    }
    if (time - lastOutput >= 0.0049) {
      output << time << ',' << theta << ',' << target << ',' << gap << ','
             << position[0] << ',' << position[1] << ',' << velocity[0] << ',' << velocity[1]
             << ',' << torque << ',' << motorForce << ',' << e << ',' << spring << ',' << damping
             << ',' << load[0] << ',' << load[1] << ','
             << ContactNormal(ecm, pads[0]) << ',' << ContactNormal(ecm, pads[1])
             << ',' << motorWork << ',' << mappedWork << ',' << loadWork << ',' << springWork
             << ',' << springEnergy << ',' << couplingAdded << ',' << couplingDampingWork
             << ',' << railDampingWork
             << ',' << 0.5 * railMass * (velocity[0]*velocity[0] + velocity[1]*velocity[1])
             << ',' << payloadPose.Pos().X() << ',' << payloadPose.Pos().Z()
             << ',' << payloadForce << ',' << payloadWork << '\n';
      output.flush();
      lastOutput = time;
    }
    havePrevious = true;
    lastPosition = position;
    lastVelocity = velocity;
    lastLoad = load;
    lastTorque = torque;
    lastMotorForce = motorForce;
    lastSpring = spring;
    lastDamping = damping;
    lastGradient = gradient;
    lastTheta = theta;
    lastSpringEnergy = springEnergy;
  }

 private:
  struct CurveRow { double angle, gap, difference; };

  std::array<double, 4> ReadCurve(double gap) const {
    auto upper = std::lower_bound(curve.begin(), curve.end(), gap,
        [](const auto &row, double value) { return row.gap > value; });
    if (upper == curve.begin()) ++upper;
    if (upper == curve.end()) --upper;
    const auto &a = *(upper - 1);
    const auto &b = *upper;
    const double lever = (a.gap - b.gap) / (b.angle - a.angle);
    const double slope = (b.difference - a.difference) / (a.gap - b.gap);
    // Extrapolate the nearest segment at the rail limits.
    const double travel = a.gap - gap;
    return {a.angle + travel / lever, lever, a.difference + slope*travel, slope};
  }
  double Target(double time) const {
    if (scenario == "friction_control") return 0.0;
    const double closeTarget = scenario == "loads" ? 0.97 :
        (scenario == "unloaded" ? 1.08 : 1.04);
    const double close = std::clamp((time - 0.25) / 1.75, 0.0, 1.0);
    return closeTarget * (close - std::clamp(
        (time - (scenario == "loads" ? 9.0 : 5.0)) / 1.75, 0.0, 1.0));
  }
  static double SpringEnergy(double error) {
    const double distance = std::abs(error);
    const double capPosition = springCap / stiffness;
    return distance <= capPosition ? 0.5 * stiffness * error * error
                                   : springCap * (distance - 0.5 * capPosition);
  }
  static constexpr double stiffness = 1200.0;
  static constexpr double springCap = 8.0;
  static constexpr double railDamping = 1.5;
  static constexpr double railMass = 0.020;
  std::vector<CurveRow> curve;
  std::array<gz::sim::Joint, 2> joints{gz::sim::Joint(gz::sim::kNullEntity),
                                     gz::sim::Joint(gz::sim::kNullEntity)};
  std::array<gz::sim::Entity, 2> pads{};
  gz::sim::Entity payload = gz::sim::kNullEntity;
  std::array<double, 2> lastPosition{}, lastVelocity{}, lastLoad{}, lastGradient{};
  std::string scenario;
  std::ofstream output;
  bool havePrevious = false;
  double lastOutput = -1.0, lastTorque = 0, lastTheta = 0, lastMotorForce = 0;
  double lastSpring = 0, lastDamping = 0, lastSpringEnergy = 0;
  double motorWork = 0, mappedWork = 0, loadWork = 0, springWork = 0, couplingAdded = 0;
  double payloadWork = 0, lastPayloadForce = 0, lastPayloadZ = 0;
  bool slipped = false;
  double couplingDampingWork = 0, railDampingWork = 0;
};
}  // namespace bench
GZ_ADD_PLUGIN(bench::SingleActuator, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
