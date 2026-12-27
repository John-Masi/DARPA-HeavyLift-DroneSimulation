#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/entity_wrench.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

namespace
{
struct State
{
  std::mutex mutex;
  bool hasPose{false};
  bool hasImu{false};
  bool hasCommand{false};
  double z{0};
  double roll{0};
  double pitch{0};
  double yaw{0};
  double gyroX{0};
  double gyroY{0};
  double gyroZ{0};
  double qx{0};
  double qy{0};
  double qz{0};
  double qw{1};

  double fx{0};
  double fy{0};
  double fz{0};
  double tx{0};
  double ty{0};
  double tz{0};
};

State state;
std::mutex outputMutex;
std::string modelName;
gz::transport::Node::Publisher wrenchPub;

double Roll(const gz::msgs::Quaternion &q)
{
  return std::atan2(2.0 * (q.w() * q.x() + q.y() * q.z()),
                    1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y()));
}

double Pitch(const gz::msgs::Quaternion &q)
{
  const double value = std::max(-1.0, std::min(1.0,
      2.0 * (q.w() * q.y() - q.z() * q.x())));
  return std::asin(value);
}

double Yaw(const gz::msgs::Quaternion &q) {
  return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()), 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

void UpdatePose(const gz::msgs::Pose &pose)
{
  std::lock_guard<std::mutex> guard(state.mutex);
  state.z = pose.position().z();
  state.hasPose = true;
}

void OnPose(const gz::msgs::Pose &pose)
{
  if (pose.name() == modelName + "::base_link" || pose.name() == modelName)
    UpdatePose(pose);
}

void OnPoseVector(const gz::msgs::Pose_V &poses)
{
  const gz::msgs::Pose *selected = nullptr;
  for (const auto &pose : poses.pose())
  {
    if (pose.name() == modelName + "::base_link")
    {
      selected = &pose;
      break;
    }
    if (pose.name() == modelName)
      selected = &pose;
  }
  if (selected)
    UpdatePose(*selected);
}

void OnImu(const gz::msgs::IMU &imu)
{
  bool publishWrench = false;
  gz::msgs::EntityWrench wrench;

  {
    std::lock_guard<std::mutex> guard(state.mutex);
    const auto &q = imu.orientation();
    state.roll = Roll(q);
    state.pitch = Pitch(q);
    state.yaw = Yaw(q);
    state.gyroX = imu.angular_velocity().x();
    state.gyroY = imu.angular_velocity().y();
    state.gyroZ = imu.angular_velocity().z();
    state.qx = q.x();
    state.qy = q.y();
    state.qz = q.z();
    state.qw = q.w();
    state.hasImu = true;

    if (state.hasCommand)
    {
      publishWrench = true;
      auto *entity = wrench.mutable_entity();
      entity->set_name(modelName + "::base_link");
      entity->set_type(gz::msgs::Entity::LINK);

      auto *wrenchMsg = wrench.mutable_wrench();
      wrenchMsg->mutable_force()->set_x(state.fx);
      wrenchMsg->mutable_force()->set_y(state.fy);
      wrenchMsg->mutable_force()->set_z(state.fz);
      wrenchMsg->mutable_torque()->set_x(state.tx);
      wrenchMsg->mutable_torque()->set_y(state.ty); 
      wrenchMsg->mutable_torque()->set_z(state.tz);
    }

    if (state.hasPose)
    {
      std::lock_guard<std::mutex> outputGuard(outputMutex);
      std::cout << std::setprecision(10) << state.z << ' ' << state.roll << ' '
                << state.pitch << ' ' << state.yaw << ' ' <<  state.gyroX << ' ' << state.gyroY << ' '
                << state.gyroZ << ' ' << state.qx << ' ' << state.qy << ' ' << state.qz << ' '
                << state.qw << std::endl;
    }
  }

  if (publishWrench)
    wrenchPub.Publish(wrench);
}

gz::msgs::Double DoubleMessage(double value)
{
  gz::msgs::Double msg;
  msg.set_data(value);
  return msg;
}
}

int main(int argc, char **argv)
{
  if (argc != 5)
  {
    std::cerr << "usage: hover_bridge POSE_TOPIC IMU_TOPIC MOTOR_TOPIC WORLD_NAME\n";
    return 2;
  }
  const std::string poseTopic = argv[1];
  const std::string imuTopic = argv[2];
  const std::string motorTopic = argv[3];
  const std::string worldName = argv[4];
  modelName = "isogrid_beam_x2_v3";

  gz::transport::Node node;
  const std::string wrenchTopic = "/world/" + worldName + "/wrench";
  wrenchPub = node.Advertise<gz::msgs::EntityWrench>(wrenchTopic);
  auto motorPub = node.Advertise<gz::msgs::Actuators>(motorTopic);

  std::vector<std::pair<std::string, gz::transport::Node::Publisher>> joints;
  for (const auto &name : {"front_swash_collective", "rear_swash_collective",
                           "front_swash_roll", "rear_swash_roll",
                           "front_swash_pitch", "rear_swash_pitch",
                           "front_feather_blade_1_pitch", "front_feather_blade_2_pitch",
                           "front_feather_blade_3_pitch", "rear_feather_blade_1_pitch",
                           "rear_feather_blade_2_pitch", "rear_feather_blade_3_pitch"})
  {
    const std::string topic = "/model/" + modelName + "/joint/" + name + "/cmd_pos";
    joints.emplace_back(name, node.Advertise<gz::msgs::Double>(topic));
  }

  node.Subscribe<gz::msgs::Pose_V>(poseTopic, OnPoseVector);
  node.Subscribe<gz::msgs::Pose>(poseTopic, OnPose);
  node.Subscribe<gz::msgs::IMU>(imuTopic, OnImu);

  std::string line;
  while (std::getline(std::cin, line))
  {
    std::istringstream input(line);
    double speed, fx, fy, fz, tx, ty, tz, collective, rollSwash, pitchSwash, bladePitch;
    if (!(input >> speed >> fx >> fy >> fz >> tx >> ty >> tz >> collective
                 >> rollSwash >> pitchSwash >> bladePitch))
      continue;

    {
      std::lock_guard<std::mutex> guard(state.mutex);
      state.fx = fx;
      state.fy = fy;
      state.fz = fz;
      state.tx = tx;
      state.ty = ty;
      state.tz = tz;
      state.hasCommand = true;
    }

    gz::msgs::Actuators actuators;
    actuators.add_velocity(speed);
    actuators.add_velocity(speed);
    motorPub.Publish(actuators);

    for (auto &[name, pub] : joints)
    {
      double value = 0.0;
      if (name == "front_swash_collective" || name == "rear_swash_collective")
        value = collective;
      else if (name == "front_swash_roll" || name == "rear_swash_roll")
        value = rollSwash;
      else if (name == "front_swash_pitch" || name == "rear_swash_pitch")
        value = pitchSwash;
      else
        value = bladePitch;
      pub.Publish(DoubleMessage(value));
    }
  }

  {
    std::lock_guard<std::mutex> guard(state.mutex);
    state.hasCommand = false;
  }
  return 0;
}

