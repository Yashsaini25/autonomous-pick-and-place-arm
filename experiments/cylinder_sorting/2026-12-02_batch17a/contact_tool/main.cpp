#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <vector>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>

std::string read_file(const char* p) { std::ifstream f(p, std::ios::binary); if (!f) throw std::runtime_error(std::string("cannot read ")+p); return {std::istreambuf_iterator<char>(f), {}}; }
int main(int argc, char** argv) {
 try {
  if(argc!=4 && argc!=5) throw std::runtime_error("usage: private_contact_report URDF SRDF scene.cdr [audit-never]");
  auto u=urdf::parseURDF(read_file(argv[1])); if(!u) throw std::runtime_error("URDF parse failed");
  auto s=std::make_shared<srdf::Model>(); if(!s->initString(*u,read_file(argv[2]))) throw std::runtime_error("SRDF parse failed");
  auto model=std::make_shared<moveit::core::RobotModel>(u,s); planning_scene::PlanningScene scene(model);
  auto bytes=read_file(argv[3]); rclcpp::SerializedMessage buffer(bytes.size()); auto& raw=buffer.get_rcl_serialized_message();
  std::copy(bytes.begin(),bytes.end(),raw.buffer); raw.buffer_length=bytes.size();
  moveit_msgs::msg::PlanningScene msg; rclcpp::Serialization<moveit_msgs::msg::PlanningScene>().deserialize_message(&buffer,&msg);
  if(!scene.setPlanningSceneMsg(msg)) throw std::runtime_error("scene load failed");
  if(argc==5) {
   if(std::string(argv[4])!="audit-never") throw std::runtime_error("unknown audit mode");
   for(const auto& pair:s->getDisabledCollisionPairs()) if(pair.reason_=="Never")
    scene.getAllowedCollisionMatrixNonConst().setEntry(pair.link1_,pair.link2_,false);
  }
  collision_detection::CollisionRequest request; request.contacts=true; request.max_contacts=100; request.max_contacts_per_pair=10; request.distance=true;
  collision_detection::CollisionResult result; scene.checkCollision(request,result);
  std::cout << "collision " << result.collision << " distance " << result.distance << " contacts " << result.contact_count << '\n';
  for(const auto& pair: result.contacts) for(const auto& contact:pair.second)
   std::cout << "contact " << pair.first.first << " " << pair.first.second << " depth_m " << contact.depth << '\n';
  return 0;
 } catch(const std::exception& e) { std::cerr << e.what() << '\n'; return 2; }
}
