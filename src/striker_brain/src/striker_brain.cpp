// Striker decision making with a BehaviorTree.CPP behaviour tree.
//
// Subscribes:  /ball_position (geometry_msgs/PointStamped, robot frame, from striker_vision)
//              /robot_pose    (geometry_msgs/Pose2D, field frame, stand-in for localisation)
// Publishes:   /cmd_vel       (geometry_msgs/Twist)
//              /kick          (std_msgs/Empty)
//              /striker/state (std_msgs/String, the behaviour that ran on the last tick)
//
// The tree itself lives in trees/striker.xml, so the strategy can be changed
// without recompiling.

#include <chrono>
#include <memory>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "striker_brain/geometry.hpp"

namespace striker
{

struct Params
{
  double goal_x{4.5};
  double ball_timeout{0.4};
  double standoff{0.55};
  double final_standoff{0.3};
  double lateral_tol{0.12};
  double kick_distance{0.45};
  double kick_lateral{0.1};
  double align_tol{0.12};
  double kick_cooldown{1.0};
  double max_speed{0.5};
  double gain{1.2};
  double turn_gain{2.0};
  double max_turn{1.5};
  double search_turn{0.9};
};

// Everything the behaviours know about the world, shared by all tree nodes.
struct WorldModel
{
  rclcpp::Node * node{};
  Params p;
  Vec2 ball;
  rclcpp::Time ball_stamp{0, 0, RCL_ROS_TIME};
  bool have_pose{false};
  double rx{}, ry{}, rth{};
  rclcpp::Time last_kick{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr kick_pub;
  std::string state{"idle"};

  rclcpp::Time now() const {return node->now();}
  bool ballVisible() const {return (now() - ball_stamp).seconds() < p.ball_timeout;}
  Vec2 goal() const {return fieldToRobot({p.goal_x, 0.0}, rx, ry, rth);}

  void send(const Velocity & v)
  {
    geometry_msgs::msg::Twist t;
    t.linear.x = v.vx;
    t.linear.y = v.vy;
    t.angular.z = v.w;
    cmd_pub->publish(t);
  }
};

using WorldPtr = std::shared_ptr<WorldModel>;

// ---- Conditions --------------------------------------------------------

class BallVisible : public BT::ConditionNode
{
public:
  BallVisible(const std::string & name, const BT::NodeConfig & cfg, WorldPtr w)
  : BT::ConditionNode(name, cfg), w_(std::move(w)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    return w_->ballVisible() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  WorldPtr w_;
};

class BallInKickRange : public BT::ConditionNode
{
public:
  BallInKickRange(const std::string & name, const BT::NodeConfig & cfg, WorldPtr w)
  : BT::ConditionNode(name, cfg), w_(std::move(w)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    const auto & b = w_->ball;
    const bool ok = b.x > 0.0 && b.x < w_->p.kick_distance && std::abs(b.y) < w_->p.kick_lateral;
    return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  WorldPtr w_;
};

class AlignedToGoal : public BT::ConditionNode
{
public:
  AlignedToGoal(const std::string & name, const BT::NodeConfig & cfg, WorldPtr w)
  : BT::ConditionNode(name, cfg), w_(std::move(w)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    if (!w_->have_pose) {return BT::NodeStatus::FAILURE;}
    // The kick goes along the robot's heading, so the robot must face the goal
    // and the ball must sit on that same line.
    const double goal_bearing = bearing(w_->goal());
    const double err = wrapAngle(goal_bearing - bearing(w_->ball));
    const bool ok = std::abs(goal_bearing) < w_->p.align_tol && std::abs(err) < w_->p.align_tol;
    return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  WorldPtr w_;
};

// ---- Actions -----------------------------------------------------------

class SearchBall : public BT::SyncActionNode
{
public:
  SearchBall(const std::string & name, const BT::NodeConfig & cfg, WorldPtr w)
  : BT::SyncActionNode(name, cfg), w_(std::move(w)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    w_->state = "SearchBall";
    w_->send({0.0, 0.0, w_->p.search_turn});
    return BT::NodeStatus::SUCCESS;
  }

private:
  WorldPtr w_;
};

class ApproachBehindBall : public BT::SyncActionNode
{
public:
  ApproachBehindBall(const std::string & name, const BT::NodeConfig & cfg, WorldPtr w)
  : BT::SyncActionNode(name, cfg), w_(std::move(w)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    const auto & p = w_->p;
    if (!w_->have_pose) {
      // No idea where the goal is: just walk to the ball.
      w_->state = "ApproachBall";
      w_->send(driveTo(w_->ball, w_->ball, p.gain, p.max_speed, p.turn_gain, p.max_turn));
      return BT::NodeStatus::SUCCESS;
    }
    const ApproachPlan plan = planApproach(
      w_->ball, w_->goal(), p.standoff, p.final_standoff, p.lateral_tol);
    w_->state = plan.lined_up ? "LineUp" : (plan.going_round ? "CircleBall" : "ApproachBehindBall");
    // Once lined up, face the goal; otherwise keep the ball in the camera.
    const Vec2 look = plan.lined_up ? w_->goal() : w_->ball;
    w_->send(driveTo(plan.target, look, p.gain, p.max_speed, p.turn_gain, p.max_turn));
    return BT::NodeStatus::SUCCESS;
  }

private:
  WorldPtr w_;
};

class KickBall : public BT::SyncActionNode
{
public:
  KickBall(const std::string & name, const BT::NodeConfig & cfg, WorldPtr w)
  : BT::SyncActionNode(name, cfg), w_(std::move(w)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    w_->send({});
    if ((w_->now() - w_->last_kick).seconds() < w_->p.kick_cooldown) {
      w_->state = "KickCooldown";
      return BT::NodeStatus::SUCCESS;
    }
    w_->state = "KickBall";
    w_->kick_pub->publish(std_msgs::msg::Empty());
    w_->last_kick = w_->now();
    RCLCPP_INFO(w_->node->get_logger(), "Kick");
    return BT::NodeStatus::SUCCESS;
  }

private:
  WorldPtr w_;
};

// ---- Node --------------------------------------------------------------

class StrikerBrain : public rclcpp::Node
{
public:
  StrikerBrain()
  : Node("striker_brain"), world_(std::make_shared<WorldModel>())
  {
    auto & p = world_->p;
    p.goal_x = declare_parameter("goal_x", p.goal_x);
    p.ball_timeout = declare_parameter("ball_timeout", p.ball_timeout);
    p.standoff = declare_parameter("standoff", p.standoff);
    p.final_standoff = declare_parameter("final_standoff", p.final_standoff);
    p.lateral_tol = declare_parameter("lateral_tol", p.lateral_tol);
    p.kick_distance = declare_parameter("kick_distance", p.kick_distance);
    p.kick_lateral = declare_parameter("kick_lateral", p.kick_lateral);
    p.align_tol = declare_parameter("align_tol", p.align_tol);
    p.kick_cooldown = declare_parameter("kick_cooldown", p.kick_cooldown);
    p.max_speed = declare_parameter("max_speed", p.max_speed);
    p.gain = declare_parameter("gain", p.gain);
    p.turn_gain = declare_parameter("turn_gain", p.turn_gain);
    p.max_turn = declare_parameter("max_turn", p.max_turn);
    p.search_turn = declare_parameter("search_turn", p.search_turn);
    const double rate = declare_parameter("tick_rate", 20.0);
    std::string tree_file = declare_parameter("tree_file", std::string{});
    if (tree_file.empty()) {
      tree_file = ament_index_cpp::get_package_share_directory("striker_brain") +
        "/trees/striker.xml";
    }

    world_->node = this;
    world_->ball_stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    world_->last_kick = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    world_->cmd_pub = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    world_->kick_pub = create_publisher<std_msgs::msg::Empty>("kick", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("striker/state", 10);

    ball_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "ball_position", 10, [this](geometry_msgs::msg::PointStamped::ConstSharedPtr m) {
        world_->ball = {m->point.x, m->point.y};
        world_->ball_stamp = now();
      });
    pose_sub_ = create_subscription<geometry_msgs::msg::Pose2D>(
      "robot_pose", 10, [this](geometry_msgs::msg::Pose2D::ConstSharedPtr m) {
        world_->rx = m->x;
        world_->ry = m->y;
        world_->rth = m->theta;
        world_->have_pose = true;
      });

    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<BallVisible>("BallVisible", world_);
    factory.registerNodeType<BallInKickRange>("BallInKickRange", world_);
    factory.registerNodeType<AlignedToGoal>("AlignedToGoal", world_);
    factory.registerNodeType<SearchBall>("SearchBall", world_);
    factory.registerNodeType<ApproachBehindBall>("ApproachBehindBall", world_);
    factory.registerNodeType<KickBall>("KickBall", world_);
    tree_ = factory.createTreeFromFile(tree_file);
    RCLCPP_INFO(get_logger(), "Loaded behaviour tree %s", tree_file.c_str());

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {tick();});
  }

private:
  void tick()
  {
    tree_.tickOnce();
    if (world_->state != last_state_) {
      RCLCPP_INFO(get_logger(), "-> %s", world_->state.c_str());
      last_state_ = world_->state;
    }
    std_msgs::msg::String s;
    s.data = world_->state;
    state_pub_->publish(s);
  }

  WorldPtr world_;
  BT::Tree tree_;
  std::string last_state_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr ball_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Pose2D>::SharedPtr pose_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace striker

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<striker::StrikerBrain>());
  rclcpp::shutdown();
  return 0;
}
