// Gazebo 11 actor plugin for the simulated walking person (TRON Control, sim only).
//
// Gazebo moves an <actor> along its own script and ignores /gazebo/set_model_state,
// so walker.py cannot drive the animated person directly. This plugin takes the
// person's pose from a ROS topic instead and plays the walk animation in step with
// the distance covered, so the legs move only while the person actually walks.
//
// Topic (std_msgs/Float64MultiArray): /walking_person/pose = [x, y, heading_rad]
//   heading is the direction the person faces (0 = +x of the world).
//
// Build (install.sh does this): g++ -shared -fPIC -O2 walker_actor_plugin.cc
//   $(pkg-config --cflags --libs gazebo roscpp std_msgs) -o libtron_walker_actor.so

#include <mutex>

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Pose3.hh>
#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>

namespace gazebo
{
class TronWalkerActor : public ModelPlugin
{
public:
  /// Called once when the actor is spawned: hook the ROS topic and the world update.
  void Load(physics::ModelPtr model, sdf::ElementPtr /*sdf*/) override
  {
    actor_ = boost::dynamic_pointer_cast<physics::Actor>(model);
    if (!actor_)
    {
      gzerr << "TronWalkerActor must be attached to an <actor>.\n";
      return;
    }
    if (!ros::isInitialized())
    {
      gzerr << "TronWalkerActor needs gzserver started by gazebo_ros (ROS is not initialised).\n";
      return;
    }
    // An empty custom trajectory stops Gazebo from moving the actor along its own script.
    trajectory_.reset(new physics::TrajectoryInfo());
    trajectory_->type = "walking";
    trajectory_->duration = 1.0;
    actor_->SetCustomTrajectory(trajectory_);

    const ignition::math::Pose3d start = actor_->WorldPose();
    x_ = start.Pos().X();
    y_ = start.Pos().Y();
    node_.reset(new ros::NodeHandle());
    sub_ = node_->subscribe("/walking_person/pose", 1, &TronWalkerActor::OnPose, this);
    update_ = event::Events::ConnectWorldUpdateBegin(std::bind(&TronWalkerActor::OnUpdate, this));
  }

private:
  /// Latest pose from walker.py.
  void OnPose(const std_msgs::Float64MultiArray::ConstPtr &msg)
  {
    if (msg->data.size() < 3)
      return;
    std::lock_guard<std::mutex> lock(mutex_);
    x_ = msg->data[0];
    y_ = msg->data[1];
    heading_ = msg->data[2];
  }

  /// Every physics step: place the actor and advance the walk animation by the distance moved.
  void OnUpdate()
  {
    double x, y, heading;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      x = x_;
      y = y_;
      heading = heading_;
    }
    const ignition::math::Pose3d old_pose = actor_->WorldPose();
    // walk.dae is modelled Y-up and faces +Y: roll it upright and turn it to the heading.
    const ignition::math::Pose3d pose(x, y, kHipHeight, IGN_PI_2, 0.0, heading + IGN_PI_2);
    const double moved = std::hypot(x - old_pose.Pos().X(), y - old_pose.Pos().Y());
    actor_->SetWorldPose(pose, false, false);
    // A teleport (park, new route) must not spin the legs.
    if (moved < 0.5)
      actor_->SetScriptTime(actor_->ScriptTime() + moved * kAnimationFactor);
  }

  static constexpr double kHipHeight = 1.0;        // walk.dae root height that puts the feet on the floor
  static constexpr double kAnimationFactor = 5.1;  // animation seconds per metre walked (Gazebo ActorPlugin)

  physics::ActorPtr actor_;
  physics::TrajectoryInfoPtr trajectory_;
  std::unique_ptr<ros::NodeHandle> node_;
  ros::Subscriber sub_;
  event::ConnectionPtr update_;
  std::mutex mutex_;
  double x_ = 0.0, y_ = 0.0, heading_ = 0.0;
};

GZ_REGISTER_MODEL_PLUGIN(TronWalkerActor)
}  // namespace gazebo
