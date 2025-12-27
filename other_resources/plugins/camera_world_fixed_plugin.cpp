// ...existing code...
#include <gazebo/gazebo.hh>
#include <gazebo/sensors/Sensor.hh>
#include <gazebo/sensors/CameraSensor.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Pose3.hh>
#include <sdf/sdf.hh>
#include <memory>
#include <string>
#include <sstream>

namespace gazebo {

class CameraWorldFixedPlugin : public SensorPlugin {
public:
  CameraWorldFixedPlugin() = default;
  virtual ~CameraWorldFixedPlugin() { this->update_conn_.reset(); }

  void Load(sensors::SensorPtr _sensor, sdf::ElementPtr _sdf) override {
    // 使用 std::dynamic_pointer_cast（SensorPtr 是 std::shared_ptr）
    this->cam_ = std::dynamic_pointer_cast<sensors::CameraSensor>(_sensor);
    if (!this->cam_) {
      gzerr << "CameraWorldFixedPlugin must be attached to a camera sensor\n";
      return;
    }

    this->world_ = physics::get_world(_sensor->WorldName());
    if (!_sdf->HasElement("target_model")) {
      gzerr << "CameraWorldFixedPlugin missing <target_model>\n";
      return;
    }
    this->target_model_ = _sdf->Get<std::string>("target_model");

    if (_sdf->HasElement("offset")) {
      try {
        this->offset_ = _sdf->Get<ignition::math::Pose3d>("offset");
      } catch (...) {
        std::string offs = _sdf->Get<std::string>("offset");
        std::istringstream iss(offs);
        double x=0,y=0,z=0,rr=0,pp=0,yy=0;
        iss >> x >> y >> z >> rr >> pp >> yy;
        this->offset_.Pos() = ignition::math::Vector3d(x, y, z);
        this->offset_.Rot() = ignition::math::Quaterniond(rr, pp, yy);
      }
    } else {
      this->offset_ = ignition::math::Pose3d::Zero;
    }

    // 保存父实体名，后面用于获取 link
    this->parent_name_ = this->cam_->ParentName();

    this->update_conn_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&CameraWorldFixedPlugin::OnUpdate, this));

    gzlog << "Loaded CameraWorldFixedPlugin target_model=" << this->target_model_
          << " offset=" << this->offset_ << " parent=" << this->parent_name_ << "\n";
  }

  void OnUpdate() {
    if (this->target_model_.empty() || !this->world_) return;

    auto model = this->world_->ModelByName(this->target_model_);
    if (!model) return;

    ignition::math::Pose3d mp = model->WorldPose();

    // 位置跟随（model pos + offset pos）
    ignition::math::Vector3d cam_pos = mp.Pos() + this->offset_.Pos();

    // 姿态：跟随机体 yaw，保持 roll/pitch 为 offset 中的值
    double model_yaw = mp.Rot().Yaw();
    double offset_roll = this->offset_.Rot().Roll();
    double offset_pitch = this->offset_.Rot().Pitch();
    double offset_yaw = this->offset_.Rot().Yaw();
    double cam_yaw = model_yaw + offset_yaw;
    ignition::math::Quaterniond cam_rot(offset_roll, offset_pitch, cam_yaw);

    ignition::math::Pose3d cam_world(cam_pos, cam_rot);

    // 将位姿应用到相机的父 link 上（sensor 本身没有 SetWorldPose）
    if (!this->parent_name_.empty()) {
      physics::EntityPtr ent = this->world_->EntityByName(this->parent_name_);
      physics::LinkPtr parent_link = boost::dynamic_pointer_cast<physics::Link>(ent);
      if (parent_link) {
        parent_link->SetWorldPose(cam_world);
      }
    }
  }

private:
  sensors::CameraSensorPtr cam_;
  physics::WorldPtr world_;
  event::ConnectionPtr update_conn_;
  std::string target_model_;
  std::string parent_name_;
  ignition::math::Pose3d offset_;
};

GZ_REGISTER_SENSOR_PLUGIN(CameraWorldFixedPlugin)

}  // namespace gazebo
// ...existing code...
