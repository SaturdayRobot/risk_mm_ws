#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>
#include <algorithm>

namespace {
template<class Message> int64_t stamp(const Message &message) {
  return rclcpp::Time(message.header.stamp).nanoseconds();
}
// Choose a past observation, never a future state attached to an older image.
template<class Message> typename Message::ConstSharedPtr past(
    const std::deque<typename Message::ConstSharedPtr> &history,int64_t time,int64_t age) {
  for(auto it=history.rbegin();it!=history.rend();++it)
    if(stamp(**it)<=time) return time-stamp(**it)<=age?*it:nullptr;
  return nullptr;
}
class MovingImageRecorder final : public rclcpp::Node {
  struct Sample {
    sensor_msgs::msg::Image::ConstSharedPtr image;
    nav_msgs::msg::Odometry::ConstSharedPtr odom;
    sensor_msgs::msg::JointState::ConstSharedPtr joints;
    QJsonArray arm;
  };
  std::filesystem::path directory_;
  std::ofstream manifest_;
  int64_t period_,max_age_,last_image_=-1,last_selected_=-1;
  size_t max_frames_;
  std::deque<nav_msgs::msg::Odometry::ConstSharedPtr> odom_;
  std::deque<sensor_msgs::msg::JointState::ConstSharedPtr> joints_;
  std::deque<Sample> queue_;
  std::mutex mutex_;
  std::condition_variable wake_;
  bool stopping_=false;
  std::thread writer_;
  std::atomic<bool> clock_reset_{false};
  std::atomic<size_t> selected_{0},written_{0},moving_{0},stale_{0},dropped_{0},failed_{0};
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr images_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
  static QJsonArray xyz(double x,double y,double z) { return {x,y,z}; }
  void receive(sensor_msgs::msg::Image::ConstSharedPtr image) {
    const auto time=stamp(*image);
    if(last_image_>=0 && time<last_image_) {
      // No epoch mixing. Existing evidence is retained; a reset requires a new run.
      RCLCPP_ERROR(get_logger(),"Image clock reset: recording suspended for this session");
      clock_reset_=true;
    }
    last_image_=time;
    if(clock_reset_ || selected_>=max_frames_ || (last_selected_>=0 && time-last_selected_<period_))return;
    auto odom=past<nav_msgs::msg::Odometry>(odom_,time,max_age_);
    auto joints=past<sensor_msgs::msg::JointState>(joints_,time,max_age_);
    if(!odom || !joints) {++stale_;return;}
    const auto &v=odom->twist.twist;
    const auto &p=odom->pose.pose.position;
    const auto &q=odom->pose.pose.orientation;
    if(!std::isfinite(v.linear.x)||!std::isfinite(v.linear.y)||!std::isfinite(v.angular.z)||
       !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
       !std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(q.w)) {++stale_;return;}
    QJsonArray arm;
    for(int j=1;j<=6;++j) {
      auto it=std::find(joints->name.begin(),joints->name.end(),"xarm6_joint"+std::to_string(j));
      const auto index=static_cast<size_t>(it-joints->name.begin());
      if(it==joints->name.end() || index>=joints->position.size() || !std::isfinite(joints->position[index])) {++stale_;return;}
      arm.append(joints->position[index]);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if(queue_.size()>=4) {++dropped_;return;}
    queue_.push_back({image,odom,joints,arm});++selected_;last_selected_=time;wake_.notify_one();
  }
  void write(const Sample &sample) {
    const auto &im=*sample.image;
    QImage::Format format=QImage::Format_Invalid;
    int bytes=0;
    if(im.encoding=="rgb8") {format=QImage::Format_RGB888;bytes=3;}
    if(im.encoding=="bgr8") {format=QImage::Format_BGR888;bytes=3;}
    if(im.encoding=="mono8") {format=QImage::Format_Grayscale8;bytes=1;}
    if(!bytes || !im.width || !im.height || uint64_t(im.step)<uint64_t(im.width)*bytes ||
       uint64_t(im.step)*im.height>im.data.size())throw std::runtime_error("unsupported/malformed image");
    QImage image(im.data.data(),static_cast<int>(im.width),static_cast<int>(im.height),static_cast<int>(im.step),format);
    const std::string file=std::to_string(stamp(im))+".jpg";
    if(!image.save(QString::fromStdString((directory_/file).string()),"JPEG",85))
      throw std::runtime_error("JPEG write failed");
    const auto &od=*sample.odom;
    const auto &p=od.pose.pose.position;const auto &q=od.pose.pose.orientation;
    const auto &v=od.twist.twist;
    const double speed=std::hypot(v.linear.x,v.linear.y);
    QJsonArray joint_names,joint_positions;
    for(const auto &name:sample.joints->name)joint_names.append(QString::fromStdString(name));
    for(double value:sample.joints->position)joint_positions.append(value);
    QJsonObject row{{"joint_names",joint_names},{"joint_position",joint_positions},{"image",QString::fromStdString(file)},
      {"image_stamp_ns",QString::number(static_cast<qlonglong>(stamp(im)))},
      {"odom_stamp_ns",QString::number(static_cast<qlonglong>(stamp(od)))},
      {"joint_stamp_ns",QString::number(static_cast<qlonglong>(stamp(*sample.joints)))},
      {"image_frame",QString::fromStdString(im.header.frame_id)},
      {"odom_frame",QString::fromStdString(od.header.frame_id)},
      {"odom_child_frame",QString::fromStdString(od.child_frame_id)},
      {"base_xyz",xyz(p.x,p.y,p.z)},{"base_quaternion_xyzw",QJsonArray{q.x,q.y,q.z,q.w}},
      {"linear_speed_m_s",speed},{"yaw_rate_rad_s",v.angular.z},
      {"moving",speed>.02 || std::abs(v.angular.z)>.02},
      {"arm_position_rad",sample.arm},{"capture_stop_requested",false}};
    manifest_<<QJsonDocument(row).toJson(QJsonDocument::Compact).constData()<<'\n';manifest_.flush();
    if(!manifest_)throw std::runtime_error("manifest write failed");
    ++written_;if(speed>.02 || std::abs(v.angular.z)>.02)++moving_;
  }
  void run() {
    for(;;) {
      Sample sample;
      {std::unique_lock<std::mutex> lock(mutex_);wake_.wait(lock,[this]{return stopping_||!queue_.empty();});
       if(queue_.empty() && stopping_)return;
       sample=std::move(queue_.front());queue_.pop_front();}
      try {write(sample);}catch(const std::exception &e) {++failed_;RCLCPP_ERROR(get_logger(),"Capture: %s",e.what());}
    }
  }
public:
  MovingImageRecorder():Node("moving_image_recorder") {
    const auto root=declare_parameter<std::string>("output_directory","");
    const double hz=declare_parameter<double>("capture_hz",1.0);
    const double age=declare_parameter<double>("max_state_age_s",.15);
    const int frames=declare_parameter<int>("max_frames",2000);
    if(root.empty()||!std::isfinite(hz)||hz<=0.||hz>30.||!std::isfinite(age)||age<=0.||age>1.||frames<=0)
      throw std::runtime_error("invalid image recording parameters");
    period_=static_cast<int64_t>(1e9/hz);max_age_=static_cast<int64_t>(1e9*age);max_frames_=frames;
    const auto identity=std::chrono::system_clock::now().time_since_epoch().count();
    directory_=std::filesystem::path(root)/("capture_"+std::to_string(identity));
    if(!std::filesystem::create_directories(directory_))throw std::runtime_error("capture directory already exists");
    manifest_.open(directory_/"frames.jsonl");if(!manifest_)throw std::runtime_error("cannot open capture manifest");
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/ground_truth/odom",rclcpp::SensorDataQoS(),[this](nav_msgs::msg::Odometry::ConstSharedPtr m){
      if(!odom_.empty()&&stamp(*m)<stamp(*odom_.back()))odom_.clear();
      odom_.push_back(m);if(odom_.size()>256)odom_.pop_front();});
    joints_sub_=create_subscription<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::JointState::ConstSharedPtr m){
      if(!joints_.empty()&&stamp(*m)<stamp(*joints_.back()))joints_.clear();
      joints_.push_back(m);if(joints_.size()>512)joints_.pop_front();});
    images_sub_=create_subscription<sensor_msgs::msg::Image>("/camera/head/image_raw",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::Image::ConstSharedPtr m){receive(m);});
    status_=create_publisher<std_msgs::msg::String>("/inspection/capture_status",10);
    timer_=create_wall_timer(std::chrono::seconds(1),[this]{
      QJsonObject value{{"directory",QString::fromStdString(directory_.string())},{"selected",static_cast<double>(selected_.load())},
        {"written",static_cast<double>(written_.load())},{"moving_frames",static_cast<double>(moving_.load())},
        {"stale_rejected",static_cast<double>(stale_.load())},{"queue_dropped",static_cast<double>(dropped_.load())},
        {"write_failed",static_cast<double>(failed_.load())},{"frame_budget_reached",selected_>=max_frames_},{"clock_reset",clock_reset_.load()},
        {"capture_stop_requested",false}};
      std_msgs::msg::String message;message.data=QJsonDocument(value).toJson(QJsonDocument::Compact).toStdString();status_->publish(message);
    });
    writer_=std::thread([this]{run();});
    RCLCPP_INFO(get_logger(),"Moving capture %.1f Hz -> %s (no motion commands)",hz,directory_.c_str());
  }
  ~MovingImageRecorder()override {
    {std::lock_guard<std::mutex> lock(mutex_);stopping_=true;}wake_.notify_one();
    if(writer_.joinable())writer_.join();
  }
};
}
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<MovingImageRecorder>());}
  catch(const std::exception &e) {RCLCPP_ERROR(rclcpp::get_logger("moving_image_recorder"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
