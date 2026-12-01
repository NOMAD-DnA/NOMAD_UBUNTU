// Synthetic public localization contract probe. No hardware or process control.
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nomad_interfaces/msg/module_status.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using Odom = nav_msgs::msg::Odometry;
using Status = nomad_interfaces::msg::ModuleStatus;
using Clock = std::chrono::steady_clock;
constexpr double kPi = 3.14159265358979323846;
struct V3 { double x = 0, y = 0, z = 0; };
struct Quat { double w = 1, x = 0, y = 0, z = 0; };
struct Pose { V3 p; Quat q; };
static Quat multiply(const Quat &a, const Quat &b) {
  return {a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
          a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
          a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
          a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}
static V3 rotate(const Quat &q, const V3 &v) {
  const Quat r = multiply(multiply(q, {0, v.x, v.y, v.z}), {q.w, -q.x, -q.y, -q.z});
  return {r.x, r.y, r.z};
}
static Pose compose(const Pose &a, const Pose &b) {
  V3 v = rotate(a.q, b.p);
  return {{a.p.x+v.x, a.p.y+v.y, a.p.z+v.z}, multiply(a.q, b.q)};
}
static Quat rpy(double roll, double pitch, double yaw) {
  return multiply(multiply({std::cos(yaw/2), 0, 0, std::sin(yaw/2)},
                           {std::cos(pitch/2), 0, std::sin(pitch/2), 0}),
                  {std::cos(roll/2), std::sin(roll/2), 0, 0});
}
static Pose read(const geometry_msgs::msg::Pose &p) {
  return {{p.position.x,p.position.y,p.position.z},
          {p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z}};
}
static Pose read(const geometry_msgs::msg::Transform &p) {
  return {{p.translation.x,p.translation.y,p.translation.z},
          {p.rotation.w,p.rotation.x,p.rotation.y,p.rotation.z}};
}
static double positionError(const Pose &a, const Pose &b) {
  return std::sqrt(std::pow(a.p.x-b.p.x,2)+std::pow(a.p.y-b.p.y,2)+std::pow(a.p.z-b.p.z,2));
}
static double rotationError(const Pose &a, const Pose &b) {
  const double dot = std::abs(a.q.w*b.q.w+a.q.x*b.q.x+a.q.y*b.q.y+a.q.z*b.q.z);
  return 2*std::acos(std::clamp(dot,0.0,1.0));
}
static bool valid(const Pose &a) {
  const double n = std::sqrt(a.q.w*a.q.w+a.q.x*a.q.x+a.q.y*a.q.y+a.q.z*a.q.z);
  return std::isfinite(a.p.x)&&std::isfinite(a.p.y)&&std::isfinite(a.p.z)&&
         std::isfinite(n)&&std::abs(n-1.0)<1e-5;
}
static bool invalidCovariance(const Odom &m) {
  for(int i=0;i<6;++i)
    if(!std::isfinite(m.pose.covariance[7*i])||m.pose.covariance[7*i]<1e5)return false;
  return true;
}
static int64_t stamp(const builtin_interfaces::msg::Time &s) {
  return static_cast<int64_t>(s.sec)*1000000000LL+s.nanosec;
}
static std::string quote(const std::string &text) {
  std::ostringstream out;
  out << '"';
  for (char c:text) {
    if (c=='"'||c=='\\') out << '\\';
    if (c=='\n') out << "\\n"; else out << c;
  }
  out << '"'; return out.str();
}
struct Check { std::string name; bool passed; std::string detail; };
struct TimedStatus { double t; Status status; };
struct TimedDiag { double t; std::map<std::string,std::string> values; std::string mode; };
struct Options { std::string scenario="public_calibrated", prefix, result; };

class PublicOutputScenario final:public rclcpp::Node {
 public:
  explicit PublicOutputScenario(Options options)
      : Node("public_output_scenario_probe"), options_(std::move(options)), start_(Clock::now()) {
    if (options_.scenario!="public_calibrated"&&options_.scenario!="public_uncalibrated")
      throw std::invalid_argument("unknown public scenario: "+options_.scenario);
    calibrated_=options_.scenario=="public_calibrated";
    duration_=calibrated_?11.4:4.5;
    if(options_.prefix.empty()) options_.prefix="/synthetic/"+options_.scenario;
    const auto qos=rclcpp::SensorDataQoS();
    vio_pub_=create_publisher<Odom>(options_.prefix+"/vio",qos);
    fix_pub_=create_publisher<sensor_msgs::msg::NavSatFix>(options_.prefix+"/fix",qos);
    imu_pub_=create_publisher<sensor_msgs::msg::Imu>(options_.prefix+"/imu",qos);
    mag_pub_=create_publisher<sensor_msgs::msg::MagneticField>(options_.prefix+"/mag",qos);
    public_sub_=create_subscription<Odom>("/nomad/localization/odometry",rclcpp::QoS(100),
        [this](Odom::ConstSharedPtr msg){
          public_odom_[stamp(msg->header.stamp)]=*msg;
          arrivals_.push_back({elapsed(),stamp(msg->header.stamp)});
          if(msg->header.frame_id!="odom"||msg->child_frame_id!="base_link"||!valid(read(msg->pose.pose)))
            ++public_contract_errors_;
          for(double c:msg->pose.covariance)if(!std::isfinite(c))++public_contract_errors_;
          for(double c:msg->twist.covariance)if(!std::isfinite(c))++public_contract_errors_;
        });
    imu_pose_sub_=create_subscription<Odom>("/fusion/odometry",rclcpp::QoS(100),
        [this](Odom::ConstSharedPtr msg){imu_poses_[stamp(msg->header.stamp)]=*msg;});
    status_sub_=create_subscription<Status>("/nomad/localization/status",rclcpp::QoS(100),
        [this](Status::ConstSharedPtr msg){
          statuses_.push_back({elapsed(),*msg});
          statuses_by_stamp_[stamp(msg->header.stamp)]=*msg;
          const double valid_for=msg->valid_for.sec+msg->valid_for.nanosec*1e-9;
          if(msg->header.frame_id!="odom"||valid_for<=0||valid_for>1.0||
             (msg->state!=Status::READY&&msg->state!=Status::WAITING)) ++status_contract_errors_;
        });
    diag_sub_=create_subscription<diagnostic_msgs::msg::DiagnosticArray>("/fusion/status",rclcpp::QoS(100),
        [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg){
          for(const auto &s:msg->status) {
            if(s.name!="fusion"&&msg->status.size()!=1)continue;
            TimedDiag d;d.t=elapsed();d.mode=s.message;
            for(const auto &v:s.values)d.values[v.key]=v.value;
            if(d.values.count("mode"))d.mode=d.values["mode"];
            diagnostics_.push_back(std::move(d));
          }
        });
    tf_sub_=create_subscription<tf2_msgs::msg::TFMessage>("/tf",rclcpp::QoS(100),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg){
          for(const auto &t:msg->transforms) {
            if(t.header.frame_id=="odom"&&t.child_frame_id=="base_link") {
              dynamic_base_[stamp(t.header.stamp)]=t;
              ++dynamic_public_count_;
            }
          }
        });
    tf_static_sub_=create_subscription<tf2_msgs::msg::TFMessage>("/tf_static",rclcpp::QoS(100).transient_local(),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg){
          for(const auto &t:msg->transforms) {
            if((t.header.frame_id=="base_link"&&t.child_frame_id=="oak_imu_frame")||
               (t.header.frame_id=="odom"&&t.child_frame_id=="fusion_odom")) {
              ++static_public_count_;
              if(stamp(t.header.stamp)!=0)++nonzero_static_stamps_;
              if(t.header.frame_id=="base_link") {base_imu_=t;have_base_imu_=true;}
            }
          }
        });
    timer_=create_wall_timer(std::chrono::milliseconds(20),[this](){tick();});
  }
  bool done()const{return done_;}
  int finish(){
    evaluate();
    int failures=0;for(const auto &c:checks_)if(!c.passed)++failures;
    std::ostringstream out;out<<std::setprecision(12);
    out<<"{\"scenario\":"<<quote(options_.scenario)
       <<",\"synthetic_only\":true,\"physical_calibration_claimed\":false"
       <<",\"passed\":"<<(failures?"false":"true")
       <<",\"public_odom_samples\":"<<public_odom_.size()
       <<",\"status_samples\":"<<statuses_.size()
       <<",\"same_stamp_pose_pairs\":"<<pose_pairs_
       <<",\"same_stamp_dynamic_tf_pairs\":"<<tf_pairs_
       <<",\"max_composition_position_error_m\":"<<max_position_error_
       <<",\"max_composition_rotation_error_rad\":"<<max_rotation_error_
       <<",\"checks\":[";
    bool first=true;
    for(const auto &c:checks_){if(!first)out<<',';first=false;
      out<<"{\"name\":"<<quote(c.name)<<",\"passed\":"<<(c.passed?"true":"false")
         <<",\"detail\":"<<quote(c.detail)<<'}';}
    out<<"]}";
    std::cout<<out.str()<<std::endl;
    if(!options_.result.empty()){
      std::ofstream file(options_.result);if(!file)throw std::runtime_error("cannot write result");
      file<<out.str()<<'\n';}
    return failures?1:0;
  }
 private:
  double elapsed()const{return std::chrono::duration<double>(Clock::now()-start_).count();}
  builtin_interfaces::msg::Time nowStamp()const{return now();}
  void publishVio(double t){
    Odom msg;msg.header.stamp=nowStamp();msg.header.frame_id="synthetic_vio_world";
    msg.child_frame_id="synthetic_imu";msg.pose.pose.position.x=.3*std::max(0.0,t-.8);
    const auto q=rpy(.10,-.08,0);
    msg.pose.pose.orientation.w=q.w;msg.pose.pose.orientation.x=q.x;
    msg.pose.pose.orientation.y=q.y;msg.pose.pose.orientation.z=q.z;
    for(int i=0;i<6;++i)msg.pose.covariance[7*i]=.01;
    vio_pub_->publish(msg);
  }
  void publishFix(double t){
    sensor_msgs::msg::NavSatFix msg;msg.header.stamp=nowStamp();msg.header.frame_id="synthetic_gnss";
    msg.status.status=sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    msg.status.service=sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    const double east=.3*std::max(0.0,t-.8);
    msg.latitude=37.0;msg.longitude=127.0+east/(6378137.0*std::cos(37*kPi/180))*180/kPi;msg.altitude=0;
    msg.position_covariance_type=sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    msg.position_covariance[0]=msg.position_covariance[4]=.01;msg.position_covariance[8]=.04;
    fix_pub_->publish(msg);
  }
  void publishHeading(){
    sensor_msgs::msg::Imu imu;imu.header.stamp=nowStamp();imu.header.frame_id="synthetic_imu";
    imu.orientation_covariance[0]=-1;imu.linear_acceleration.z=9.80665;
    imu_pub_->publish(imu);
    if(ticks_%5==0){
      sensor_msgs::msg::MagneticField mag;mag.header=imu.header;
      mag.magnetic_field.x=50e-6*std::sin(.25);mag.magnetic_field.y=50e-6*std::cos(.25);
      mag.magnetic_field.z=-10e-6;mag_pub_->publish(mag);
    }
  }
  void tick(){
    ++ticks_;const double t=elapsed();if(t<.5)return;
    if(t>=duration_){done_=true;return;}
    if(ticks_%5==0&&t>=.8&&(!calibrated_||t<5.0))publishVio(t);
    if(calibrated_){
      if(ticks_%10==0&&t>=3.3&&t<9.0)publishFix(t);
      if(t>=7.0&&t<9.0)publishHeading();
    }
  }
  void check(std::string name,bool pass,std::string detail){checks_.push_back({std::move(name),pass,std::move(detail)});}
  const TimedStatus *statusAt(double t)const{
    const TimedStatus *last=nullptr;for(const auto &s:statuses_)if(s.t<=t)last=&s;return last;
  }
  const TimedDiag *diagAt(double t)const{
    const TimedDiag *last=nullptr;for(const auto &s:diagnostics_)if(s.t<=t)last=&s;return last;
  }
  void expectState(double t,uint8_t state){
    const auto *s=statusAt(t);
    check("module_state_at_"+std::to_string(t),s&&s->status.state==state,
          "expected="+std::to_string(state)+", observed="+(s?std::to_string(s->status.state):"missing"));
  }
  void readyRate(double begin,double end){
    std::vector<double> times;
    for(const auto &v:arrivals_)if(v.first>=begin&&v.first<=end)times.push_back(v.first);
    double rate=times.size()>1?(times.size()-1)/(times.back()-times.front()):0;
    double gap=0;for(size_t i=1;i<times.size();++i)gap=std::max(gap,times[i]-times[i-1]);
    check("ready_20hz_at_"+std::to_string(begin),rate>=16&&rate<=25&&gap<=.15,
          "arrival_hz="+std::to_string(rate)+", max_gap_s="+std::to_string(gap));
  }
  void evaluate(){
    if(evaluated_)return;evaluated_=true;
    check("public_odometry_contract",public_odom_.size()>=30&&public_contract_errors_==0,
          "frame=odom, child=base_link, finite position/unit quaternion; samples="+
          std::to_string(public_odom_.size())+", violations="+std::to_string(public_contract_errors_));
    check("module_status_contract",statuses_.size()>=10&&status_contract_errors_==0,
          "frame=odom, READY/WAITING, 0<valid_for<=1s; violations="+std::to_string(status_contract_errors_));
    if(!calibrated_){
      bool ready=false;for(const auto &s:statuses_)ready|=s.status.state==Status::READY;
      check("unconfirmed_calibration_never_ready",!ready,"valid VIO cannot authorize unknown base-to-IMU calibration");
      expectState(3.8,Status::WAITING);
      check("unconfirmed_calibration_publishes_no_public_tf",static_public_count_==0&&dynamic_public_count_==0,
            "public_static="+std::to_string(static_public_count_)+", public_dynamic="+std::to_string(dynamic_public_count_));
      bool all_invalid_covariance=true;
      for(const auto &[time,m]:public_odom_){(void)time;all_invalid_covariance&=invalidCovariance(m);}
      check("unconfirmed_calibration_uses_large_covariance",all_invalid_covariance&&!public_odom_.empty(),
            "all six pose variances must remain at least 1e5 while calibration is unconfirmed");
      return;
    }
    expectState(2.6,Status::READY);
    expectState(4.7,Status::READY);
    expectState(6.6,Status::WAITING);
    expectState(8.7,Status::READY);
    expectState(10.8,Status::WAITING);
    const auto *local=diagAt(2.6);
    auto heading=local?local->values.find("global_heading_valid"):std::map<std::string,std::string>::const_iterator{};
    check("local_zero_yaw_does_not_need_global_heading",local&&local->mode=="VIO_ONLY"&&
          heading!=local->values.end()&&heading->second=="false"&&
          statusAt(2.6)&&statusAt(2.6)->status.state==Status::READY,
          "VIO-only local orientation is usable while global heading remains unconfirmed");
    const auto *gnss=diagAt(6.6);
    check("gnss_without_heading_is_waiting",gnss&&gnss->mode=="GNSS_ONLY"&&
          statusAt(6.6)&&statusAt(6.6)->status.state==Status::WAITING,
          "fusion_mode="+(gnss?gnss->mode:"missing"));
    const auto *heading_phase=diagAt(8.7);
    check("gnss_with_heading_is_ready",heading_phase&&heading_phase->mode=="GNSS_HEADING"&&
          statusAt(8.7)&&statusAt(8.7)->status.state==Status::READY,
          "fusion_mode="+(heading_phase?heading_phase->mode:"missing"));
    const auto *lost=diagAt(10.8);
    check("no_position_is_waiting",lost&&lost->mode=="NO_POSITION"&&
          statusAt(10.8)&&statusAt(10.8)->status.state==Status::WAITING,
          "fusion_mode="+(lost?lost->mode:"missing"));
    readyRate(1.2,2.9);readyRate(4.1,4.9);readyRate(7.7,8.8);
    const Pose expected{{.31,-.12,.21},rpy(.12,-.18,.27)};
    check("calibrated_static_tf_exists",have_base_imu_,"expected base_link -> oak_imu_frame");
    check("all_public_static_tf_use_stamp_zero",static_public_count_>0&&nonzero_static_stamps_==0,
          "nonzero_stamp_count="+std::to_string(nonzero_static_stamps_));
    if(have_base_imu_){
      const Pose actual=read(base_imu_.transform);
      check("nonzero_full_6d_extrinsic_is_preserved",valid(actual)&&
            positionError(actual,expected)<1e-8&&rotationError(actual,expected)<1e-7,
            "translation_error_m="+std::to_string(positionError(actual,expected))+
            ", rotation_error_rad="+std::to_string(rotationError(actual,expected)));
      for(const auto &[time,base]:public_odom_){
        const auto imu=imu_poses_.find(time);if(imu==imu_poses_.end())continue;
        ++pose_pairs_;
        const Pose reconstructed=compose(read(base.pose.pose),actual), target=read(imu->second.pose.pose);
        max_position_error_=std::max(max_position_error_,positionError(reconstructed,target));
        max_rotation_error_=std::max(max_rotation_error_,rotationError(reconstructed,target));
      }
    }
    check("base_pose_times_static_tf_recovers_same_stamp_imu_pose",pose_pairs_>=40&&
          max_position_error_<1e-6&&max_rotation_error_<1e-6,
          "same_stamp_pairs="+std::to_string(pose_pairs_)+", max_translation_m="+
          std::to_string(max_position_error_)+", max_rotation_rad="+std::to_string(max_rotation_error_));
    double tf_p_error=0,tf_q_error=0;int dynamic_not_ready=0,status_pairs=0;
    for(const auto &[time,tf]:dynamic_base_){
      const auto base=public_odom_.find(time);if(base!=public_odom_.end()){
        ++tf_pairs_;const auto a=read(tf.transform),b=read(base->second.pose.pose);
        tf_p_error=std::max(tf_p_error,positionError(a,b));tf_q_error=std::max(tf_q_error,rotationError(a,b));
      }
      const auto s=statuses_by_stamp_.find(time);if(s!=statuses_by_stamp_.end()){
        ++status_pairs;if(s->second.state!=Status::READY)++dynamic_not_ready;
      }
    }
    check("receiver_tf_matches_public_odometry_at_exact_stamp",tf_pairs_>=40&&tf_p_error<1e-6&&tf_q_error<1e-6,
          "pairs="+std::to_string(tf_pairs_)+", translation_error_m="+std::to_string(tf_p_error)+
          ", rotation_error_rad="+std::to_string(tf_q_error));
    check("dynamic_tf_only_for_ready_status",status_pairs>=40&&dynamic_not_ready==0,
          "same_stamp_status_pairs="+std::to_string(status_pairs)+", nonready_dynamic_count="+std::to_string(dynamic_not_ready));
    int waiting_covariance_pairs=0,waiting_covariance_errors=0;
    for(const auto &[time,s]:statuses_by_stamp_)if(s.state==Status::WAITING){
      const auto m=public_odom_.find(time);if(m==public_odom_.end())continue;
      ++waiting_covariance_pairs;if(!invalidCovariance(m->second))++waiting_covariance_errors;
    }
    check("waiting_output_uses_large_covariance",waiting_covariance_pairs>=20&&waiting_covariance_errors==0,
          "same_stamp_pairs="+std::to_string(waiting_covariance_pairs)+", violations="+std::to_string(waiting_covariance_errors));
  }
  Options options_;Clock::time_point start_;double duration_=0;uint64_t ticks_=0;
  bool calibrated_=false,done_=false,evaluated_=false,have_base_imu_=false;
  int public_contract_errors_=0,status_contract_errors_=0,static_public_count_=0;
  int dynamic_public_count_=0,nonzero_static_stamps_=0,pose_pairs_=0,tf_pairs_=0;
  double max_position_error_=0,max_rotation_error_=0;
  geometry_msgs::msg::TransformStamped base_imu_;
  std::map<int64_t,Odom> public_odom_,imu_poses_;
  std::map<int64_t,geometry_msgs::msg::TransformStamped> dynamic_base_;
  std::map<int64_t,Status> statuses_by_stamp_;
  std::vector<std::pair<double,int64_t>> arrivals_;
  std::vector<TimedStatus> statuses_;std::vector<TimedDiag> diagnostics_;std::vector<Check> checks_;
  rclcpp::Publisher<Odom>::SharedPtr vio_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fix_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::Subscription<Odom>::SharedPtr public_sub_,imu_pose_sub_;
  rclcpp::Subscription<Status>::SharedPtr status_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_,tf_static_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char **argv){
  rclcpp::init(argc,argv);
  try{
    Options options;const auto args=rclcpp::remove_ros_arguments(argc,argv);
    for(size_t i=1;i<args.size();++i){
      const auto key=args[i];
      if(key=="--help"){
        std::cout<<"public_output_scenario --scenario public_calibrated|public_uncalibrated [--prefix /synthetic/name] [--result file.json]\n";
        rclcpp::shutdown();return 0;}
      if(i+1>=args.size())throw std::invalid_argument("value required for "+key);
      const auto value=args[++i];
      if(key=="--scenario")options.scenario=value;
      else if(key=="--prefix")options.prefix=value;
      else if(key=="--result")options.result=value;
      else throw std::invalid_argument("unknown argument: "+key);
    }
    auto node=std::make_shared<PublicOutputScenario>(options);
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);
    while(rclcpp::ok()&&!node->done())executor.spin_once(std::chrono::milliseconds(50));
    const int result=node->finish();rclcpp::shutdown();return result;
  }catch(const std::exception &error){std::cerr<<"public_output_scenario: "<<error.what()<<'\n';rclcpp::shutdown();return 2;}
}
