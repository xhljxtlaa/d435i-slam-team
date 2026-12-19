#include "px4_hold_test/visual_servo.hpp"
#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>

namespace px4_hold_test {
using Triple = std::array<double,3>;
using Steady = std::chrono::steady_clock;
namespace {
bool finite(double x) { return std::isfinite(x); }
double elapsed(Steady::time_point p) { return std::chrono::duration<double>(Steady::now()-p).count(); }
std::string family(std::string s) { if(s.rfind("tag",0)==0) s.erase(0,3); return s; }
double deadband(double e,double d) { return std::abs(e)<=d ? 0 : e-std::copysign(d,e); }
struct Pid {
  double kp=0,ki=0,kd=0,integral=0,previous=0,derivative=0;
  bool started=false;
  void reset() { integral=previous=derivative=0; started=false; }
  double step(double e,double dt,double tau,double limit) {
    derivative=started ? derivative+dt/(tau+dt)*((e-previous)/dt-derivative) : 0;
    previous=e; started=true;
    integral=ki>0 ? std::clamp(integral+e*dt,-limit,limit) : 0;
    return kp*e+ki*integral+kd*derivative;
  }
};
}
struct VisualServo::Impl {
  rclcpp::Node &n;
  std::string frame,tag_family;
  int id,hamming;
  double size,margin,timeout,grace,alpha,follow,pixel_band,distance_band,horizontal,vertical,tau,limit;
  Triple obs{},error{},body{},ned{};
  double fx=0,fy=0,cx=0,cy=0;
  uint64_t accepted_stamp=0,info_stamp=0;
  std::string info_frame;
  bool info=false,have=false;
  double decision_margin=0,reprojection=0;
  int last_hamming=0;
  Steady::time_point rx{},pid_time=Steady::now();
  std::array<Pid,3> pid;
  std::ofstream csv;
  int ticks=0;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
  rclcpp::Subscription<apriltag_msgs::msg::AprilTagDetectionArray>::SharedPtr tag_sub;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr gains_sub;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gains_pub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr current_pub,target_pub;
  double parameter(const char *key,double value,double low,double high) {
    auto x=n.declare_parameter(key,value);
    if(!finite(x)||x<low||x>high) throw std::invalid_argument(key);
    return x;
  }
  Impl(rclcpp::Node &node,const std::string &directory):n(node) {
    frame=n.declare_parameter("tag_camera_frame",std::string("camera_infra1_optical_frame"));
    tag_family=family(n.declare_parameter("tag_family",std::string("tag36h11")));
    id=n.declare_parameter("tag_id",1); hamming=n.declare_parameter("max_tag_hamming",1);
    size=parameter("tag_size_m",.168,.01,2); margin=parameter("min_decision_margin",5,0,1000);
    timeout=parameter("tag_timeout_s",.5,.05,2); grace=parameter("tag_loss_grace_s",1,0,5);
    alpha=parameter("tag_filter_alpha",.25,.01,1); follow=parameter("follow_distance_m",1,.2,10);
    pixel_band=parameter("pixel_deadband_px",10,0,100); distance_band=parameter("distance_deadband_m",.08,0,1);
    horizontal=parameter("max_horizontal_speed_mps",.3,.01,1); vertical=parameter("max_vertical_speed_mps",.2,.01,.5);
    tau=parameter("pid_derivative_filter_tau_s",.08,0,1); limit=parameter("pid_integral_limit",.5,0,10);
    const Triple p{.45,.35,.25},i{0,0,0},d{.05,.04,.03};
    auto triple=[this](const char *key,const Triple &defaults) {
      auto x=n.declare_parameter(key,std::vector<double>(defaults.begin(),defaults.end()));
      if(x.size()!=3||!std::all_of(x.begin(),x.end(),finite)) throw std::invalid_argument(key);
      return x;
    };
    auto kp=triple("pid_kp",p),ki=triple("pid_ki",i),kd=triple("pid_kd",d);
    for(int a=0;a<3;++a) { pid[a].kp=std::clamp(kp[a],0.,5.); pid[a].ki=std::clamp(ki[a],0.,2.); pid[a].kd=std::clamp(kd[a],0.,2.); }
    auto qos=rclcpp::SensorDataQoS();
    info_sub=n.create_subscription<sensor_msgs::msg::CameraInfo>(n.declare_parameter("camera_info_topic",std::string("/camera/camera/infra1/camera_info")),qos,
      [this](sensor_msgs::msg::CameraInfo::SharedPtr m) {
        if(!m->width||!m->height||m->header.frame_id!=frame) return;
        if(!finite(m->p[0])||!finite(m->p[5])||!finite(m->p[2])||!finite(m->p[6])||m->p[0]<=0||m->p[5]<=0) return;
        fx=m->p[0]; fy=m->p[5]; cx=m->p[2]; cy=m->p[6]; info=true;
        info_frame=m->header.frame_id; info_stamp=uint64_t(m->header.stamp.sec)*1000000000ULL+m->header.stamp.nanosec;
      });
    tag_sub=n.create_subscription<apriltag_msgs::msg::AprilTagDetectionArray>(n.declare_parameter("detections_topic",std::string("/detections")),qos,
      [this](apriltag_msgs::msg::AprilTagDetectionArray::SharedPtr m) { detect(*m); });
    gains_pub=n.create_publisher<std_msgs::msg::Float64MultiArray>("/apriltag_pid/gains_state",rclcpp::QoS(1).transient_local());
    // Commands are volatile: old tuner commands must not overwrite a restarted controller.
    gains_sub=n.create_subscription<std_msgs::msg::Float64MultiArray>("/apriltag_pid/gains_command",10,
      [this](std_msgs::msg::Float64MultiArray::SharedPtr m) {
        if(m->data.size()!=9||!std::all_of(m->data.begin(),m->data.end(),finite)) { publish_gains(); return; }
        for(int a=0;a<3;++a) {
          double old=pid[a].ki*pid[a].integral;
          pid[a].kp=std::clamp(m->data[a*3],0.,5.); pid[a].ki=std::clamp(m->data[a*3+1],0.,2.); pid[a].kd=std::clamp(m->data[a*3+2],0.,2.);
          pid[a].integral=pid[a].ki>0 ? std::clamp(old/pid[a].ki,-limit,limit) : 0;
        }
        publish_gains();
      });
    state_pub=n.create_publisher<std_msgs::msg::String>("/apriltag_pid/state",10);
    current_pub=n.create_publisher<geometry_msgs::msg::PointStamped>("/apriltag_pid/current_position",10);
    target_pub=n.create_publisher<geometry_msgs::msg::PointStamped>("/apriltag_pid/target_position",10);
    csv.open(std::filesystem::path(directory)/("tracking_"+std::to_string(n.now().nanoseconds())+".csv"));
    if(!csv) throw std::runtime_error("Cannot create tracking CSV");
    csv<<"time_s,state,enabled,tag_fresh,tag_age_s,source_stamp_ns,decision_margin,hamming,reprojection_px,u_px,v_px,distance_m,e_forward_m,e_right_normalized,e_down_normalized,v_forward_mps,v_right_mps,v_down_mps,v_north_mps,v_east_mps,v_down_limited_mps,current_n,current_e,current_d,target_n,target_e,target_d";
    for(int a=0;a<3;++a) for(auto s:{"kp","ki","kd"}) csv<<','<<s<<a;
    csv<<'\n'<<std::setprecision(12); publish_gains();
  }
  void publish_gains() {
    std_msgs::msg::Float64MultiArray m;
    for(auto &p:pid) { m.data.push_back(p.kp); m.data.push_back(p.ki); m.data.push_back(p.kd); }
    gains_pub->publish(m);
  }
  bool fresh() const { return have&&elapsed(rx)<=timeout&& (n.now().nanoseconds()-static_cast<int64_t>(accepted_stamp))/1e9<=timeout; }
  void detect(const apriltag_msgs::msg::AprilTagDetectionArray &m) {
    const auto stamp=uint64_t(m.header.stamp.sec)*1000000000ULL+m.header.stamp.nanosec;
    const double age=(n.now().nanoseconds()-static_cast<int64_t>(stamp))/1e9;
    if(!info||m.header.frame_id!=frame||stamp<=accepted_stamp||age<-.05||age>timeout||std::abs(double(stamp)-double(info_stamp))/1e9>1.0) return;
    const apriltag_msgs::msg::AprilTagDetection *best=nullptr;
    for(const auto &t:m.detections) {
      if(family(t.family)!=tag_family||t.id!=id||t.hamming<0||t.hamming>hamming||!finite(t.decision_margin)||t.decision_margin<margin) continue;
      if(!best||t.decision_margin>best->decision_margin) best=&t;
    }
    if(!best) return;
    std::vector<cv::Point2d> pixels;
    for(auto &p:best->corners) { if(!finite(p.x)||!finite(p.y)) return; pixels.emplace_back(p.x,p.y); }
    const double s=size/2;
    const std::vector<cv::Point3d> object{{-s,-s,0},{s,-s,0},{s,s,0},{-s,s,0}};
    cv::Matx33d k(fx,0,cx,0,fy,cy,0,0,1); cv::Mat rotation,translation;
    try {
      if(!cv::solvePnP(object,pixels,k,cv::noArray(),rotation,translation,false,cv::SOLVEPNP_ITERATIVE)) return;
      std::vector<cv::Point2d> projected; cv::projectPoints(object,rotation,translation,k,cv::noArray(),projected);
      double sum=0; for(int a=0;a<4;++a) sum+=cv::norm(projected[a]-pixels[a]);
      if(sum/4>3.) return;
      reprojection=sum/4;
    } catch(const cv::Exception &) { return; }
    Triple next{best->centre.x,best->centre.y,translation.at<double>(2)};
    if(!std::all_of(next.begin(),next.end(),finite)||next[2]<.1||next[2]>10) return;
    bool smooth=fresh();
    for(int a=0;a<3;++a) obs[a]=smooth ? obs[a]+alpha*(next[a]-obs[a]) : next[a];
    decision_margin=best->decision_margin; last_hamming=best->hamming;
    accepted_stamp=stamp; rx=Steady::now(); have=true;
  }
};
VisualServo::VisualServo(rclcpp::Node &n,const std::string &dir):impl_(std::make_unique<Impl>(n,dir)){}
VisualServo::~VisualServo()=default;
bool VisualServo::fresh() const { return impl_->fresh(); }
double VisualServo::age() const { return impl_->have ? elapsed(impl_->rx) : std::numeric_limits<double>::infinity(); }
double VisualServo::grace() const { return impl_->grace; }
void VisualServo::reset() { auto &s=*impl_; for(auto &p:s.pid) p.reset(); s.body={}; s.ned={}; s.error={}; s.pid_time=Steady::now(); }
Triple VisualServo::velocity(double yaw,const Triple &current,const Triple &origin,double radius,double height) {
  auto &s=*impl_;
  double dt=std::clamp(elapsed(s.pid_time),.005,.2); s.pid_time=Steady::now();
  s.error={deadband(s.obs[2]-s.follow,s.distance_band),deadband(s.obs[0]-s.cx,s.pixel_band)/s.fx,deadband(s.obs[1]-s.cy,s.pixel_band)/s.fy};
  Triple old{},raw{};
  for(int a=0;a<3;++a) { old[a]=s.pid[a].integral; raw[a]=s.pid[a].step(s.error[a],dt,s.tau,s.limit); }
  double scale=std::min(1.,s.horizontal/std::max(std::hypot(raw[0],raw[1]),1e-9));
  s.body={raw[0]*scale,raw[1]*scale,std::clamp(raw[2],-s.vertical,s.vertical)};
  s.ned={std::cos(yaw)*s.body[0]-std::sin(yaw)*s.body[1],std::sin(yaw)*s.body[0]+std::cos(yaw)*s.body[1],s.body[2]};
  // Restrict outward velocity using remaining distance as well as the boundary.
  double x=current[0]-origin[0],y=current[1]-origin[1],r=std::hypot(x,y);
  if(r>1e-9) {
    double outward=(s.ned[0]*x+s.ned[1]*y)/r;
    double allowed=std::max(0.,radius-r);
    if(outward>allowed) { s.ned[0]-=(outward-allowed)*x/r; s.ned[1]-=(outward-allowed)*y/r; }
  }
  s.ned[2]=std::clamp(s.ned[2],-std::max(0.,current[2]-(origin[2]-height)),std::max(0.,origin[2]-.15-current[2]));
  Triple effective{std::cos(yaw)*s.ned[0]+std::sin(yaw)*s.ned[1],-std::sin(yaw)*s.ned[0]+std::cos(yaw)*s.ned[1],s.ned[2]};
  for(int a=0;a<3;++a) if(std::abs(effective[a]-raw[a])>1e-9&&s.error[a]*(raw[a]-effective[a])>0) s.pid[a].integral=old[a];
  return s.ned;
}
void VisualServo::telemetry(const std::string &state,bool enabled,const Triple &current,const Triple &target) {
  auto &s=*impl_;
  geometry_msgs::msg::PointStamped p; p.header.stamp=s.n.now(); p.header.frame_id="px4_local_ned";
  p.point.x=current[0]; p.point.y=current[1]; p.point.z=current[2]; s.current_pub->publish(p);
  p.point.x=target[0]; p.point.y=target[1]; p.point.z=target[2]; s.target_pub->publish(p);
  std_msgs::msg::String m; m.data=state+" | "+(enabled?"COMMANDS ENABLED":"PREVIEW")+" | tag="+(fresh()?"valid":"stale"); s.state_pub->publish(m);
  s.csv<<s.n.now().seconds()<<','<<state<<','<<enabled<<','<<fresh()<<','<<age()<<','<<s.accepted_stamp<<','<<s.decision_margin<<','<<s.last_hamming<<','<<s.reprojection;
  for(double x:s.obs) s.csv<<','<<x;
  for(const auto &a:{s.error,s.body,s.ned,current,target}) for(double x:a) s.csv<<','<<x;
  for(auto &a:s.pid) s.csv<<','<<a.kp<<','<<a.ki<<','<<a.kd;
  s.csv<<'\n'; if(++s.ticks%20==0) { s.csv.flush(); s.publish_gains(); }
}
}
