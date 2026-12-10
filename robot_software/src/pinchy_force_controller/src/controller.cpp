#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include "joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "pinchy_force_controller/law.hpp"
#include "pinchy_motion_interfaces/srv/configure_force.hpp"
#include "pinchy_motion_interfaces/msg/force_sample.hpp"
#include "pinchy_motion_interfaces/msg/force_control_state.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace pinchy_force_controller {
using Configure=pinchy_motion_interfaces::srv::ConfigureForce;
using Feedback=pinchy_motion_interfaces::msg::ForceSample;
using Status=pinchy_motion_interfaces::msg::ForceControlState;
using Base=joint_trajectory_controller::JointTrajectoryController;
using Q=std::array<double,6>;
static double mono(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
struct Plan {Configure::Request request; Limits limits;};

class ForceTrajectoryController:public Base {
  std::shared_ptr<Plan> pending_,plan_;
  std::shared_ptr<Feedback> latest_feedback_;
  realtime_tools::RealtimeBuffer<Sample> sensor_;
  rclcpp::Subscription<Feedback>::SharedPtr sensor_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr applied_sub_;
  realtime_tools::RealtimeBuffer<Q> applied_;
  std::atomic<bool> hardware_ready_{false},applied_valid_{false};
  rclcpp::Service<Configure>::SharedPtr configure_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  Law law_;
  RealtimeGoalHandlePtr force_goal_;
  bool engaged_=false,consumed_=false,have_previous_=false;
  Q previous_{},previous_velocity_{};
  std::atomic<bool> clear_{false},active_{false};
  std::atomic<int> phase_{0},error_{0};
  std::atomic<double> offset_{0},velocity_{0},progress_{0};
  std::uint64_t last_sequence_=0;std::string sensor_session_;

  Sample sample_from(const Feedback &r,const Plan &p)const{
    const auto &q=p.request;Sample s;
    s.valid=r.valid&&r.hardware==q.hardware&&r.session_id==q.session_id&&r.profile_id==q.profile_id&&r.calibration_id==q.calibration_id;
    s.at=r.acquired_monotonic;s.voltage=r.voltage;s.raw=r.raw_voltage;s.contact=r.contact;s.overload=r.overload;return s;
  }

  static bool finite_vector(const std::vector<double>& values){for(auto v:values)if(!std::isfinite(v))return false;return true;}
  void validate(const Configure::Request &r){
    const auto n=r.times.size(),m=r.offsets.size();
    if(r.token.empty()||r.token.size()>64||r.nominal.joint_names!=params_.joints||r.nominal.points.size()<2||r.nominal.points.size()>3000||n<2||n>2001||m<3||m>32||r.positions.size()!=n*m*6)throw std::runtime_error("Invalid bounded force envelope dimensions/order");
    if(!finite_vector(r.times)||!finite_vector(r.offsets)||!finite_vector(r.positions)||r.times.front()!=0||r.times.back()>120||r.offsets.front()<-.012||r.offsets.back()>.002||r.offsets.front()>=0||r.offsets.back()<=0||std::find(r.offsets.begin(),r.offsets.end(),0.)==r.offsets.end())throw std::runtime_error("Invalid checked force time/travel bounds");
    for(size_t i=1;i<n;++i)if(r.times[i]<=r.times[i-1])throw std::runtime_error("Force times must increase");
    for(size_t i=1;i<m;++i)if(r.offsets[i]<=r.offsets[i-1])throw std::runtime_error("Force offsets must increase");
    if(r.session_id.empty()||r.profile_id.empty()||!(0<r.overload_below_v&&r.overload_below_v<r.target_low_v&&r.target_low_v<r.target_high_v&&r.target_high_v<r.contact_below_v&&r.contact_below_v<4.096))throw std::runtime_error("Invalid force sensor identity/bands");
    for(auto value:{r.seek_speed,r.correction_speed,r.correction_acceleration,r.gain,r.stale_s,r.acquire_timeout,r.recovery_timeout})if(!std::isfinite(value)||value<=0)throw std::runtime_error("Force limits must be finite positive");
    if(!std::isfinite(r.press_after_touch_m)||r.press_after_touch_m<0||r.press_after_touch_m>.004||!std::isfinite(r.drawing_window_s)||(r.drawing_window_s!=0&&(r.drawing_window_s<.1||r.drawing_window_s>1.)))throw std::runtime_error("Press after touch must be 0..4 mm and the drawing window 0.1..1 s");
    if(r.seek_speed>.002||r.correction_speed>.001||r.correction_acceleration>.01||r.gain>.01||r.stale_s>.15||r.acquire_timeout>90||r.recovery_timeout>10)throw std::runtime_error("Force control limits exceed commissioning envelope");
    for(size_t j=0;j<6;++j){
      if(!std::isfinite(r.lower[j])||!std::isfinite(r.upper[j])||r.lower[j]>=r.upper[j]||!std::isfinite(r.velocity[j])||!std::isfinite(r.acceleration[j])||r.velocity[j]<=0||r.velocity[j]>1.61||r.acceleration[j]<=0||r.acceleration[j]>7.)throw std::runtime_error("Invalid checked joint bounds/rates");
      for(size_t k=j;k<r.positions.size();k+=6)if(r.positions[k]<r.lower[j]||r.positions[k]>r.upper[j])throw std::runtime_error("Force grid exceeds joint bounds");
    }
    double last=-1;
    for(const auto &p:r.nominal.points){
      const double t=rclcpp::Duration(p.time_from_start).seconds();
      if(p.positions.size()!=6||p.velocities.size()!=6||p.accelerations.size()!=6||!finite_vector(p.positions)||!finite_vector(p.velocities)||!finite_vector(p.accelerations)||t<=last)throw std::runtime_error("Invalid nominal force trajectory");
      last=t;
    }
    if(std::abs(last-r.times.back())>1e-7)throw std::runtime_error("Envelope/trajectory duration mismatch");
  }
  bool matches(const trajectory_msgs::msg::JointTrajectory &t)const{
    const auto &expected=plan_->request.nominal;
    if(t.joint_names!=expected.joint_names||t.points.size()!=expected.points.size())return false;
    for(size_t k=0;k<t.points.size();++k){const auto &a=t.points[k],&b=expected.points[k];
      if(a.time_from_start!=b.time_from_start||a.positions!=b.positions||a.velocities!=b.velocities||a.accelerations!=b.accelerations)return false;
    }return true;
  }
  bool constant_hold(const trajectory_msgs::msg::JointTrajectory &t){
    if(t.points.empty())return false;
    const auto accepted=*applied_.readFromRT();
    bool previous=true,applied=applied_valid_.load()&&plan_&&plan_->request.hardware;
    for(const auto &p:t.points){if(p.positions.size()!=6)return false;for(size_t j=0;j<6;++j){previous=previous&&std::abs(p.positions[j]-previous_[j])<=1e-6;applied=applied&&std::abs(p.positions[j]-accepted[j])<=1e-6;}for(auto v:p.velocities)if(std::abs(v)>1e-9)return false;for(auto a:p.accelerations)if(std::abs(a)>1e-9)return false;}
    if(!previous&&!applied)return false;
    return true;
  }
  Q grid(double time,double offset)const{
    const auto &r=plan_->request;const size_t m=r.offsets.size();
    auto bracket=[](const auto &a,double x){return std::min(a.size()-2,static_cast<size_t>(std::max<std::ptrdiff_t>(0,std::upper_bound(a.begin(),a.end(),x)-a.begin()-1)));};
    const auto i=bracket(r.times,time),k=bracket(r.offsets,offset);
    const double a=std::clamp((time-r.times[i])/(r.times[i+1]-r.times[i]),0.,1.),b=std::clamp((offset-r.offsets[k])/(r.offsets[k+1]-r.offsets[k]),0.,1.);
    Q out{};for(size_t j=0;j<6;++j){auto at=[&](size_t ti,size_t oi){return r.positions[(ti*m+oi)*6+j];};out[j]=(1-a)*((1-b)*at(i,k)+b*at(i,k+1))+a*((1-b)*at(i+1,k)+b*at(i+1,k+1));}return out;
  }
  void abort_force(){
    const auto goal=*rt_active_goal_.readFromRT();
    if(goal){auto result=std::make_shared<FollowJTrajAction::Result>();result->error_code=FollowJTrajAction::Result::PATH_TOLERANCE_VIOLATED;result->error_string=error_name(law_.error);goal->setAborted(result);rt_active_goal_.writeFromNonRT(RealtimeGoalHandlePtr());rt_has_pending_goal_=false;}
    auto hold=set_hold_position();hold->header.frame_id.clear();hold->points[0].positions.assign(previous_.begin(),previous_.end());new_trajectory_msg_.initRT(hold);
  }
public:
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &s)override{
    const auto result=Base::on_configure(s);if(result!=controller_interface::CallbackReturn::SUCCESS)return result;
    if(params_.joints.size()!=6||params_.command_interfaces!=std::vector<std::string>{"position"})return controller_interface::CallbackReturn::ERROR;
    configure_=get_node()->create_service<Configure>("~/configure_force",[this](const std::shared_ptr<Configure::Request> r,std::shared_ptr<Configure::Response> out){
      try{
        if(r->command=="clear"){
          if(active_.load())throw std::runtime_error("Force operation active; Stop/hold before clearing");
          clear_.store(true);std::atomic_store(&pending_,std::shared_ptr<Plan>());out->success=true;out->message="Force envelope cleared";return;
        }
        if(r->command!="configure"||active_.load())throw std::runtime_error("Stop/finish current force operation before configuring");
        validate(*r);auto p=std::make_shared<Plan>();p->request=*r;
        auto &l=p->limits;l.low=r->target_low_v;l.high=r->target_high_v;l.contact=r->contact_below_v;l.overload=r->overload_below_v;l.release=std::min(.06,.5*(r->contact_below_v-r->overload_below_v));l.seek=r->seek_speed;l.speed=r->correction_speed;l.accel=r->correction_acceleration;l.gain=r->gain;l.stale=r->stale_s;l.acquire_timeout=r->acquire_timeout;l.recovery_timeout=r->recovery_timeout;l.press=r->press_after_touch_m;if(r->drawing_window_s>0)l.window=r->drawing_window_s;l.min_offset=r->offsets.front();l.max_offset=r->offsets.back();
        auto last=std::atomic_load(&latest_feedback_);
        if(!last)throw std::runtime_error("Fresh typed force sample required before arming");
        auto sample=sample_from(*last,*p);
        if(!sample.valid||mono()-sample.at>p->limits.stale)throw std::runtime_error("Fresh matching sensor required before arming");
        std::atomic_store(&pending_,p);sensor_.writeFromNonRT(sample);out->success=true;out->message="Single-use checked force envelope armed";
      }catch(const std::exception &e){out->success=false;out->message=e.what();}
    });
    sensor_sub_=get_node()->create_subscription<Feedback>("/pinchy_force/sample",rclcpp::QoS(1),[this](const Feedback &r){
      std::atomic_store(&latest_feedback_,std::make_shared<Feedback>(r));
      auto p=std::atomic_load(&pending_);Sample s;
      if(p)s=sample_from(r,*p);
      sensor_.writeFromNonRT(s);
    });
    safety_sub_=get_node()->create_subscription<std_msgs::msg::String>("/arm_safety/status",rclcpp::QoS(1).transient_local(),[this](const std_msgs::msg::String &s){hardware_ready_.store(s.data=="READY");});
    applied_sub_=get_node()->create_subscription<sensor_msgs::msg::JointState>("/arm_safety/held_positions",rclcpp::QoS(1).transient_local(),[this](const sensor_msgs::msg::JointState &s){Q q{};for(size_t j=0;j<6;++j){auto it=std::find(s.name.begin(),s.name.end(),params_.joints[j]);if(it==s.name.end())return;const auto i=it-s.name.begin();if(static_cast<size_t>(i)>=s.position.size()||!std::isfinite(s.position[i]))return;q[j]=s.position[i];}applied_.writeFromNonRT(q);applied_valid_.store(true);});
    status_=get_node()->create_publisher<Status>("~/force_state",rclcpp::QoS(1).transient_local());
    status_timer_=get_node()->create_wall_timer(std::chrono::milliseconds(50),[this](){Status s;auto p=std::atomic_load(&pending_);s.token=p?p->request.token:"";s.phase=phase_name(static_cast<Phase>(phase_.load()));s.error=error_name(error_.load());s.normal_offset=offset_.load();s.normal_velocity=velocity_.load();s.trajectory_time=progress_.load();s.active=active_.load();status_->publish(s);});
    return result;
  }
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &s)override{
    engaged_=consumed_=have_previous_=false;law_=Law{};return Base::on_activate(s);
  }
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &s)override{
    active_=false;engaged_=false;law_.phase=Phase::idle;return Base::on_deactivate(s);
  }
  controller_interface::return_type update(const rclcpp::Time &time,const rclcpp::Duration &period)override{
    const auto pending=std::atomic_load(&pending_);
    if(clear_.exchange(false)){engaged_=false;consumed_=false;plan_.reset();force_goal_.reset();law_=Law{};}
    if(pending&&pending!=plan_&&!engaged_){plan_=pending;consumed_=false;law_=Law{};law_.limits=plan_->limits;law_.phase=Phase::armed;}
    if(joint_command_interface_.empty()||joint_command_interface_[0].size()!=6)return Base::update(time,period);
    if(!have_previous_){for(size_t j=0;j<6;++j)previous_[j]=joint_command_interface_[0][j].get().get_value();have_previous_=true;}
    auto incoming=*new_trajectory_msg_.readFromRT();
    auto current=current_trajectory_?current_trajectory_->get_trajectory_msg():nullptr;
    if(incoming&&incoming!=current){
      const auto &frame=incoming->header.frame_id;
      if(frame.rfind("force:",0)==0){
        if(!plan_||frame!="force:"+plan_->request.token||consumed_||!matches(*incoming)){engaged_=true;law_.fail(8);abort_force();}
        else{consumed_=true;engaged_=true;previous_velocity_.fill(0.);force_goal_=*rt_active_goal_.readFromRT();law_.start();}
      }else if(engaged_&&(*rt_active_goal_.readFromRT())){
        if(scaling_factor_cmd_.load()==0&&constant_hold(*incoming)){engaged_=false;}
        else{law_.fail(7);abort_force();}
      }
    }
    const double dt=period.seconds();
    if(engaged_){
      if(plan_&&plan_->request.hardware&&!hardware_ready_.load()&&law_.phase!=Phase::fault){law_.fail(7);abort_force();}
      if(force_goal_&&force_goal_->gh_->is_canceling()&&law_.phase!=Phase::fault){law_.fail(7);abort_force();}
      if(plan_&&law_.phase!=Phase::unloading&&law_.phase!=Phase::complete&&law_.phase!=Phase::fault&&!(*rt_active_goal_.readFromRT())&&progress_.load()<plan_->request.times.back()-1e-6){law_.fail(7);abort_force();}
      if(scaling_factor_cmd_.load()==0&&law_.phase!=Phase::fault){law_.fail(7);abort_force();}
      const bool done=rt_is_holding_.load()&&law_.phase==Phase::drawing;
      if(law_.phase!=Phase::fault)law_.step(*sensor_.readFromRT(),mono(),dt,done);
      if(law_.phase==Phase::fault){abort_force();scaling_factor_.store(0.);}
      else scaling_factor_.store(scaling_factor_cmd_.load()*law_.scale);
    }else scaling_factor_.store(scaling_factor_cmd_.load());
    // Suppress only the nominal state publication; publish the actual combined
    // reference once below. JTC keeps its action/cancel/tolerance machinery.
    auto publisher=std::move(state_publisher_);
    const auto result=Base::update(time,period);state_publisher_=std::move(publisher);
    Q output{},v{};for(size_t j=0;j<6;++j)output[j]=joint_command_interface_[0][j].get().get_value();
    if(engaged_){
      if(law_.phase!=Phase::fault){
        const double t=law_.phase==Phase::unloading?plan_->request.times.back():std::clamp(rclcpp::Duration(state_desired_.time_from_start).seconds()+update_period_.seconds(),0.,plan_->request.times.back());
        progress_.store(t);const auto corrected=grid(t,law_.offset),nominal=grid(t,0.);
        // December 9 (14:05): the correction is linear between checked grid rows, so its joint rate steps
        // at each row; with a steady 1.7 mm offset that step read as over the acceleration limit and
        // stopped the stroke. The combined command is now rate- and acceleration-limited to the checked
        // joint limits (it lags the exact sum by a fraction of a degree at those steps); it still fails
        // if it would leave the joint bounds or lag the exact sum by more than `lag_limit`.
        constexpr double lag_limit=.01;   // rad (~0.6 deg)
        for(size_t j=0;j<6;++j){
          const double want=output[j]+corrected[j]-nominal[j],vmax=plan_->request.velocity[j],amax=plan_->request.acceleration[j];
          double rate=std::clamp((want-previous_[j])/dt,previous_velocity_[j]-amax*dt,previous_velocity_[j]+amax*dt);
          rate=std::clamp(rate,-vmax,vmax);output[j]=previous_[j]+rate*dt;v[j]=rate;
          if(!std::isfinite(want)||!std::isfinite(output[j])||output[j]<plan_->request.lower[j]||output[j]>plan_->request.upper[j]||std::abs(want-output[j])>lag_limit)law_.fail(6);
        }
      }
      if(law_.phase==Phase::fault){output=previous_;v.fill(0.);abort_force();scaling_factor_.store(0.);}
      for(size_t j=0;j<6;++j){
        joint_command_interface_[0][j].get().set_value(output[j]);
        last_commanded_state_.positions[j]=output[j];state_desired_.positions[j]=output[j];
        if(state_desired_.velocities.size()==6)state_desired_.velocities[j]=v[j];
        if(state_desired_.accelerations.size()==6)state_desired_.accelerations[j]=(v[j]-previous_velocity_[j])/dt;
        state_error_.positions[j]=output[j]-state_current_.positions[j];
        if(state_error_.velocities.size()==6&&state_current_.velocities.size()==6)state_error_.velocities[j]=v[j]-state_current_.velocities[j];
      }
      if(law_.phase==Phase::complete)engaged_=false;
    }
    previous_=output;previous_velocity_=v;
    phase_.store(static_cast<int>(law_.phase));error_.store(law_.error);offset_.store(law_.offset);velocity_.store(law_.velocity);
    active_.store(engaged_&&law_.phase!=Phase::fault);
    // Existing Stop clients interpret scaling=0 as an external pause ACK.
    // Contact acquisition has its own explicit force_state; do not mislabel it
    // as a user Stop and make the shared gateway reject its own operation.
    const double internal_scale=scaling_factor_.load();
    scaling_factor_.store(scaling_factor_cmd_.load());
    publish_state(time,state_desired_,state_current_,state_error_);
    scaling_factor_.store(internal_scale);
    return result;
  }
};
}
PLUGINLIB_EXPORT_CLASS(pinchy_force_controller::ForceTrajectoryController,controller_interface::ControllerInterface)
