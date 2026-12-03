#include "optimizer/poly_traj_optimizer.hpp"
#include "optimizer/fixed_arm_projection.hpp"
#include "optimizer/four_wheel_constraint.hpp"
#include "optimizer/shared_progress.hpp"
#include <mm_model/wheel_kinematics.hpp>
#include <algorithm>
#include <chrono>
#include <numeric>

namespace remani_planner
{
  void PolyTrajOptimizer::setParam(rclcpp::Node::SharedPtr &nh, const std::shared_ptr<GridMap> &map, const std::shared_ptr<MMConfig> &mm_config){
    grid_map_ = map;
    map_resolution_ = grid_map_->getResolution();

    mm_config_ = mm_config;
    max_vel_ = mm_config_->getBaseMaxVel();
    max_acc_ = mm_config_->getBaseMaxAcc();
    manipulator_config_ = mm_config_->getManiConfig();
    T_q_0_ = mm_config_->getTq0();
    manipulator_link_pts_ = mm_config_->getLinkPoint();

    nh->get_parameter_or("optimization.constrain_points_perPiece", cps_num_prePiece_, -1);
    nh->get_parameter_or("optimization.weight_obstacle", wei_obs_, -1.0);
    nh->get_parameter_or("optimization.weight_base_feasibility", wei_feas_, -1.0);
    nh->get_parameter_or("optimization.weight_time", wei_time_, -1.0);
    wei_mani_obs_ = wei_obs_ / 5.0;
    nh->get_parameter_or("optimization.weight_manipulator_self", wei_mani_self_, -1.0);
    nh->get_parameter_or("optimization.weight_manipulator_feasibility", wei_mani_feas_, -1.0);

    nh->get_parameter_or("optimization.dense_sample_resolution", dense_sample_resolution_, -1);

    nh->get_parameter_or("optimization.safe_margin", safe_margin_, 0.1);
    nh->get_parameter_or("optimization.safe_margin_mani", safe_margin_mani_, 0.1);
    nh->get_parameter_or("optimization.self_safe_margin", self_safe_margin_, 0.1);
    nh->get_parameter_or("optimization.ground_safe_dis", ground_safe_dis_, 0.1);
    nh->get_parameter_or("optimization.ground_safe_margin", ground_safe_margin_, 0.1);
    nh->get_parameter_or("optimization.mobile_base_opt_gear", opt_gear_, true);
    nh->get_parameter_or("optimization.four_wheel_min_turning_radius",four_wheel_min_turning_radius_,0.);
    nh->get_parameter_or("optimization.collision_cost_index",collision_cost_index_,true);
    nh->get_parameter_or("optimization.solve_budget_ms",solve_budget_ms_,0.);
    nh->get_parameter_or("optimization.check_initial_gradient",check_initial_gradient_,false);
    bool timing_enabled=false;nh->get_parameter_or("coupled_time_scaling.enabled",timing_enabled,false);
    nh->get_parameter_or("coupled_time_scaling.max_scale",candidate_max_time_scale_,1.);
    if(!timing_enabled)candidate_max_time_scale_=1.;
    if(!std::isfinite(candidate_max_time_scale_) || candidate_max_time_scale_<1.)
      throw std::invalid_argument("invalid candidate time scaling bound");
    std::vector<double> wheel_positions;
    double planning_yaw=0.,steer_rate=0.;
    nh->get_parameter("controller.wheel_positions",wheel_positions);
    nh->get_parameter_or("mm.planning_frame_yaw_in_base_rad",planning_yaw,0.);
    nh->get_parameter_or("validation.steer_rate",steer_rate,M_PI_2);
    four_wheel_geometry_valid_=wheel_positions.size()==8 && std::isfinite(planning_yaw) &&
        std::isfinite(steer_rate) && steer_rate>0.;
    if(four_wheel_geometry_valid_) {
      const double c=std::cos(planning_yaw),s=std::sin(planning_yaw);
      for(int i=0;i<4;++i) {
        const double x=wheel_positions[2*i],y=wheel_positions[2*i+1];
        four_wheel_geometry_valid_=four_wheel_geometry_valid_ && std::isfinite(x) && std::isfinite(y);
        four_wheel_positions_[2*i]=c*x+s*y;four_wheel_positions_[2*i+1]=-s*x+c*y;
      }
      four_wheel_steer_rate_=.9*steer_rate;
    }

    nh->get_parameter_or("mm.mobile_base_dof", mobile_base_dof_, -1);
    nh->get_parameter_or("mm.mobile_base_non_singul_vel", non_singul_v_, -1.0);
    nh->get_parameter_or("mm.mobile_base_max_wheel_omega", max_wheel_omega_, -1.0);
    nh->get_parameter_or("mm.mobile_base_max_wheel_alpha", max_wheel_alpha_, -1.0);
    nh->get_parameter_or("mm.mobile_base_wheel_base", mobile_base_wheel_base_, -1.0);
    nh->get_parameter_or("mm.mobile_base_wheel_radius", mobile_base_wheel_radius_, -1.0);
    nh->get_parameter_or("mm.mobile_base_length", mobile_base_length_, -1.0);
    nh->get_parameter_or("mm.mobile_base_width", mobile_base_width_, -1.0);
    nh->get_parameter_or("mm.mobile_base_height", mobile_base_height_, -1.0);
    nh->get_parameter_or("mm.mobile_base_check_radius", mobile_base_check_radius_, -1.0);

    nh->get_parameter_or("mm.manipulator_dof", manipulator_dof_, -1);
    nh->get_parameter_or("mm.manipulator_thickness", manipulator_thickness_, -1.0);
    
    std::vector<double> joint_pos_limit;
    nh->get_parameter("mm.manipulator_min_pos", joint_pos_limit);
    min_joint_pos_.resize(joint_pos_limit.size());
    for(unsigned int i = 0; i < joint_pos_limit.size(); i++){
        min_joint_pos_(i) = joint_pos_limit[i];
    }

    joint_pos_limit.clear();
    nh->get_parameter("mm.manipulator_max_pos", joint_pos_limit);
    max_joint_pos_.resize(joint_pos_limit.size());
    for(unsigned int i = 0; i < joint_pos_limit.size(); i++){
        max_joint_pos_(i) = joint_pos_limit[i];
    }
    nh->get_parameter_or("mm.manipulator_max_vel", max_joint_vel_, -1.0);
    nh->get_parameter_or("mm.manipulator_max_acc", max_joint_acc_, -1.0);

    firs_plot_ = true;

    B_h_ << 0.0, -1.0,
            1.0,  0.0;
    C_h_ = Eigen::MatrixXd::Zero(3, 4);
    C_h_.block(0, 0, 3, 3) = Eigen::Matrix3d::Identity();

    kino_a_star_.reset(new KinoAstar);
    kino_a_star_->setParam(nh, map, mm_config);
    // kino_a_star_->init();

    traj_dim_ = mobile_base_dof_ + manipulator_dof_;




  }

  /* main planning API */
  bool PolyTrajOptimizer::OptimizeTrajectory_lbfgs(const std::vector<Eigen::MatrixXd> &iniState_container, 
                                                    const std::vector<Eigen::MatrixXd> &finState_container,
                                                    const std::vector<Eigen::MatrixXd> &initInnerPts_container, 
                                                    const std::vector<Eigen::VectorXd> &initT_container, 
                                                    const std::vector<int> &singul_container,
                                                    std::vector<Eigen::MatrixXd> &optCps_container, 
                                                    std::vector<Eigen::MatrixXd> &optWps_container, 
                                                    std::vector<Eigen::VectorXd> &optT_container,
                                                    std::vector<Eigen::VectorXd> &optEECps_container){
    traj_num_ = initInnerPts_container.size();
    iniState_container_ = iniState_container;
    finState_container_ = finState_container;
    singul_container_ = singul_container;
    variable_num_ = 0;
    SnapOpt_container_.clear();
    piece_num_container_.clear();
    SnapOpt_container_.resize(traj_num_);
    piece_num_container_.resize(traj_num_);
    if (traj_num_ != (int)initT_container.size()){
      RCLCPP_ERROR(rclcpp::get_logger("remani"), "traj_num_ != initT_container.size()");
      return false;
    }

    int piece_num;
    int piece_num_all = 0;
    for(int i = 0; i < traj_num_; i++){
      //check
      if(initInnerPts_container[i].cols()==0){
        RCLCPP_ERROR(rclcpp::get_logger("remani"), "There is only a piece?");
        return false;
      }
      piece_num = initInnerPts_container[i].cols() + 1;
      piece_num_container_[i] = piece_num;
      piece_num_all += piece_num;

      //reset the start end max_vel_
      if(iniState_container_[i].col(1).head(2).norm() >= max_vel_){
        iniState_container_[i].col(1).head(2) = iniState_container_[i].col(1).head(2).normalized() * (max_vel_ - 1.0e-2);
      }
      if(finState_container_[i].col(1).head(2).norm() >= max_vel_){
        finState_container_[i].col(1).head(2) = finState_container_[i].col(1).head(2).normalized() * (max_vel_ - 1.0e-2);
      }

      if(iniState_container_[i].col(2).head(2).norm() >= max_acc_){
        iniState_container_[i].col(2).head(2) = iniState_container_[i].col(2).head(2).normalized() * (max_acc_ - 1.0e-2);
      }
      if(finState_container_[i].col(2).head(2).norm() >= max_acc_){
        finState_container_[i].col(2).head(2) = finState_container_[i].col(2).head(2).normalized() * (max_acc_ - 1.0e-2);
      }
      
      SnapOpt_container_[i].reset(piece_num);
      variable_num_ += traj_dim_ * (piece_num - 1); // inner pt
      variable_num_ += piece_num; // time allocation
    }
    
    variable_num_ += traj_dim_ * (traj_num_ - 1); // gear pos
    variable_num_ += 1 * (traj_num_ - 1); // gear angle

    Eigen::VectorXd x;
    x.resize(variable_num_);
    int offset = 0;
    // inner pt
    for(int i = 0; i < traj_num_; i++){
      memcpy(x.data() + offset, initInnerPts_container[i].data(), initInnerPts_container[i].size() * sizeof(x[0]));
      offset += initInnerPts_container[i].size();
    }
    // time allocation
    Eigen::VectorXd initT;
    int offset_temp = 0;
    initT.resize(piece_num_all);
    for(int i = 0; i < traj_num_; i++){
      memcpy(x.data() + offset, initT_container[i].data(), initT_container[i].size() * sizeof(x[0]));
      memcpy(initT.data() + offset_temp, initT_container[i].data(), initT_container[i].size() * sizeof(initT[0]));
      offset += initT_container[i].size();
      offset_temp += initT_container[i].size();
    }
    Eigen::Map<Eigen::VectorXd> Vt(x.data() + offset - piece_num_all, piece_num_all);
    RealT2VirtualT(initT, Vt);
    // gear pos
    for(int i = 0; i < traj_num_ - 1; i++){
      memcpy(x.data() + offset, finState_container_[i].col(0).data(), traj_dim_ * sizeof(x[0]));
      offset += traj_dim_;
    }
    // gear angle
    Eigen::Map<Eigen::VectorXd> angles(x.data() + offset, traj_num_ - 1);
    for(int i = 0; i < traj_num_ - 1; i++){
      Eigen::Vector2d gearv = finState_container_[i].col(1).head(2);
      angles[i] = std::atan2(gearv[1], gearv[0]);
    }
    
    lbfgs::lbfgs_parameter_t lbfgs_params;
    lbfgs_params.mem_size = 256;
    lbfgs_params.g_epsilon = 0.0;
    lbfgs_params.delta = external_kinematics_ ? 0. : 1e-3;
    lbfgs_params.max_iterations = 1000;

    double final_cost;
    
    iter_num_ = 0;
    solve_wall_s_=check_wall_s_=0.;
    solve_budget_hit_=false;
    solve_geometry_stop_=false;
    force_stop_type_ = DONT_STOP;

    // Explicit offline diagnostic. It runs before the solve timer and is never
    // enabled by the runtime configuration. Check every waypoint/time variable.
    if(check_initial_gradient_) {
      const auto check_begin=std::chrono::steady_clock::now();
      Eigen::VectorXd analytic(variable_num_),scratch(variable_num_);
      const double value=costFunctionCallback(this,x,analytic);
      const std::array<double,4> epsilon_scales{1e-6,1e-7,1e-8,1e-9};
      std::array<double,4> maximum_errors{};
      for(int i=0;i<variable_num_;++i) {
        for(size_t scale=0;scale<epsilon_scales.size();++scale) {
          const double epsilon=epsilon_scales[scale]*std::max(1.,std::abs(x[i]));
          Eigen::VectorXd plus=x,minus=x;plus[i]+=epsilon;minus[i]-=epsilon;
          const double numeric=(costFunctionCallback(this,plus,scratch)-costFunctionCallback(this,minus,scratch))/(2.*epsilon);
          const double error=std::abs(numeric-analytic[i])/(1.+std::abs(numeric)+std::abs(analytic[i]));
          maximum_errors[scale]=std::max(maximum_errors[scale],error);
          RCLCPP_INFO(rclcpp::get_logger("remani_gradient"),"variable=%d epsilon_scale=%.1e x=%.9g analytic=%.9g numeric=%.9g relative_error=%.9g",i,epsilon_scales[scale],x[i],analytic[i],numeric,error);
        }
      }
      costFunctionCallback(this,x,scratch);iter_num_=0;
      RCLCPP_INFO(rclcpp::get_logger("remani_gradient"),"initial_cost=%.9g max_relative_error=%.9g epsilon_1e7_max=%.9g epsilon_1e8_max=%.9g epsilon_1e9_max=%.9g diagnostic_wall_s=%.6f",value,maximum_errors[0],maximum_errors[1],maximum_errors[2],maximum_errors[3],
        std::chrono::duration<double>(std::chrono::steady_clock::now()-check_begin).count());
    }

    /* ---------- optimize ---------- */
    // rclcpp::Time t1 = rclcpp::Clock(RCL_STEADY_TIME).now();
    const auto solve_start=std::chrono::steady_clock::now();
    solve_begin_=solve_start;
    int result;
    if(fixed_manipulator_) {
      struct Restricted {
        PolyTrajOptimizer *optimizer;
        FixedArmProjection projection;
        Eigen::VectorXd full,gradient;
      } restricted{this,FixedArmProjection(x,piece_num_container_),x,Eigen::VectorXd(variable_num_)};
      Eigen::VectorXd reduced=restricted.projection.gather(x);
      RCLCPP_INFO(rclcpp::get_logger("remani"),"fixed-arm optimization variables=%ld full_layout=%d",reduced.size(),variable_num_);
      auto cost=[](void *raw,const Eigen::VectorXd &z,Eigen::VectorXd &gradient) {
        auto &r=*static_cast<Restricted*>(raw);r.full=r.projection.expand(z);
        const double value=PolyTrajOptimizer::costFunctionCallback(r.optimizer,r.full,r.gradient);
        gradient=r.projection.gather(r.gradient);return value;
      };
      auto progress=[](void *raw,const Eigen::VectorXd &z,const Eigen::VectorXd &,double value,double step,int k,int ls) {
        auto &r=*static_cast<Restricted*>(raw);r.full=r.projection.expand(z);
        return PolyTrajOptimizer::earlyExitCallback(r.optimizer,r.full,r.gradient,value,step,k,ls);
      };
      result=lbfgs::lbfgs_optimize(reduced,final_cost,cost,nullptr,progress,&restricted,lbfgs_params);
      x=restricted.projection.expand(reduced);
    }else result = lbfgs::lbfgs_optimize(
        x,
        final_cost,
        PolyTrajOptimizer::costFunctionCallback,
        NULL,
        PolyTrajOptimizer::earlyExitCallback,
        this,
        lbfgs_params);
    // L-BFGS restores x after a rejected line search. Its last callback may
    // still describe a rejected trial, so regenerate the exact returned state.
    Eigen::VectorXd returned_gradient(variable_num_);
    final_cost=costFunctionCallback(this,x,returned_gradient);
    solve_wall_s_=std::chrono::duration<double>(std::chrono::steady_clock::now()-solve_start).count()-check_wall_s_;

    // printf("\033[32miter = %d, time = %5.3f(ms), \n\033[0m", iter_num_, (rclcpp::Clock(RCL_STEADY_TIME).now() - t1).seconds() * 1000.0);
    if(solve_geometry_stop_){
      RCLCPP_INFO(rclcpp::get_logger("remani"),"accepted iterate passed sampled source geometry; public kinematic/mesh validation remains required");
    }else if(solve_budget_hit_){
      RCLCPP_INFO(rclcpp::get_logger("remani"),"optimization budget reached after %.3f ms; candidate still requires source/public checks",solve_wall_s_*1000.);
    }else if((result != lbfgs::LBFGS_CONVERGENCE)&&(result != lbfgs::LBFGS_STOP)&&(result != lbfgs::LBFGSERR_MAXIMUMLINESEARCH)){
      RCLCPP_ERROR(rclcpp::get_logger("remani"), "The optimization result is : %s", lbfgs::lbfgs_strerror(result));      
    }else if(result == lbfgs::LBFGSERR_MAXIMUMLINESEARCH){
      RCLCPP_WARN(rclcpp::get_logger("remani"), "The optimization result is : %s", lbfgs::lbfgs_strerror(result));
    }else{
      RCLCPP_INFO(rclcpp::get_logger("remani"), "The optimization result is : %s", lbfgs::lbfgs_strerror(result));      
    }

    // test collision
    SingulTrajData singul_traj_data;
    double traj_start_time = 0;
    singul_traj_data.clearSingulTraj();
    for(unsigned int i = 0; i < singul_container.size(); ++i){
      singul_traj_data.addSingulTraj(SnapOpt_container_[i].getTraj(singul_container[i]), traj_start_time);
      traj_start_time = singul_traj_data.singul_traj.back().end_time;
    }
    bool good_traj = true;
    const auto check_start=std::chrono::steady_clock::now();
    good_traj = IsTrajSafe(singul_traj_data);
    check_wall_s_+=std::chrono::duration<double>(std::chrono::steady_clock::now()-check_start).count();
    if(result == lbfgs::LBFGSERR_INVALID_FUNCVAL){
      return false;
    }

    optCps_container.clear();
    optWps_container.clear();
    optT_container.clear();
    optEECps_container.clear();
    for(int i = 0; i < traj_num_; i++){
      optCps_container.push_back(cps_container_[i].points);
      optWps_container.push_back(SnapOpt_container_[i].getInitConstrainPoints(1));
      optT_container.push_back(SnapOpt_container_[i].get_T1());
    }

    return good_traj;
  }



  bool PolyTrajOptimizer::smoothedL1(const double &x, const double &mu, double &f, double &df){
    if (x < 0.0)
    {
      f=0;
      df=0;
      return false;
    }
    else if (x > mu)
    {
      f = x - 0.5 * mu;
      df = 1.0;
      return true;
    }
    else
    {
      const double xdmu = x / mu;
      const double sqrxdmu = xdmu * xdmu;
      const double mumxd2 = mu - 0.5 * x;
      f = mumxd2 * sqrxdmu * xdmu;
      df = sqrxdmu * ((-0.5) * xdmu + 3.0 * mumxd2 / mu);

      return true;
    }
  }

  bool PolyTrajOptimizer::smoothedMax3(const double &x, double &f, double &df){
    if (x < 0.0)
    {
      f=0;
      df=0;
      return false;
    }else{
      f = x * x * x;
      df = 3.0 * x * x;
      return true;
    }
  }

  bool PolyTrajOptimizer::smoothedLog(const double &x, const double &mu, double &l, double &grad){
    if (x <= -mu){
      l = 0.0;
      grad = 0.0;
      return false;
    }else if (x <= 0){
      double e1 = x + mu;
      double e1_2 = e1 * e1;
      double mu_4 = 1.0 / (mu * mu * mu * mu);
      l = 0.5 * e1_2 * e1 * (mu - x) * mu_4;
      grad = e1_2 * (mu - 2 * x) * mu_4;
      return true;
    }else if(x <= mu){
      double e2 = x - mu;
      double e2_2 = e2 * e2;
      double mu_4 = 1.0 / (mu * mu * mu * mu);
      l = 0.5 * (x + mu) * e2_2 * e2 * mu_4 + 1.0;
      grad = e2_2 * (mu + 2 * x) * mu_4;
      return true;
    }else{
      l = 1.0;
      grad = 0.0;
      return true;
    }
  }

  bool PolyTrajOptimizer::IsNotFeasibie(const SingulTrajData &traj_data, double t){
    Eigen::VectorXd vel, acc, jer;
    double pen;
    double feas_tol_percent_ = 0.05;

    vel = traj_data.getVel(t).head(2);
    acc = traj_data.getAcc(t).head(2);
    jer = traj_data.getJer(t).head(2);
    int singul = traj_data.getSingul(t);

    double aTv = acc.transpose() * vel;
    double aTBv = acc.transpose() * B_h_ * vel;
    double jTBv = jer.transpose() * B_h_ * vel;
    double v_norm = vel.norm();
    double vTv_inv = 1.0 / vel.squaredNorm(); // avoid siguality vel = 0
    double vTv_inv2 = vTv_inv * vTv_inv;

    // Check minimum speed
    // pen =  non_singul_v_ *  non_singul_v_ * (1.0 - feas_tol_percent_) * (1.0 - feas_tol_percent_) - vel.squaredNorm();
    // if(pen > 0.0){
    //   RCLCPP_WARN(rclcpp::get_logger("remani"), "%f min vel is not feasible at relative time %f! opt failed", vel.norm(), t);
    //   return true;
    // }

    double omega = aTBv * vTv_inv;
    // Check maximum rotation speed of the left wheel
    double wheel_omega_left = (2.0 * singul * v_norm - mobile_base_wheel_base_ * omega) / (2 * mobile_base_wheel_radius_);
    pen =  wheel_omega_left * wheel_omega_left - max_wheel_omega_ * max_wheel_omega_ * (1.0 + feas_tol_percent_) * (1.0 + feas_tol_percent_);
    if(pen > 0.0){
      RCLCPP_WARN(rclcpp::get_logger("remani"), "%f max left wheel omega is not feasible at relative time %f! opt failed", wheel_omega_left, t );
      return true;
    }

    // Check maximum rotation speed of the right wheel
    double wheel_omega_right = (2.0 * singul * v_norm + mobile_base_wheel_base_ * omega) / (2 * mobile_base_wheel_radius_);
    pen =  wheel_omega_right * wheel_omega_right - max_wheel_omega_ * max_wheel_omega_ * (1.0 + feas_tol_percent_) * (1.0 + feas_tol_percent_);
    if(pen > 0.0){
      RCLCPP_WARN(rclcpp::get_logger("remani"), "%f max right wheel omega is not feasible at relative time %f! opt failed", wheel_omega_right, t );
      return true;
    }

    // Check maximum rotational acceleration of the left wheel
    double alpha = jTBv * vTv_inv - 2.0 * aTBv * aTv * vTv_inv2;
    double wheel_alpha_left = (2.0 * singul * aTv / v_norm - mobile_base_wheel_base_ * alpha) / (2 * mobile_base_wheel_radius_);
    pen =  wheel_alpha_left * wheel_alpha_left - max_wheel_alpha_ * max_wheel_alpha_ * (1.0 + feas_tol_percent_) * (1.0 + feas_tol_percent_);
    if(pen > 0.0){
      RCLCPP_WARN(rclcpp::get_logger("remani"), "%f max left wheel alpha is not feasible at relative time %f! opt failed", wheel_alpha_left, t );
      return true;
    }

    // Check maximum acceleration of the right wheel
    double wheel_alpha_right = (2.0 * singul * aTv / v_norm + mobile_base_wheel_base_ * alpha) / (2 * mobile_base_wheel_radius_);
    pen =  wheel_alpha_right * wheel_alpha_right - max_wheel_alpha_ * max_wheel_alpha_ * (1.0 + feas_tol_percent_) * (1.0 + feas_tol_percent_);
    if(pen > 0.0){
      RCLCPP_WARN(rclcpp::get_logger("remani"), "%f max right wheel alpha is not feasible at relative time %f! opt failed", wheel_alpha_right, t );
      return true;
    }

    // Manipulator
    vel = traj_data.getVel(t).tail(manipulator_dof_);
    acc = traj_data.getAcc(t).tail(manipulator_dof_);
    if(vel.lpNorm<Eigen::Infinity>() - max_joint_vel_ * (1.0 + feas_tol_percent_) > 0){
      RCLCPP_WARN(rclcpp::get_logger("remani"), "mani vel %f is not feasible at relative time %f! opt failed", vel.lpNorm<Eigen::Infinity>(), t);
      return true;
    }

    if(acc.lpNorm<Eigen::Infinity>() - max_joint_acc_ * (1.0 + feas_tol_percent_) > 0){
      RCLCPP_WARN(rclcpp::get_logger("remani"), "mani acc %f is not feasible at relative time %f! opt failed", acc.lpNorm<Eigen::Infinity>(), t);
      return true;
    }

    return false;
  }

  bool PolyTrajOptimizer::candidateTimingLowerBound(const SingulTrajData &traj) const {
    if(!std::isfinite(traj.duration) || traj.duration<=0. ||
        traj.duration/.002>std::numeric_limits<int>::max()-1)return false;
    const double scale=candidate_max_time_scale_,square=scale*scale;
    const int count=std::max(1,int(std::ceil(traj.duration/.002)));
    std::array<double,4> previous_steer{},previous_speed{};bool first=true;
    std::vector<double> times;times.reserve(count+1);
    for(int sample=0;sample<=count;++sample)times.push_back(sample*traj.duration/count);
    double boundary=0.;
    for(const auto &segment:traj.singul_traj){
      for(double duration:segment.traj.getDurations()){
        if(!std::isfinite(duration) || duration<=0.)return false;
        boundary+=duration;times.push_back(std::min(boundary,traj.duration));
      }
    }
    std::sort(times.begin(),times.end());
    times.erase(std::unique(times.begin(),times.end(),[](double a,double b){return std::abs(a-b)<1e-10;}),times.end());
    double previous_time=0.;
    for(size_t sample=0;sample<times.size();++sample){
      if(sample%256==0 && solve_budget_ms_>0. &&
          std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-solve_begin_).count()>=solve_budget_ms_)return false;
      const double time=times[sample],dt=time-previous_time;
      const auto p=traj.getPos(time),v=traj.getVel(time),a=traj.getAcc(time),j=traj.getJer(time);
      if(!p.allFinite() || !v.allFinite() || !a.allFinite() || !j.allFinite())return false;
      // A direction segment uses its planar tangent to define base heading.
      // Time dilation cannot regularize a vanishing tangent inside it.
      if(v.head(2).norm()<1e-6)return false;
      for(int joint=0;joint<manipulator_dof_;++joint){
        if(p[mobile_base_dof_+joint]<min_joint_pos_[joint] || p[mobile_base_dof_+joint]>max_joint_pos_[joint])return false;
      }
      if(v.head(2).norm()>max_vel_*scale || v.tail(manipulator_dof_).lpNorm<Eigen::Infinity>()>max_joint_vel_*scale ||
          a.tail(manipulator_dof_).lpNorm<Eigen::Infinity>()>max_joint_acc_*square)return false;
      const int direction=traj.getSingul(time);
      const auto rates=risk_mm::fourWheelDifferentials(v.head(2),a.head(2),j.head(2),direction,four_wheel_positions_,mobile_base_wheel_radius_);
      if(!rates.squared.allFinite())return false;
      for(int wheel=0;wheel<4;++wheel){
        if(rates.squared[3*wheel]>std::pow(max_wheel_omega_*scale,2) ||
            rates.squared[3*wheel+1]>std::pow(max_wheel_alpha_*square,2) ||
            rates.squared[3*wheel+2]>std::pow(four_wheel_steer_rate_*scale,2))return false;
      }
      const double omega=(v[0]*a[1]-v[1]*a[0])/(v.head(2).squaredNorm()+1e-12);
      const auto wheels=mm_model::inverse(direction*v.head(2).norm(),0.,omega,four_wheel_positions_,
          mobile_base_wheel_radius_,std::numeric_limits<double>::infinity(),previous_steer);
      if(!first)for(int wheel=0;wheel<4;++wheel){
        if(std::abs(wheels.steer[wheel]-previous_steer[wheel])>four_wheel_steer_rate_*scale*dt ||
            std::abs(wheels.speed[wheel]-previous_speed[wheel])>max_wheel_alpha_*square*dt)return false;
      }
      previous_steer=wheels.steer;previous_speed=wheels.speed;previous_time=time;first=false;
    }
    return true;
  }

  bool PolyTrajOptimizer::IsTrajSafe(const SingulTrajData &traj_data,bool log_failure){
    double dt = 0.01;
    double T_all = traj_data.duration;
    int i_end = floor(T_all / dt); // check all
    double t = 0.05;  //skip the start point
    // double t = 0.00;  //do not skip the start point
    int coll_type;
    for (int i = 5; i < i_end; i++){
      if(checkCollision(traj_data, t, coll_type)){
        if(coll_type == 0){
          if(log_failure)RCLCPP_WARN(rclcpp::get_logger("remani"), "car collision at time %f!", t);
        }else if (coll_type == 1){
          if(log_failure)RCLCPP_WARN(rclcpp::get_logger("remani"), "mani collision at time %f!", t);
        }else if (coll_type == 2){
          if(log_failure)RCLCPP_WARN(rclcpp::get_logger("remani"), "car-mani collision at time %f!", t);
        }else if (coll_type == 3){
          if(log_failure)RCLCPP_WARN(rclcpp::get_logger("remani"), "mani-mani collision at time %f!", t);
        }
        // RCLCPP_WARN(rclcpp::get_logger("remani"), "mm (%d) collision at time %f! opt failed", coll_type, t);
        return false;
      }

      if(!external_kinematics_ && IsNotFeasibie(traj_data, t))return false;
      
      t += dt;
    }
    return true;
  }

  bool PolyTrajOptimizer::checkCollision(const SingulTrajData &traj, double t, int &coll_type)
  {
    Eigen::VectorXd pos = traj.getPos(t);
    Eigen::VectorXd vel = traj.getVel(t);
    double yaw = traj.getCarAngle(t);
    return mm_config_->checkcollision(Eigen::Vector3d(pos(0), pos(1), yaw), pos.tail(manipulator_dof_), false, coll_type);
  }

  /* callbacks by the L-BFGS optimizer */
  double PolyTrajOptimizer::costFunctionCallback(void *instance,
                                       const Eigen::VectorXd &x,
                                       Eigen::VectorXd &g)
  {
    PolyTrajOptimizer *opt = reinterpret_cast<PolyTrajOptimizer *>(instance);
    double total_smoo_cost = 0, total_time_cost = 0;
    Eigen::VectorXd obs_feas_costs(6), total_obs_feas_costs(6); // car-obs mani-obs mm-mm car_feasible mani_feasible quratic_variance
    obs_feas_costs.setZero();
    total_obs_feas_costs.setZero();
    int offset = 0;
    
    // inner point
    std::vector<Eigen::Map<const Eigen::MatrixXd>> P_container;
    std::vector<Eigen::Map<Eigen::MatrixXd>> gradP_container;
    for(int trajid = 0; trajid < opt->traj_num_; trajid++){
      Eigen::Map<const Eigen::MatrixXd> P(x.data() + offset, opt->traj_dim_, opt->piece_num_container_[trajid] - 1);
      Eigen::Map<Eigen::MatrixXd>gradP(g.data() + offset, opt->traj_dim_, opt->piece_num_container_[trajid] - 1);
      offset += opt->traj_dim_ * (opt->piece_num_container_[trajid] - 1);
      gradP.setZero();
      P_container.push_back(P);
      gradP_container.push_back(gradP);
    }

    std::vector<Eigen::VectorXd> T_container; // real time
    std::vector<Eigen::VectorXd> gradT_container;
    std::vector<Eigen::Map<const Eigen::VectorXd>> t_container; // virtual time
    std::vector<Eigen::Map<Eigen::VectorXd>> gradt_container;
    for(int trajid = 0; trajid < opt->traj_num_; trajid++){
      int piece_num = opt->piece_num_container_[trajid];
      Eigen::Map<const Eigen::VectorXd> t(x.data() + offset, piece_num);
      Eigen::Map<Eigen::VectorXd> gradt(g.data() + offset, piece_num); 
      gradt.setZero();
      t_container.push_back(t);
      gradt_container.push_back(gradt);
      
      Eigen::VectorXd T(piece_num);
      opt->VirtualT2RealT(t, T);
      Eigen::VectorXd gradT(piece_num); 
      gradT.setZero();
      T_container.push_back(T);
      gradT_container.push_back(gradT);

      offset += piece_num;
    }

    // Ini/Fin Gear Pos
    std::vector<Eigen::Map<const Eigen::MatrixXd>> Gear_container;
    std::vector<Eigen::Map<Eigen::MatrixXd>> gradGear_container;
    for(int trajid = 0; trajid < opt->traj_num_ - 1; trajid++){
      Eigen::Map<const Eigen::MatrixXd> Gear(x.data() + offset, opt->traj_dim_, 1);
      Eigen::Map<Eigen::MatrixXd>gradGear(g.data() + offset, opt->traj_dim_, 1);
      offset += opt->traj_dim_;
      gradGear.setZero();
      // std::cout << "Gear: " << Gear.transpose() << "\n";
      Gear_container.push_back(Gear);
      gradGear_container.push_back(gradGear);
    }

    // gear angle
    Eigen::Map<const Eigen::VectorXd> Angles(x.data() + offset, opt->traj_num_ - 1);
    Eigen::Map<Eigen::VectorXd>gradAngles(g.data() + offset, opt->traj_num_ - 1);
    gradAngles.setZero();

    for(int trajid = 0; trajid < opt->traj_num_; trajid++){
      Eigen::MatrixXd IniS, FinS;
      IniS = opt->iniState_container_[trajid];
      FinS = opt->finState_container_[trajid];

      if(trajid > 0){
        double theta = Angles[trajid - 1];
        IniS.col(0) = Gear_container[trajid - 1];
        IniS.col(1).head(2) = Eigen::Vector2d(-opt->non_singul_v_ * cos(theta), -opt->non_singul_v_ * sin(theta)); 
      }
      if(trajid < opt->traj_num_ - 1){
        double theta = Angles[trajid];
        FinS.col(0) = Gear_container[trajid];
        FinS.col(1).head(2) = Eigen::Vector2d(opt->non_singul_v_ * cos(theta), opt->non_singul_v_ * sin(theta));
      }
      
      opt->SnapOpt_container_[trajid].generate(P_container[trajid], T_container[trajid], IniS, FinS);
      double smoo_cost = 0;
      opt->initAndGetSmoothnessGradCost2PT(trajid, gradT_container[trajid], smoo_cost); // Smoothness cost
      obs_feas_costs.setZero();
      opt->addPVAJGradCost2CT(trajid, gradT_container[trajid], obs_feas_costs, opt->cps_num_prePiece_); // Time int cost
      
      //Get gradT gradC
      total_smoo_cost += smoo_cost;
      total_obs_feas_costs += obs_feas_costs;
    }

    for(int trajid = 0; trajid < opt->traj_num_; trajid++){
      double time_cost = 0.0;
      Eigen::MatrixXd gradIni, gradFin;
      //waypoint
      opt->SnapOpt_container_[trajid].getGrad2TP(gradT_container[trajid], gradP_container[trajid], gradIni, gradFin);
      if(opt->opt_gear_){
        if(trajid > 0){
          double theta = Angles[trajid - 1];
          gradGear_container[trajid - 1] += gradIni.col(0);
          gradAngles[trajid - 1] += gradIni.topRows(2).col(1).transpose() * Eigen::Vector2d(opt->non_singul_v_ * sin(theta), -opt->non_singul_v_*cos(theta));
        }
        if(trajid < opt->traj_num_ - 1){
          double theta = Angles[trajid];
          gradGear_container[trajid] += gradFin.col(0);
          gradAngles[trajid] += gradFin.topRows(2).col(1).transpose() * Eigen::Vector2d(-opt->non_singul_v_ * sin(theta), opt->non_singul_v_*cos(theta));
        }
      }
      opt->VirtualTGradCost(T_container[trajid], t_container[trajid], gradT_container[trajid], gradt_container[trajid], time_cost);
      total_time_cost += time_cost;
    }
    double costall = total_smoo_cost + total_obs_feas_costs.sum() + total_time_cost;
    if(opt->iter_num_==0 || opt->solve_budget_hit_) {
      RCLCPP_DEBUG(rclcpp::get_logger("remani_objective"),
        "evaluation=%d smooth=%.9g base_obstacle=%.9g arm_obstacle=%.9g self=%.9g base_feasibility=%.9g arm_feasibility=%.9g variance=%.9g time=%.9g total=%.9g",
        opt->iter_num_,total_smoo_cost,total_obs_feas_costs[0],total_obs_feas_costs[1],
        total_obs_feas_costs[2],total_obs_feas_costs[3],total_obs_feas_costs[4],
        total_obs_feas_costs[5],total_time_cost,costall);
    }
    opt->iter_num_ += 1;

    return costall;
  }

  int PolyTrajOptimizer::earlyExitCallback(void *func_data,const Eigen::VectorXd &x,
                                    const Eigen::VectorXd &g,
                                    const double fx,
                                    const double step,
                                    const int k,
                                    const int ls)
  {
    PolyTrajOptimizer *opt = reinterpret_cast<PolyTrajOptimizer *>(func_data);

    opt->solve_budget_hit_=opt->solve_budget_ms_>0. &&
      std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-opt->solve_begin_).count()>=opt->solve_budget_ms_;
    if(opt->solve_budget_hit_ || opt->force_stop_type_ != DONT_STOP)return 1;
    // This callback runs only after an accepted line search. The MINCO
    // containers therefore describe x, not a rejected trial point.
    if(opt->external_kinematics_ && (k==1 || k%5==0)){
      SingulTrajData candidate;candidate.clearSingulTraj();double start=0.;
      for(size_t i=0;i<opt->SnapOpt_container_.size();++i){
        candidate.addSingulTraj(opt->SnapOpt_container_[i].getTraj(opt->singul_container_[i]),start);
        start=candidate.singul_traj.back().end_time;
      }
      const auto check_start=std::chrono::steady_clock::now();
      opt->solve_geometry_stop_=opt->candidateTimingLowerBound(candidate) && opt->IsTrajSafe(candidate,false);
      if(opt->solve_geometry_stop_ && opt->candidate_time_check_)
        opt->solve_geometry_stop_=opt->candidate_time_check_(candidate);
      opt->check_wall_s_+=std::chrono::duration<double>(std::chrono::steady_clock::now()-check_start).count();
      opt->solve_budget_hit_=opt->solve_budget_ms_>0. &&
          std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-opt->solve_begin_).count()>=opt->solve_budget_ms_;
      if(opt->solve_geometry_stop_){
        RCLCPP_INFO(rclcpp::get_logger("remani"),"sampled source geometry and timing lower bound reached at accepted iteration=%d evaluations=%d",k,opt->iter_num_);
        return 1;
      }
      if(opt->solve_budget_hit_)return 1;
    }
    return 0;
  }

  /* mappings between real world time and unconstrained virtual time */
  template <typename EIGENVEC>
  void PolyTrajOptimizer::RealT2VirtualT(const Eigen::VectorXd &RT, EIGENVEC &VT)
  {
    for (int i = 0; i < RT.size(); ++i)
    {
      VT(i) = RT(i) > 1.0 ? (sqrt(2.0 * RT(i) - 1.0) - 1.0)
                          : (1.0 - sqrt(2.0 / RT(i) - 1.0));
    }
  }

  template <typename EIGENVEC>
  void PolyTrajOptimizer::VirtualT2RealT(const EIGENVEC &VT, Eigen::VectorXd &RT)
  {
    for (int i = 0; i < VT.size(); ++i)
    {
      RT(i) = VT(i) > 0.0 ? ((0.5 * VT(i) + 1.0) * VT(i) + 1.0)
                          : 1.0 / ((0.5 * VT(i) - 1.0) * VT(i) + 1.0);
    }
  }

  template <typename EIGENVEC, typename EIGENVECGD>
  void PolyTrajOptimizer::VirtualTGradCost(
      const Eigen::VectorXd &RT, const EIGENVEC &VT,
      const Eigen::VectorXd &gdRT, EIGENVECGD &gdVT,
      double &costT)
  {
    for (int i = 0; i < VT.size(); ++i)
    {
      double gdVT2Rt;
      if (VT(i) > 0)
      {
        gdVT2Rt = VT(i) + 1.0;
      }
      else
      {
        double denSqrt = (0.5 * VT(i) - 1.0) * VT(i) + 1.0;
        gdVT2Rt = (1.0 - VT(i)) / (denSqrt * denSqrt);
      }

      gdVT(i) = (gdRT(i) + wei_time_) * gdVT2Rt;
    }

    costT = RT.sum() * wei_time_;
  }

  /* gradient and cost evaluation functions */
  template <typename EIGENVEC>
  void PolyTrajOptimizer::initAndGetSmoothnessGradCost2PT(const int trajid, EIGENVEC &gdT, double &cost)
  {
    SnapOpt_container_[trajid].initGradCost(gdT, cost);
  }

  template <typename EIGENVEC>
  void PolyTrajOptimizer::addPVAJGradCost2CT(const int trajid, EIGENVEC &gdT, Eigen::VectorXd &costs, const int &K){
    costs.setZero();
    int N = gdT.size();
    Eigen::VectorXd pos(traj_dim_), pos_next(traj_dim_), vel(traj_dim_), acc(traj_dim_), jer(traj_dim_), snap(traj_dim_);
    Eigen::VectorXd dense_pos(traj_dim_), dense_vel(traj_dim_), dense_acc(traj_dim_), dense_jer(traj_dim_), dense_sna(traj_dim_);
    Eigen::VectorXd gradp(traj_dim_), gradv(traj_dim_), grada(traj_dim_), gradj(traj_dim_), gradp_traj_piece(traj_dim_);
    Eigen::Matrix<double, 8, 1> beta0, beta1, beta2, beta3, beta4; 
    Eigen::Matrix<double, 8, 1> Densebeta0, Densebeta1, Densebeta2, Densebeta3, Densebeta4;
    double s1, s2, s3, s4, s5, s6, s7;
    double step, alpha;
    Eigen::MatrixXd gradViolaPc, gradViolaVc, gradViolaAc, gradViolaJc;
    Eigen::MatrixXd gradViolaVc_dense, gradViolaAc_dense, gradViolaJc_dense;
    gradViolaPc.resize(8, traj_dim_);
    gradViolaVc.resize(8, traj_dim_);
    gradViolaAc.resize(8, traj_dim_);
    gradViolaJc.resize(8, traj_dim_);
    gradViolaVc_dense.resize(8, traj_dim_);
    gradViolaAc_dense.resize(8, traj_dim_);
    gradViolaJc_dense.resize(8, traj_dim_);
    double gradViolaPt, gradViolaVt, gradViolaAt, gradViolaJt, gradViolaVt_dense, gradViolaAt_dense, gradViolaJt_dense;

    double omg, dense_omg;
    int i_dp = 0;

    for (int i = 0; i < N; ++i){
      
      Eigen::MatrixXd c;
      c.resize(8, traj_dim_);
      c = SnapOpt_container_[trajid].get_b().block(i * 8, 0, 8, traj_dim_);
      
      step = SnapOpt_container_[trajid].get_T1()(i) / K;
      s1 = 0.0;
      gradp_traj_piece.setZero();

      
      for (int j = 0; j <= K; ++j){
        s2 = s1 * s1;
        s3 = s2 * s1;
        s4 = s2 * s2;
        s5 = s4 * s1;
        s6 = s3 * s3;
        s7 = s6 * s1;
        beta0(0) = 1.0, beta0(1) = s1, beta0(2) = s2, beta0(3) = s3, beta0(4) = s4, beta0(5) = s5, beta0(6) = s6, beta0(7) = s7;
        beta1(0) = 0.0, beta1(1) = 1.0, beta1(2) = 2.0 * s1, beta1(3) = 3.0 * s2, beta1(4) = 4.0 * s3, beta1(5) = 5.0 * s4, beta1(6) = 6.0 * s5, beta1(7) = 7.0 * s6;
        beta2(0) = 0.0, beta2(1) = 0.0, beta2(2) = 2.0, beta2(3) = 6.0 * s1, beta2(4) = 12.0 * s2, beta2(5) = 20.0 * s3, beta2(6) = 30.0 * s4, beta2(7) = 42.0 * s5;
        beta3(0) = 0.0, beta3(1) = 0.0, beta3(2) = 0.0, beta3(3) = 6.0, beta3(4) = 24.0 * s1, beta3(5) = 60.0 * s2, beta3(6) = 120.0 * s3, beta3(7) = 210.0 * s4;
        beta4(0) = 0.0, beta4(1) = 0.0, beta4(2) = 0.0, beta4(3) = 0.0, beta4(4) = 24.0, beta4(5) = 120.0 * s1, beta4(6) = 360.0 * s2, beta4(7) = 840.0 * s3;
        alpha = 1.0 / K * j;
        pos = c.transpose() * beta0;
        vel = c.transpose() * beta1;
        acc = c.transpose() * beta2;
        jer = c.transpose() * beta3;
        snap = c.transpose() * beta4;

        omg = (j == 0 || j == K) ? 0.5 : 1.0;
        cps_container_[trajid].points.col(i_dp) = pos;
        // collision
        gradp.setZero();
        gradv.setZero();
        double cost_car = 0;
        double cost_mani = 0;
        double cost_self = 0;
        
        if(obstacleGradCostforMM(i_dp, pos, vel, trajid, gradp, gradv, cost_car, cost_mani, cost_self))
        {
          gradp_traj_piece += gradp;
          gradViolaPc = beta0 * gradp.transpose();
          gradViolaPt = alpha * gradp.transpose() * vel;
          SnapOpt_container_[trajid].get_gdC().block(i * 8, 0, 8, traj_dim_) += omg * step * gradViolaPc;
          gdT(i) += omg * ((cost_car + cost_mani + cost_self) / K + step * gradViolaPt);

          gradViolaVc = beta1 * gradv.transpose();
          gradViolaVt = alpha * gradv.transpose() * acc;
          SnapOpt_container_[trajid].get_gdC().block(i * 8, 0, 8, traj_dim_) += omg * step * gradViolaVc;
          gdT(i) += omg * (step * gradViolaVt);

          costs(0) += omg * step * cost_car;
          costs(1) += omg * step * cost_mani;
          costs(2) += omg * step * cost_self;
        }
        
        // car feasibility
        Eigen::Vector2d gradv_2d, grada_2d, gradj_2d;
        gradv_2d.setZero(); grada_2d.setZero(); gradj_2d.setZero();
        double cost_mm_feasible = 0.0;
        if(feasibilityGradCostCar(vel.head(2), acc.head(2), jer.head(2), trajid,
                                  gradv_2d, grada_2d, gradj_2d,
                                  cost_mm_feasible, false)){
          gradv.setZero(); grada.setZero(); gradj.setZero();
          gradv.head(2) = gradv_2d; grada.head(2) = grada_2d; gradj.head(2) = gradj_2d;

          gradViolaVc = beta1 * gradv.transpose();
          gradViolaVt = alpha * gradv.transpose() * acc;
          SnapOpt_container_[trajid].get_gdC().block(i * 8, 0, 8, traj_dim_) += omg * step * gradViolaVc;
          gdT(i) += omg * (cost_mm_feasible / K + step * gradViolaVt);

          gradViolaAc = beta2 * grada.transpose();
          gradViolaAt = alpha * grada.transpose() * jer;
          SnapOpt_container_[trajid].get_gdC().block(i * 8, 0, 8, traj_dim_) += omg * step * gradViolaAc;
          gdT(i) += omg * (step * gradViolaAt);

          gradViolaJc = beta3 * gradj.transpose();
          gradViolaJt = alpha * gradj.transpose() * snap;
          SnapOpt_container_[trajid].get_gdC().block(i * 8, 0, 8, traj_dim_) += omg * step * gradViolaJc;
          gdT(i) += omg * (step * gradViolaJt);

          costs(3) += omg * step * cost_mm_feasible;
        }
        
        // dense sampling
        double min_dense_vel = 0.1; 
        double pen_min_vel = min_dense_vel * min_dense_vel - vel.head(2).squaredNorm();
        double pen_min_vel_log, grad_pen_min_vel_log;
        if(smoothedLog(pen_min_vel, 0.001, pen_min_vel_log, grad_pen_min_vel_log)){
          double special_step = step / dense_sample_resolution_;
          double special_s1 = s1;
          int disQuantity;
          double dense_alpha;
          Eigen::VectorXd gradv_dense(traj_dim_), grada_dense(traj_dim_), gradj_dense(traj_dim_);
          if(j == 0){
            disQuantity = dense_sample_resolution_ / 2;
            dense_alpha = 1.0 / K * j - 1.0 / K / dense_sample_resolution_;
          }else if(j == K){
            special_s1 = special_s1 - step / 2.0;
            disQuantity = dense_sample_resolution_ / 2;
            dense_alpha = 1.0 / K * j - 0.5 / K - 1.0 / K / dense_sample_resolution_;
          }else{
            special_s1 = special_s1 - step / 2.0;
            disQuantity = dense_sample_resolution_;
            dense_alpha = 1.0 / K * j - 0.5 / K - 1.0 / K / dense_sample_resolution_;
          }

          for(int l = 0; l <= disQuantity; l++){
            s2 = special_s1 * special_s1;
            s3 = s2 * special_s1;
            s4 = s2 * s2;
            s5 = s4 * special_s1;
            s6 = s3 * s3;
            s7 = s4 * s3;

            Densebeta0 << 1.0, special_s1, s2, s3, s4, s5, s6, s7;
            Densebeta1 << 0.0, 1.0, 2.0 * special_s1, 3.0 * s2, 4.0 * s3, 5.0 * s4, 6.0 * s5, 7.0 * s6;
            Densebeta2 << 0.0, 0.0, 2.0, 6.0 * special_s1, 12.0 * s2, 20.0 * s3, 30.0 * s4, 42.0 * s5;
            Densebeta3 << 0.0, 0.0, 0.0, 6.0, 24.0 * special_s1, 60.0 * s2, 120.0 * s3, 210.0 * s4;
            Densebeta4 << 0.0, 0.0, 0.0, 0.0, 24.0, 120.0 * special_s1, 360.0 * s2, 840 * s3;
            dense_alpha += 1.0 / K / dense_sample_resolution_;

            special_s1 += special_step;

            dense_pos = c.transpose() * Densebeta0;
            dense_vel = c.transpose() * Densebeta1;
            dense_acc = c.transpose() * Densebeta2;
            dense_jer = c.transpose() * Densebeta3;
            dense_sna = c.transpose() * Densebeta4;
            
            dense_omg = (l == 0 || l == disQuantity) ? 0.5 : 1.0;

            gradv_2d.setZero(); grada_2d.setZero(); gradj_2d.setZero();
            gradv_dense.setZero(); grada_dense.setZero(); gradj_dense.setZero(); gradv.setZero();
            double cost_mm_feasible = 0.0;
            if(feasibilityGradCostCar(dense_vel.head(2), dense_acc.head(2), dense_jer.head(2), trajid,
                                      gradv_2d, grada_2d, gradj_2d,
                                      cost_mm_feasible, true)){
              double cost_dense_log = pen_min_vel_log * cost_mm_feasible;
              
              gradv.head(2)       = -2 * grad_pen_min_vel_log * cost_mm_feasible * vel.head(2);
              gradv_dense.head(2) = pen_min_vel_log * gradv_2d;
              grada_dense.head(2) = pen_min_vel_log * grada_2d;
              gradj_dense.head(2) = pen_min_vel_log * gradj_2d;

              gradViolaVc = beta1 * gradv.transpose();
              gradViolaVt = alpha * gradv.transpose() * acc;
              gradViolaVc_dense = Densebeta1  * gradv_dense.transpose();
              gradViolaVt_dense = dense_alpha * gradv_dense.transpose() * dense_acc;
              gradViolaAc_dense = Densebeta2  * grada_dense.transpose();
              gradViolaAt_dense = dense_alpha * grada_dense.transpose() * dense_jer;
              gradViolaJc_dense = Densebeta3  * gradj_dense.transpose();
              gradViolaJt_dense = dense_alpha * gradj_dense.transpose() * dense_sna;

              SnapOpt_container_[trajid].get_gdC().block(i * 8, 0, 8, traj_dim_) += dense_omg * special_step * (gradViolaVc + gradViolaVc_dense + gradViolaAc_dense + gradViolaJc_dense);
              gdT(i) += dense_omg * (cost_dense_log / K / dense_sample_resolution_ + special_step * (gradViolaVt + gradViolaVt_dense + gradViolaAt_dense + gradViolaJt_dense));
              costs(3) += dense_omg * special_step * cost_dense_log;
            }
          }
        }
        // joint feasibility
        gradp.setZero(); gradv.setZero(); grada.setZero();
        double cost_joint_feasible = 0.0;
        if(feasibilityGradCostJoint(pos, vel, acc, gradp, gradv, grada, cost_joint_feasible)){
          gradViolaPc = beta0 * gradp.transpose();
          gradViolaPt = alpha * gradp.transpose() * vel;
          SnapOpt_container_[trajid].get_gdC().block(i * 8, 0, 8, traj_dim_) += omg * step * gradViolaPc;
          gdT(i) += omg * (cost_joint_feasible / K + step * gradViolaPt);

          gradViolaVc = beta1 * gradv.transpose();
          gradViolaVt = alpha * gradv.transpose() * acc;
          SnapOpt_container_[trajid].get_gdC().block(i * 8, 0, 8, traj_dim_) += omg * step * gradViolaVc;
          gdT(i) += omg * (step * gradViolaVt);

          gradViolaAc = beta2 * grada.transpose();
          gradViolaAt = alpha * grada.transpose() * jer;
          SnapOpt_container_[trajid].get_gdC().block(i * 8, 0, 8, traj_dim_) += omg * step * gradViolaAc;
          gdT(i) += omg * (step * gradViolaAt);

          costs(4) += omg * step * cost_joint_feasible;
        }
        s1 += step;
        if (j != K || (j == K && i == N - 1)){
          ++i_dp;
        }
      }
    }
  }

  bool PolyTrajOptimizer::obstacleGradCostforMM(const int i_dp,
                                            const Eigen::VectorXd &pos,
                                            const Eigen::VectorXd &vel,
                                            const int trajid,
                                            Eigen::VectorXd &gradp,
                                            Eigen::VectorXd &gradv,
                                            double &costp,
                                            double &costp_mani,
                                            double &costp_self){
    // if (i_dp == 0 || i_dp >= cps_.cp_size * 2 / 3)
    //   return false;
    bool ret = false;

    gradp.setZero();
    gradv.setZero();
    costp = 0;
    costp_mani = 0;
    costp_self = 0;

    double dist;
    double dist_err;
    double dist_err_2, dist_err_3;
    // Keep the original cubic loss outside the four-wheel model adaptation.
    const auto collisionLoss=[this](double residual,double &cost,double &derivative){
      if(external_kinematics_)smoothedL1(residual,.005,cost,derivative);
      else {cost=residual*residual*residual;derivative=3.*residual*residual;}
    };
    const auto selfCollisionLoss=[&](double residual,double &cost,double &derivative){
      if(external_kinematics_ && residual>.005){cost=residual*residual/.01;derivative=residual/.005;}
      else collisionLoss(residual,cost,derivative);
    };
    Eigen::Vector4d dist_grad4 = Eigen::Vector4d::Zero();
    Eigen::VectorXd curr_grad(traj_dim_);
    curr_grad.setZero();
    rclcpp::Time t1, t2, t3, t4;

    std::vector<Eigen::Vector3d> car_pts;
    std::vector<Eigen::Matrix2d> car_dPtsdv_list;
    std::vector<Eigen::Vector2d> car_dPtsdYaw_list;
    Eigen::Vector2d dYawdV = mm_config_->caldYawdV(vel.head(2));
    Eigen::Matrix4d T_w_q = Eigen::Matrix4d::Identity(), T_w_q_grad_x, T_w_q_grad_y;
    Eigen::Matrix2d R = mm_config_->calR(vel.head(2), singul_container_[trajid]);
    T_w_q.block(0, 0, 2, 2) = R;
    T_w_q.block(0, 3, 2, 1) = pos.head(2);
    const bool body_clear=collision_cost_index_ && mm_config_->collisionCostBoxClear(-1,T_w_q,
        mobile_base_check_radius_+safe_margin_,-std::numeric_limits<double>::infinity());
    if(!body_clear) {
    mm_config_->getCarPtsGradNew(pos.head(2), vel.head(2), singul_container_[trajid], Eigen::Vector3d(0, 0, 0), car_pts, car_dPtsdYaw_list);
    for(unsigned int i = 0; i < car_pts.size(); ++i){
      Eigen::Vector3d dist_grad;
      grid_map_->evaluateEDTWithGrad(car_pts[i], dist, dist_grad);
      dist_err = mobile_base_check_radius_ + safe_margin_ - dist;
      if (dist_err > 0){
        collisionLoss(dist_err,dist_err_3,dist_err_2);
        ret = true;
        costp += wei_obs_ * dist_err_3;
        gradp.head(mobile_base_dof_) -= wei_obs_ * dist_err_2 * dist_grad.head(2);
        gradv.head(mobile_base_dof_) -= wei_obs_ * dist_err_2 * dist_grad.head(2).transpose() * car_dPtsdYaw_list[i] * dYawdV;
      }
    }
    }

    if(manipulator_dof_ < 1) return ret;
    T_w_q_grad_x.setZero();
    T_w_q_grad_x(0, 3) = 1;
    T_w_q_grad_y.setZero();
    T_w_q_grad_y(1, 3) = 1;
    // check mani link with obs
    std::vector<Eigen::Matrix4d> T_joint;
    std::vector<Eigen::Matrix4d> T_joint_grad;

    mm_config_->getJointTrans(pos.tail(manipulator_dof_), T_joint, T_joint_grad);

    Eigen::Matrix4d T_now = T_w_q * T_q_0_;
    std::vector<Eigen::Matrix4d> T_grad_list(2 + manipulator_dof_), T_grad_list_self(manipulator_dof_);
    Eigen::Matrix4d T_caldv = T_q_0_; // nouse
    double yaw = atan2(singul_container_[trajid] * vel(1), singul_container_[trajid] * vel(0));
    Eigen::Matrix2d dRdYaw;
    dRdYaw << -sin(yaw), -cos(yaw),
              cos(yaw), -sin(yaw);
    Eigen::Matrix4d dTdYaw;
    dTdYaw.setZero();
    dTdYaw.block(0, 0, 2, 2) = dRdYaw;
    dTdYaw = dTdYaw * T_q_0_;
    T_grad_list[0] = T_w_q_grad_x * T_q_0_;
    T_grad_list[1] = T_w_q_grad_y * T_q_0_;

    Eigen::Matrix4d dRldv;
    Eigen::Vector3d pt_on_link;
    double ground_err = 0.0;
    double wei_ground_arg = 5.0;

    double costp_mani_nume = 0;
    for(int i = 0; i < manipulator_dof_; ++i){
      for(int j = 0; j < i + 2; ++j){
        T_grad_list[j] = T_grad_list[j] * T_joint[i];
      }
      T_caldv = T_caldv * T_joint[i];
      T_grad_list[i + 2] = T_now * T_joint_grad[i];
      T_now = T_now * T_joint[i];
      dTdYaw = dTdYaw * T_joint[i];
      if(collision_cost_index_ && mm_config_->collisionCostBoxClear(i,T_now,
          manipulator_thickness_+safe_margin_mani_,
          manipulator_thickness_+ground_safe_dis_+ground_safe_margin_+map_resolution_))continue;
      
      // get ESDF value & grad
      int pts_size = manipulator_link_pts_[i].cols();
      double factor = 1.0 / (double)pts_size;
      factor = 1.0;
      for(int j = 0; j < pts_size; ++j){
        pt_on_link = (T_now * manipulator_link_pts_[i].col(j)).head(3);
        Eigen::Vector3d dist_grad;
        grid_map_->evaluateEDTWithGrad(pt_on_link, dist, dist_grad);
        dist_err = manipulator_thickness_ + safe_margin_mani_ - dist;
        if(dist_err > 0){
          ret = true;
          dist_grad4.segment(0, 3) = dist_grad;
          collisionLoss(dist_err,dist_err_3,dist_err_2);
          costp_mani += wei_mani_obs_ * factor * dist_err_3;
          costp_mani_nume += wei_mani_obs_ * factor * dist_err_3;
          curr_grad.setZero();
          Eigen::Vector4d fac_temp;
          for(int k = 0; k < i + 3; ++k){
            curr_grad(k) -= wei_mani_obs_ * factor * dist_err_2 * dist_grad4.transpose() * (T_grad_list[k] * manipulator_link_pts_[i].col(j));
          }
          gradp += curr_grad;

          curr_grad.setZero();
          double dDistdYaw = dist_grad4.transpose() * (dTdYaw * manipulator_link_pts_[i].col(j));
          Eigen::Vector2d gradv_temp = wei_mani_obs_ * factor * dist_err_2 * dDistdYaw * dYawdV;
          curr_grad.head(2) -= gradv_temp;
          gradv += curr_grad;
        }
        Eigen::VectorXd dzdP = Eigen::VectorXd::Zero(4);
        dzdP(2) = 1;
        ground_err = manipulator_thickness_ + ground_safe_dis_ + ground_safe_margin_ + map_resolution_ - pt_on_link(2);
        if(ground_err > 0){
          ground_err = manipulator_thickness_ + ground_safe_dis_ + ground_safe_margin_ - pt_on_link(2);
          double f_temp = 0, df_ground = 0;
          if(smoothedL1(ground_err, 0.0005, f_temp, df_ground)){
            costp_mani += wei_mani_obs_ * wei_ground_arg * factor * f_temp;
            curr_grad.setZero();
            for(int k = 0; k < i + 3; ++k){
              if(ground_err > 0){
                curr_grad(k) -= wei_mani_obs_ * wei_ground_arg * factor * df_ground * dzdP.transpose() * (T_grad_list[k] * manipulator_link_pts_[i].col(j));
              }
            }
            gradp += curr_grad;
          }
        }
      }
    }

    // check mani link with robot
    T_now = T_q_0_ * T_joint[0];
    T_grad_list_self[0] = T_q_0_ * T_joint_grad[0];
    mm_config_->getCarPts(Eigen::Vector3d::Zero(), car_pts, Eigen::Vector3d::Zero());
    double factor2 = 1.0;
    for(int i = 1; i < manipulator_dof_; ++i){ // car will not collide with link 0
      for(int j = 0; j < i; ++j){
        T_grad_list_self[j] = T_grad_list_self[j] * T_joint[i];
      }
      T_grad_list_self[i] = T_now * T_joint_grad[i];
      T_now *= T_joint[i];
      int pts_size = manipulator_link_pts_[i].cols();
      double factor = 1.0;
      double wei_temp = wei_mani_self_ * factor * factor2;
      for(int j = 0; j < pts_size; ++j){
        // with car
        pt_on_link = (T_now * manipulator_link_pts_[i].col(j)).head(3);
        std::vector<int> body_candidates;
        if(collision_cost_index_)body_candidates=mm_config_->collisionCostNeighbors(-1,pt_on_link,
            manipulator_thickness_+mobile_base_check_radius_+self_safe_margin_);
        else {body_candidates.resize(car_pts.size());std::iota(body_candidates.begin(),body_candidates.end(),0);}
        for(int m : body_candidates){
          if(external_kinematics_ && mm_config_->skipBaseArmPair(i,m))continue;
          dist = (car_pts[m] - pt_on_link).norm(); // coarse distance
          dist_err = manipulator_thickness_ + mobile_base_check_radius_ + self_safe_margin_ - dist; //refine distance
          if(dist_err > 0){
            selfCollisionLoss(dist_err,dist_err_3,dist_err_2);
            dist_grad4.segment(0, 3) = (pt_on_link - car_pts[m]) / dist;
            ret = true;
            costp_self += wei_temp * dist_err_3;
            curr_grad.setZero();
            for(int k = 0; k < i + 1; ++k){
              curr_grad(mobile_base_dof_ + k) -= wei_temp * dist_err_2 * (T_grad_list_self[k] * manipulator_link_pts_[i].col(j)).transpose() * dist_grad4;
            }
            gradp += curr_grad;
          }
        }

        // manipulator self-collision
        if(i < 2 && !external_kinematics_) continue;
        Eigen::Matrix4d T_now_self_mani = T_joint[i];
        std::vector<Eigen::Matrix4d> T_grad_self_mani_list;
        T_grad_self_mani_list.reserve(i);
        T_grad_self_mani_list.push_back(T_joint_grad[i]);
        // The camera and an adjacent arm can belong to distinct collision
        // owners. Use the same active pairs as the hard source geometry gate.
        for(int m = external_kinematics_ ? i - 1 : i - 2; m >= 0; --m){
          if(m<i-1){
            for(unsigned int n = 0; n < T_grad_self_mani_list.size(); ++n){
              T_grad_self_mani_list[n] = T_joint[m + 1] * T_grad_self_mani_list[n];
            }
            T_grad_self_mani_list.push_back(T_joint_grad[m + 1] * T_now_self_mani);
            T_now_self_mani = T_joint[m + 1] * T_now_self_mani;
          }
          if(external_kinematics_ && (!mm_config_->hasSelfCollisionPair(i,m) ||
              !mm_config_->hasSelfCollisionPointPair(i,j,m)))continue;
          Eigen::Vector3d pt_on_link_to_check_m, pt_on_link_m;
          pt_on_link_m = (T_now_self_mani * manipulator_link_pts_[i].col(j)).head(3);
          int pts_size_temp = manipulator_link_pts_[m].cols();
          double factor = 1.0 / (double)pts_size_temp;
          std::vector<int> arm_candidates;
          if(collision_cost_index_)arm_candidates=mm_config_->collisionCostNeighbors(m,pt_on_link_m,
              2*manipulator_thickness_+self_safe_margin_);
          else {arm_candidates.resize(pts_size_temp);std::iota(arm_candidates.begin(),arm_candidates.end(),0);}
          for(int n : arm_candidates){
            if(external_kinematics_ && mm_config_->skipSelfPair(i,j,m,n))continue;
            pt_on_link_to_check_m = (manipulator_link_pts_[m].col(n)).head(3);
            dist = (pt_on_link_m - pt_on_link_to_check_m).norm(); // coarse distance
            dist_err = 2 * manipulator_thickness_ + self_safe_margin_ - dist; //refine distance
            if(dist_err > 0){
              selfCollisionLoss(dist_err,dist_err_3,dist_err_2);
              dist_grad4.segment(0, 3) = (pt_on_link_m - pt_on_link_to_check_m) / dist;
              ret = true;
              costp_self += wei_mani_self_ * factor * dist_err_3;
              curr_grad.setZero();
              int temp_grad_list_size = T_grad_self_mani_list.size() - 1;
              for(int k = temp_grad_list_size; k >= 0; --k){
                curr_grad(mobile_base_dof_ + m + k + 1) -= wei_mani_self_ * factor * dist_err_2 * (T_grad_self_mani_list[temp_grad_list_size - k] * manipulator_link_pts_[i].col(j)).transpose() * dist_grad4;
              }
              gradp += curr_grad;
            }
          }
        }
      }
    }

    return ret;
  }

  double PolyTrajOptimizer::checkCollisionCostIndex(const Eigen::VectorXd &pos,const Eigen::VectorXd &vel) {
    const auto saved_directions=singul_container_;const bool saved_index=collision_cost_index_;
    singul_container_.assign(1,1);
    Eigen::VectorXd dense_p(traj_dim_),dense_v(traj_dim_),fast_p(traj_dim_),fast_v(traj_dim_);
    Eigen::Vector3d dense_cost,fast_cost;
    collision_cost_index_=false;
    obstacleGradCostforMM(0,pos,vel,0,dense_p,dense_v,dense_cost[0],dense_cost[1],dense_cost[2]);
    collision_cost_index_=true;
    obstacleGradCostforMM(0,pos,vel,0,fast_p,fast_v,fast_cost[0],fast_cost[1],fast_cost[2]);
    collision_cost_index_=saved_index;singul_container_=saved_directions;
    if(!dense_cost.allFinite() || !fast_cost.allFinite() || !dense_p.allFinite() || !fast_p.allFinite() ||
       !dense_v.allFinite() || !fast_v.allFinite())throw std::runtime_error("nonfinite collision cost reference");
    double error=0.;
    auto compare=[&](const auto &a,const auto &b){for(int i=0;i<a.size();++i)
      error=std::max(error,std::abs(a[i]-b[i])/(1.+std::abs(a[i])));};
    compare(dense_cost,fast_cost);compare(dense_p,fast_p);compare(dense_v,fast_v);
    return error;
  }

  double PolyTrajOptimizer::checkCollisionCostGradient(const Eigen::VectorXd &pos,const Eigen::VectorXd &vel,int direction) {
    const auto saved_directions=singul_container_;
    singul_container_.assign(1,direction);
    Eigen::VectorXd gp(traj_dim_),gv(traj_dim_),scratchp(traj_dim_),scratchv(traj_dim_);
    double body,arm,self;obstacleGradCostforMM(0,pos,vel,0,gp,gv,body,arm,self);
    double maximum=0.;
    for(int axis=0;axis<2*traj_dim_;++axis){
      const int coordinate=axis%traj_dim_;const bool position=axis<traj_dim_;
      const double analytic=position?gp[coordinate]:gv[coordinate];
      for(double epsilon:{1e-6,1e-7}){
        auto pp=pos,pm=pos,vp=vel,vm=vel;
        if(position){pp[coordinate]+=epsilon;pm[coordinate]-=epsilon;}
        else {vp[coordinate]+=epsilon;vm[coordinate]-=epsilon;}
        obstacleGradCostforMM(0,pp,vp,0,scratchp,scratchv,body,arm,self);const double high=body+arm+self;
        obstacleGradCostforMM(0,pm,vm,0,scratchp,scratchv,body,arm,self);const double low=body+arm+self;
        const double numeric=(high-low)/(2.*epsilon);
        if(!std::isfinite(numeric) || !std::isfinite(analytic))throw std::runtime_error("nonfinite collision cost derivative");
        maximum=std::max(maximum,std::abs(numeric-analytic)/(1.+std::abs(numeric)+std::abs(analytic)));
      }
    }
    singul_container_=saved_directions;return maximum;
  }

  bool PolyTrajOptimizer::feasibilityGradCostCar(const Eigen::Vector2d &vel, const Eigen::Vector2d &acc, const Eigen::Vector2d &jer, const int trajid,
                                                 Eigen::Vector2d &gradv_2d, Eigen::Vector2d &grada_2d, Eigen::Vector2d &gradj_2d,
                                                 double &cost_mm_feasible, bool dense_sample){
    bool ret = false;
    double pen, f, df;
    cost_mm_feasible = 0;

    const double vTv = vel.transpose() * vel;
    const double aTv = acc.transpose() * vel;
    const double aTBv = acc.transpose() * B_h_ * vel;
    const double jTBv = jer.transpose() * B_h_ * vel;
    const double v_norm = vel.norm();
    const double vTv_inv = 1.0 / vTv; // avoid siguality vel = 0
    const double vTv_inv2 = vTv_inv * vTv_inv;

    // Explicit Rangermini four-wheel model adaptation, disabled by default for
    // the original differential model. Public validation remains authoritative.
    if(four_wheel_min_turning_radius_>0.) {
      const auto constraint=risk_mm::fourWheelCurvature(vel,acc,four_wheel_min_turning_radius_);
      f=0.;df=0.;
      if(smoothedL1(constraint.value,.005,f,df)) {
        cost_mm_feasible+=wei_feas_*f;
        gradv_2d+=wei_feas_*df*constraint.velocity_gradient;
        grada_2d+=wei_feas_*df*constraint.acceleration_gradient;
        ret=true;
      }
    }

    
    // Check minimum speed
    if(dense_sample){ 
      pen = non_singul_v_ * non_singul_v_ - vel.squaredNorm();
      f = 0; df = 0;
      if(smoothedL1(pen, 0.005, f, df)){
        cost_mm_feasible += wei_feas_ * 1e6 * f;
        gradv_2d += -wei_feas_ * 1e6 * df * 2.0 * vel;
        ret = true;
      }
    }

    // Linear velocity
    pen = vel.squaredNorm() - max_vel_ * max_vel_;
    f = 0; df = 0;
    if(smoothedL1(pen, 0.005, f, df)){
      cost_mm_feasible += wei_feas_ * f;
      gradv_2d += wei_feas_ * df * 2.0 * vel;
      ret = true;
    }

    if(external_kinematics_) {
      const auto wheels=risk_mm::fourWheelDifferentials(vel,acc,jer,singul_container_[trajid],
          four_wheel_positions_,mobile_base_wheel_radius_);
      const std::array<double,3> bounds{max_wheel_omega_*max_wheel_omega_,
          max_wheel_alpha_*max_wheel_alpha_,four_wheel_steer_rate_*four_wheel_steer_rate_};
      for(int row=0;row<12;++row) {
        if(smoothedL1(wheels.squared[row]-bounds[row%3],.005,f,df)) {
          const double weight=wei_feas_*df;
          cost_mm_feasible+=wei_feas_*f;
          gradv_2d+=weight*wheels.jacobian.row(row).head<2>().transpose();
          grada_2d+=weight*wheels.jacobian.row(row).segment<2>(2).transpose();
          gradj_2d+=weight*wheels.jacobian.row(row).tail<2>().transpose();
          ret=true;
        }
      }
      return ret;
    }

    double omega = aTBv * vTv_inv;
    double wheel_omega_left = (2.0 * singul_container_[trajid] * v_norm - mobile_base_wheel_base_ * omega) / (2.0 * mobile_base_wheel_radius_);
    Eigen::Vector2d dOmegadV = B_h_.transpose() * acc / vTv - (aTBv * vel + vel.transpose() * B_h_.transpose() * acc * vel) / vTv / vTv;
    Eigen::Vector2d dOmegadA = vTv_inv * (B_h_ * vel);
    // Left wheel rotation speed
    pen = wheel_omega_left * wheel_omega_left - max_wheel_omega_ * max_wheel_omega_;
    f = 0; df = 0;
    if(smoothedL1(pen, 0.005, f, df)){
      cost_mm_feasible += wei_feas_ * f;
      gradv_2d += wei_feas_ * df * 2.0 * wheel_omega_left * (2.0 * singul_container_[trajid] / v_norm * vel - mobile_base_wheel_base_ * dOmegadV) / (2.0 * mobile_base_wheel_radius_);
      grada_2d += -wei_feas_ * df * 2.0 * wheel_omega_left * mobile_base_wheel_base_ * dOmegadA / (2.0 * mobile_base_wheel_radius_);
      ret = true;
    }

    // Right wheel rotation speed
    double wheel_omega_right = (2.0 * singul_container_[trajid] * v_norm + mobile_base_wheel_base_ * omega) / (2 * mobile_base_wheel_radius_);
    pen = wheel_omega_right * wheel_omega_right - max_wheel_omega_ * max_wheel_omega_;
    f = 0; df = 0;
    if(smoothedL1(pen, 0.005, f, df)){
      cost_mm_feasible += wei_feas_ * f;
      gradv_2d += wei_feas_ * df * 2.0 * wheel_omega_right * (2.0 * singul_container_[trajid] / v_norm * vel + mobile_base_wheel_base_ * dOmegadV) / (2.0 * mobile_base_wheel_radius_);
      grada_2d += wei_feas_ * df * 2.0 * wheel_omega_right * mobile_base_wheel_base_ * dOmegadA / (2.0 * mobile_base_wheel_radius_);
      ret = true;
    }

    double alpha = jTBv * vTv_inv - 2.0 * aTBv * aTv * vTv_inv2;
    Eigen::Vector2d dAlphadV = (B_h_.transpose() * jer * vTv - 2.0 * jTBv * vel) * vTv_inv2
                              - 2.0 * (aTBv * acc + aTv * B_h_.transpose() * acc) * vTv_inv2
                              + 8.0 * vTv_inv2 * vTv_inv * aTBv * aTv * vel;
    Eigen::Vector2d dAlphadA = -2.0 * vTv_inv2 * (aTv * B_h_ * vel + aTBv * vel);
    Eigen::Vector2d dAlphadJ = B_h_ * vel * vTv_inv;

    // Left wheel rotational acceleration
    double wheel_alpha_left = (2.0 * singul_container_[trajid] * aTv / v_norm - mobile_base_wheel_base_ * alpha) / (2.0 * mobile_base_wheel_radius_);
    pen = wheel_alpha_left * wheel_alpha_left - max_wheel_alpha_ * max_wheel_alpha_;
    f = 0; df = 0;
    if(smoothedL1(pen, 0.005, f, df)){
      cost_mm_feasible += wei_feas_ * f;
      gradv_2d += wei_feas_ * df * 2.0 * wheel_alpha_left * (2.0 * singul_container_[trajid] * (v_norm * acc - aTv * vel / v_norm) * vTv_inv - mobile_base_wheel_base_ * dAlphadV) / (2.0 * mobile_base_wheel_radius_);
      grada_2d += wei_feas_ * df * 2.0 * wheel_alpha_left * (2.0 * singul_container_[trajid] * vel / v_norm - mobile_base_wheel_base_ * dAlphadA) / (2.0 * mobile_base_wheel_radius_);
      gradj_2d += -wei_feas_ * df * 2.0 * wheel_alpha_left * mobile_base_wheel_base_ * dAlphadJ / (2.0 * mobile_base_wheel_radius_);
      ret = true;
    }

    // Right wheel rotational acceleration
    double wheel_alpha_right = (2.0 * singul_container_[trajid] * aTv / v_norm + mobile_base_wheel_base_ * alpha) / (2.0 * mobile_base_wheel_radius_);
    pen =  wheel_alpha_right * wheel_alpha_right - max_wheel_alpha_ * max_wheel_alpha_;
    f = 0; df = 0;
    if(smoothedL1(pen, 0.005, f, df)){
      cost_mm_feasible += wei_feas_ * f;
      gradv_2d += wei_feas_ * df * 2.0 * wheel_alpha_right * (2.0 * singul_container_[trajid] * (v_norm * acc - aTv * vel / v_norm) * vTv_inv + mobile_base_wheel_base_ * dAlphadV) / (2.0 * mobile_base_wheel_radius_);
      grada_2d += wei_feas_ * df * 2.0 * wheel_alpha_right * (2.0 * singul_container_[trajid] * vel / v_norm + mobile_base_wheel_base_ * dAlphadA) / (2.0 * mobile_base_wheel_radius_);
      gradj_2d += wei_feas_ * df * 2.0 * wheel_alpha_right * mobile_base_wheel_base_ * dAlphadJ / (2.0 * mobile_base_wheel_radius_);
      ret = true;
    }
    return ret;
  }

  bool PolyTrajOptimizer::feasibilityGradCostJoint(const Eigen::VectorXd &pos, const Eigen::VectorXd &vel, const Eigen::VectorXd &acc, 
                                                    Eigen::VectorXd &gradp, Eigen::VectorXd &gradv, Eigen::VectorXd &grada,
                                                    double &cost_joint_feasible){
    bool ret = false;
    double pen, f, df;

    // pos limit
    for(int i = 0; i < manipulator_dof_; ++i){
      pen = pos(mobile_base_dof_ + i) - max_joint_pos_[i];
      f = 0; df = 0;
      if(smoothedL1(pen, 0.005, f, df)){
        cost_joint_feasible += wei_mani_feas_ * f;
        gradp(mobile_base_dof_ + i) += wei_mani_feas_ * df;
        ret = true;
      }

      pen = min_joint_pos_[i] - pos(mobile_base_dof_ + i);
      f = 0; df = 0;
      if(smoothedL1(pen, 0.005, f, df)){
        cost_joint_feasible += wei_mani_feas_ * f;
        gradp(mobile_base_dof_ + i) += wei_mani_feas_ * df * (-1.0);
        ret = true;
      }
    }

    // vel limit
    for(int i = 0; i < manipulator_dof_; ++i){
      pen = vel(mobile_base_dof_ + i) * vel(mobile_base_dof_ + i) - max_joint_vel_ * max_joint_vel_;
      f = 0, df = 0;
      if(smoothedL1(pen,0.005,f,df)){
        gradv(mobile_base_dof_ + i) += wei_mani_feas_ * df * 2.0 * vel(mobile_base_dof_ + i);
        cost_joint_feasible += wei_mani_feas_ * f;
        ret = true;
      }
    }

    // acc limit
    for(int i = 0; i < manipulator_dof_; ++i){
      pen = acc(mobile_base_dof_ + i) * acc(mobile_base_dof_ + i) - max_joint_acc_ * max_joint_acc_;
      f = 0, df = 0;
      if(smoothedL1(pen,0.005,f,df)){
        grada(mobile_base_dof_ + i) += wei_mani_feas_ * df * 2.0 * acc(mobile_base_dof_ + i);
        cost_joint_feasible += wei_mani_feas_ * f;
        ret = true;
      }
    }

    return ret;
  }

  int PolyTrajOptimizer::astarWithMinTraj(const Eigen::MatrixXd &iniState,
                                           const Eigen::MatrixXd &finState,
                                           const double start_yaw,
                                           const int _start_singul,
                                           const bool start_gripper,
                                           const double end_yaw,
                                           const bool end_gripper,
                                           const Eigen::Vector2d init_ctrl,
                                           const int continous_failures_count,
                                           std::vector<std::vector<Eigen::VectorXd>> &simple_path_container,  // 前进/倒车为一段, 每段N个点x, y, mani_angle
                                           std::vector<std::vector<double>> &yaw_list_container,
                                           std::vector<poly_traj::MinSnapOpt<8>> &frontendMJ_container,
                                           std::vector<int> &singul_container){
    Eigen::VectorXd start_pos = iniState.col(0);
    Eigen::VectorXd end_pos = finState.col(0);
    Eigen::VectorXd start_vel = iniState.col(1);
    Eigen::VectorXd end_vel = finState.col(1);
    int start_singul = _start_singul;
    std::vector<Eigen::VectorXd> t_list_container; t_list_container.clear();
    vector<Eigen::VectorXd> simple_path; simple_path.clear();
    std::vector<double> yaw_list; yaw_list.clear();
    Eigen::VectorXd t_list;
    
    simple_path_container.clear();
    yaw_list_container.clear();
    frontendMJ_container.clear();
    singul_container.clear();

    /* astar search and get the simple path*/
    int status = kino_a_star_->KinoAstarSearchAndGetSimplePath(start_pos, start_vel, start_yaw, start_singul, start_gripper,
                                                              end_pos, end_vel, end_yaw, end_gripper, init_ctrl,
                                                              continous_failures_count,
                                                              simple_path_container, yaw_list_container, 
                                                              singul_container, t_list_container);
  
    if(status == KinoAstar::NO_PATH || status == KinoAstar::START_COLLISION || status == KinoAstar::GOAL_COLLISION){
      return status;
    }
    Eigen::MatrixXd innerPts;
    Eigen::MatrixXd headState, tailState;
    headState.resize(traj_dim_, 4);
    tailState.resize(traj_dim_, 4);
    frontendMJ_container.resize(simple_path_container.size());
    for(unsigned int i = 0; i < simple_path_container.size(); ++i){
      auto seed_path=simple_path_container[i];
      Eigen::VectorXd seed_times=t_list_container[i];
      if(external_kinematics_ && seed_path.size()>2) {
        // Remove redundant arm excursions on this same base path. Each
        // replacement retains every base knot and is checked before MINCO;
        // the resulting polynomial still requires all normal validation.
        std::vector<double> times(seed_path.size(),0.);
        for(size_t k=1;k<times.size();++k)times[k]=times[k-1]+seed_times[k-1];
        size_t first=0;int shortcuts=0;
        while(first+2<seed_path.size()) {
          size_t accepted=first+1;
          for(size_t last=seed_path.size()-1;last>first+1;--last) {
            const Eigen::VectorXd initial=seed_path[first].tail(manipulator_dof_);
            const Eigen::VectorXd delta=seed_path[last].tail(manipulator_dof_)-initial;
            double variation=0.;
            for(size_t k=first;k<last;++k)
              variation+=(seed_path[k+1].tail(manipulator_dof_)-seed_path[k].tail(manipulator_dof_)).lpNorm<Eigen::Infinity>();
            const double duration=times[last]-times[first];
            if(duration<=0. || delta.lpNorm<Eigen::Infinity>()>max_joint_vel_*duration ||
               variation<delta.lpNorm<Eigen::Infinity>()+.05)continue;
            bool clear=true;
            for(size_t k=first;k<last && clear;++k) {
              const double yaw0=yaw_list_container[i][k];
              const double dyaw=std::remainder(yaw_list_container[i][k+1]-yaw0,2.*M_PI);
              const double fraction=(times[k+1]-times[k])/duration;
              const int samples=std::max({4,
                  static_cast<int>(std::ceil((seed_path[k+1].head(2)-seed_path[k].head(2)).norm()/.01)),
                  static_cast<int>(std::ceil(std::abs(dyaw)/.01)),
                  static_cast<int>(std::ceil(delta.lpNorm<Eigen::Infinity>()*fraction/.01))});
              for(int sample=0;sample<=samples;++sample) {
                const double u=double(sample)/samples;
                const double t=times[k]+u*(times[k+1]-times[k]);
                Eigen::Vector3d base;
                base.head(2)=seed_path[k].head(2)+u*(seed_path[k+1].head(2)-seed_path[k].head(2));
                base[2]=yaw0+u*dyaw;
                if(mm_config_->checkManicollision(base,initial+delta*((t-times[first])/duration),false)) {
                  clear=false;break;
                }
              }
            }
            if(!clear)continue;
            for(size_t k=first+1;k<last;++k)
              seed_path[k].tail(manipulator_dof_)=initial+delta*((times[k]-times[first])/duration);
            accepted=last;++shortcuts;break;
          }
          first=accepted;
        }
        if(shortcuts)RCLCPP_INFO(rclcpp::get_logger("remani"),"arm seed shortcuts=%d; base knots retained",shortcuts);
      }
      const auto arm_reference_path=seed_path;
      const auto reference_times=seed_times;
      std::vector<int> seed_splits(seed_times.size(),1);
      const bool final_end=i+1==simple_path_container.size() && status!=KinoAstar::REACH_HORIZON;
      const bool moving_end=final_end && end_vel.head(2).norm()>non_singul_v_+1e-6;
      // A stopped source boundary is initialized below with non_singul_v_.
      // Use that same boundary when preparing the seed's progress and span.
      const double seed_initial_speed=_start_singul==0?non_singul_v_:start_vel.head(2).norm();
      bool coupled_progress=external_kinematics_ && final_end && simple_path_container.size()==1 &&
          seed_initial_speed>1e-6 && end_vel.head(2).norm()>1e-6 &&
          iniState.block(0,2,2,2).norm()<1e-9 && finState.block(0,2,2,2).norm()<1e-9;
      double arm_detour=0.;
      for(const auto &point:seed_path) {
        for(int joint=mobile_base_dof_;joint<traj_dim_;++joint) {
          const double low=std::min(iniState(joint,0),finState(joint,0));
          const double high=std::max(iniState(joint,0),finState(joint,0));
          arm_detour=std::max(arm_detour,std::max(low-point[joint],point[joint]-high));
        }
      }
      // The same progress preparation applies to curved one-direction paths.
      // Its applicability follows base spans and boundary derivatives, rather
      // than an arm-excursion threshold or a particular workshop geometry.
      for(size_t knot=1;knot<seed_path.size();++knot)
        coupled_progress=coupled_progress &&
            (seed_path[knot].head(2)-seed_path[knot-1].head(2)).norm()>1e-9;
      const double t_acc=max_joint_vel_/max_joint_acc_,dist_acc=max_joint_acc_*t_acc*t_acc;
      auto jointTime=[&](const Eigen::VectorXd &first,const Eigen::VectorXd &last,bool boundary) {
        double time=0.;
        for(int joint=mobile_base_dof_;joint<traj_dim_;++joint) {
          const double distance=std::abs(last[joint]-first[joint]);
          const double required=boundary?(distance<=dist_acc?std::sqrt(distance/max_joint_acc_):
              (distance-dist_acc)/max_joint_vel_+2.*t_acc):distance/max_joint_vel_;
          time=std::max(time,required);
        }
        return time;
      };
      bool merged_terminal=false;
      bool merged_initial=false;
      // Moving four-wheel boundaries also need room to introduce curvature.
      // Retain the established active-arm rule; ordinary arm interpolation
      // can use the same spatial preparation without discarding an arm detour.
      const bool moving_base_opening=external_kinematics_ && arm_detour<=.15 &&
          seed_initial_speed>non_singul_v_+1e-6;
      if((coupled_progress || moving_base_opening) && four_wheel_min_turning_radius_>0.) {
        while(seed_path.size()>3 &&
            (seed_path[1].head(2)-iniState.col(0).head(2)).norm()<std::max(four_wheel_min_turning_radius_,
              1.5*seed_initial_speed*jointTime(iniState.col(0),seed_path[1],true))) {
          seed_times[1]+=seed_times[0];seed_times=seed_times.tail(seed_times.size()-1).eval();
          seed_splits[1]+=seed_splits[0];seed_splits.erase(seed_splits.begin());
          seed_path.erase(seed_path.begin()+1);merged_initial=true;
        }
      }
      const bool terminal_span=coupled_progress || !moving_end || (external_kinematics_ &&
          seed_path.size()>2 && std::abs(std::remainder(yaw_list_container[i][yaw_list_container[i].size()-2]-end_yaw,2.*M_PI))>1e-3);
      if(final_end && four_wheel_min_turning_radius_>0. && seed_path.size()>2 && terminal_span) {
        // A tiny final interval can reverse while braking or removing steering
        // curvature with nonzero endpoint speed. Prepare one seed
        // with two turning radii plus the moving-boundary acceleration span;
        // the original
        // search arm nodes and restored optimization density are kept.
        while(seed_path.size()>3 &&
            (finState.col(0).head(2)-seed_path[seed_path.size()-2].head(2)).norm()<
              std::max(2.*four_wheel_min_turning_radius_+
                  (moving_end?2.*end_vel.head(2).squaredNorm()/(max_wheel_alpha_*mobile_base_wheel_radius_):0.),coupled_progress?
                1.5*end_vel.head(2).norm()*jointTime(seed_path[seed_path.size()-2],finState.col(0),true):0.)) {
          const int last=seed_times.size()-1;
          seed_times[last-1]+=seed_times[last];seed_times.conservativeResize(last);
          seed_splits[last-1]+=seed_splits[last];seed_splits.pop_back();
          seed_path.erase(seed_path.end()-2);merged_terminal=true;
        }
      }
      if(final_end)seed_path.back()=finState.col(0);
      int piece_num = seed_path.size() - 1;
      if (piece_num > 1){
        innerPts.resize(traj_dim_, piece_num - 1);
        for (int j = 0; j < piece_num - 1; ++j){
          innerPts.col(j) = seed_path[j + 1]; // front end
        }
      }
      else{
        // RCLCPP_WARN(rclcpp::get_logger("remani"), "simple path is too short");
        piece_num = 2;
        innerPts.resize(traj_dim_, 1);
        innerPts.col(0) = (seed_path[0] + seed_path[1]) / 2;
        seed_path.insert(seed_path.begin() + 1, innerPts.col(0));
        const double total=seed_times[0];seed_times.resize(2);seed_times.setConstant(total/2.);
      }

      t_list = seed_times;
      Eigen::VectorXd joint_times=Eigen::VectorXd::Zero(piece_num);
      double terminal_joint_time=0.;
      for (int j = 0; j < piece_num; ++j){
        joint_times[j]=jointTime(seed_path[j],seed_path[j+1],j==0 || j==piece_num-1);
        if(j==piece_num-1)terminal_joint_time=joint_times[j];
        t_list[j]=std::max(t_list[j],joint_times[j]);
      }
      t_list[0] *= 1.5;
      t_list[piece_num - 1] *= 1.5;
      joint_times[0]*=1.5;joint_times[piece_num-1]*=1.5;

      // The search time profile ends nearly stopped. A moving through endpoint
      // must instead seed its final piece with the requested tangent speed;
      // retaining the stop time can force MINCO to reverse before the endpoint.
      if(moving_end && !merged_terminal) {
        const double distance=(finState.col(0).head(2)-seed_path[piece_num-1].head(2)).norm();
        if(distance>1e-6)t_list[piece_num-1]=std::max(terminal_joint_time,distance/end_vel.head(2).norm());
      }

      if(i > 0){
        headState.setZero();
        headState.col(0) = (simple_path_container[i])[0];
        headState.col(1).head(2) = singul_container[i] * non_singul_v_ * Eigen::Vector2d(cos(yaw_list_container[i][0]), sin(yaw_list_container[i][0]));
      }else{
        headState = iniState;
        if(_start_singul == 0){
          headState.col(1).head(2) = singul_container[i] * non_singul_v_ * Eigen::Vector2d(cos(yaw_list_container[i][0]), sin(yaw_list_container[i][0]));
        }
      }
      if(i < simple_path_container.size() - 1 || status == KinoAstar::REACH_HORIZON){
        tailState.setZero();
        tailState.col(0) = (simple_path_container[i]).back();
        tailState.col(1).head(2) = singul_container[i] * non_singul_v_ * Eigen::Vector2d(cos(yaw_list_container[i].back()), sin(yaw_list_container[i].back()));
      }else{
        tailState = finState; // end vel acc jer dir is foreward
        tailState.col(1).head(2) = singul_container[i] * tailState.col(1).head(2);
        tailState.col(2).head(2) = singul_container[i] * tailState.col(2).head(2);
        tailState.col(3).head(2) = singul_container[i] * tailState.col(3).head(2);
      }
      if(coupled_progress) {
        // Use common progress along accumulated search chords. A straight base
        // reproduces the scalar curve exactly; curved MINCO geometry still
        // requires all the normal source and public checks.
        std::vector<double> length(piece_num+1,0.);
        bool positive_path=true;
        for(int j=0;j<piece_num;++j) {
          const double span=(seed_path[j+1].head(2)-seed_path[j].head(2)).norm();
          positive_path=positive_path && std::isfinite(span) && span>1e-9;
          length[j+1]=length[j]+span;
        }
        const double distance=length.back();
        const double initial_speed=headState.col(1).head(2).norm();
        const double terminal_speed=tailState.col(1).head(2).norm();
        const double minimum_speed=std::min(non_singul_v_,std::min(initial_speed,terminal_speed));
        const double maximum_total=sharedProgressDurationLimit(distance,initial_speed,terminal_speed,minimum_speed);
        // Search reserves time for arm expansion. Start the nominal shared
        // progress from physical travel speed, then let the existing joint
        // interval and velocity checks extend it as needed. Carrying the
        // entire search reservation into a long straight nominal trajectory
        // otherwise places it near the maximum positive-progress duration.
        double total=std::min({t_list.sum(),2.*distance/max_vel_,maximum_total*(1.-1e-6)});bool prepared=false;
        for(int iteration=0;positive_path && iteration<32;++iteration) {
          if(!std::isfinite(total) || total<=0. || distance<1e-6)break;
          const double k0=initial_speed*total/distance,k1=terminal_speed*total/distance;
          // Check the actual polynomial extremum. Requiring every global
          // Bernstein coefficient positive rejects valid slow interior motion.
          if(sharedProgressMinimumSpeed(distance,total,initial_speed,terminal_speed)<minimum_speed)break;
          const double a=35.-20.*k0-15.*k1,b=-84.+45.*k0+39.*k1;
          const double c=70.-36.*k0-34.*k1,d=-20.+10.*k0+10.*k1;
          auto progress=[&](double u){return k0*u+std::pow(u,4)*(a+u*(b+u*(c+u*d)));};
          double previous=0.,ratio=1.;
          for(int j=0;j<piece_num;++j) {
            const double fraction=length[j+1]/distance;
            double low=previous,high=1.;
            for(int root=0;root<60;++root) {
              const double mid=.5*(low+high);
              if(progress(mid)<fraction)low=mid;else high=mid;
            }
            const double next=j+1==piece_num?1.:.5*(low+high);
            t_list[j]=(next-previous)*total;previous=next;
            if(!std::isfinite(t_list[j]) || t_list[j]<=0.) {ratio=std::numeric_limits<double>::infinity();break;}
            ratio=std::max(ratio,joint_times[j]/t_list[j]);
          }
          for(int sample=0;sample<=100;++sample) {
            const double u=sample/100.;
            const double speed=distance/total*(k0+u*u*u*(4.*a+u*(5.*b+u*(6.*c+u*7.*d))));
            ratio=std::max(ratio,speed/max_vel_);
          }
          if(ratio<=1.+1e-8){prepared=true;break;}
          const double extended=std::min(total*ratio*1.01,maximum_total*(1.-1e-6));
          if(extended<=total*(1.+1e-10))break;
          total=extended;
        }
        if(!prepared) {
          RCLCPP_WARN(rclcpp::get_logger("remani"),"coupled seed common-progress preparation failed: final_time=%.6f positive_duration_limit=%.6f arm_detour=%.6f",total,maximum_total,arm_detour);
          frontendMJ_container.clear();return KinoAstar::NO_PATH;
        }
        RCLCPP_INFO(rclcpp::get_logger("remani"),"coupled seed common_time_s=%.6f coarse_pieces=%d",total,piece_num);
      }
      if(merged_terminal || merged_initial) {
        // Keep the original number of optimization pieces and constraint
        // samples. Refine the same coarse curve over each merged interval,
        // rather than leaving a long, sparsely sampled opening/closing piece.
        poly_traj::MinSnapOpt<8> coarse;
        coarse.reset(headState,tailState,piece_num);coarse.generate(innerPts,t_list);
        const auto curve=coarse.getTraj(singul_container[i]);
        const int restored=static_cast<int>(simple_path_container[i].size())-1;
        Eigen::VectorXd refined_times(restored);
        int restored_index=0;
        if(reference_times.size()!=restored || arm_reference_path.size()!=static_cast<size_t>(restored+1))
          throw std::runtime_error("search arm node/time correspondence lost");
        for(int k=0;k<piece_num;++k){
          const double reference_span=reference_times.segment(restored_index,seed_splits[k]).sum();
          for(int split=0;split<seed_splits[k];++split){
            refined_times[restored_index]=t_list[k]*reference_times[restored_index]/reference_span;
            ++restored_index;
          }
        }
        Eigen::MatrixXd refined_points(traj_dim_,restored-1);
        double time=0.;
        for(int k=0;k<restored-1;++k) {
          time+=refined_times[k];refined_points.col(k)=curve.getPos(time);
          // Preserve the collision-checked arm states of this same search.
          // Coarse chassis preparation must not replace these six coordinates.
          refined_points.col(k).tail(manipulator_dof_)=arm_reference_path[k+1].tail(manipulator_dof_);
        }
        innerPts=std::move(refined_points);t_list=std::move(refined_times);piece_num=restored;
      }
      frontendMJ_container[i].reset(headState, tailState, piece_num);
      frontendMJ_container[i].generate(innerPts, t_list);
    }
    return status;
  }



  void PolyTrajOptimizer::clear_resize_Cps_container(int container_size){
    cps_container_.clear();
    cps_container_.resize(container_size);
  }

  void PolyTrajOptimizer::setControlPoints(const int trajid, const Eigen::MatrixXd &points){
    cps_container_[trajid].resize_cp(points.cols());
    cps_container_[trajid].points = points;
  }

}
