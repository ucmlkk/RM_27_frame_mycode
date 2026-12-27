/**
 ******************************************************************************
 * @file    chassis.cpp/h
 * @brief   WBR chassis control. 双足轮腿底盘控制
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/chassis.h"
#include "base/common/math.h"

#include <cmath>

WBRChassis::WBRChassis(Motor* wml, Motor* wmr, Motor* jml1, Motor* jml2,
                       Motor* jmr1, Motor* jmr2, IMU* chassis_imu)
  : wml_(wml),
    wmr_(wmr),
    jml1_(jml1),
    jml2_(jml2),
    jmr1_(jmr1),
    jmr2_(jmr2),
    imu_(chassis_imu) {
  jump_controller_.stage = JumpController_t::JumpStage_e::FINISH;
}

// 底盘初始化
void WBRChassis::init(void) {
  mode_ = WBRChassis::STOP;
  wml_->setFdbSrc(&wml_->kf_data_.x[0], &wml_->kf_data_.x[1]);
  wmr_->setFdbSrc(&wmr_->kf_data_.x[0], &wmr_->kf_data_.x[1]);
  jml1_->setFdbSrc(&jml1_->kf_data_.x[0], &jml1_->kf_data_.x[1]);
  jml2_->setFdbSrc(&jml2_->kf_data_.x[0], &jml2_->kf_data_.x[1]);
  jmr1_->setFdbSrc(&jmr1_->kf_data_.x[0], &jmr1_->kf_data_.x[1]);
  jmr2_->setFdbSrc(&jmr2_->kf_data_.x[0], &jmr2_->kf_data_.x[1]);

  TOF_IIC_Update_All_Data(&tof_.tof_data);
}


// 底盘控制总函数
void WBRChassis::handle(void) {
  // 读取传感器数据(编码器，imu)
  sensor();
  // 观测器(传感器数据->状态)(角度，jacobi矩阵解算)
  observer();
	///onTheGroundCheck();
  // 处理目标状态(设定目标X_d)
  if(jump_controller_.stage == JumpController_t::FINISH) handleRef();
	else jumpHandleRef();//跳跃状态用独立的参考函数
  // 控制器
  // 停止状态，条件：STOP模式/开机等待IMU校准/等待轮电机反馈
  if (mode_ == WBRChassis::STOP || HAL_GetTick() < 4e3 ||
      !wml_->connect_.check() || !wmr_->connect_.check() ||
      !jml1_->connect_.check() || !jml2_->connect_.check() ||
      !jmr1_->connect_.check() || !jmr2_->connect_.check()) {
    // 轮电机降速后断电，关节电机断电
    stopController();
  }

  // 爬行模式(仅控制轮电机，不保持平衡)
  else if (mode_ == WBRChassis::CRAWL) {
    crawlController();
  }
  // WBR控制(DIRECT/FOLLOW/GYRO/JUMP)
	// 起身状态，正在起立
	else if (mode_ == WBRChassis::STANDING) {
	  standController();		
	
	}
  else {
		if(fixed_stand_.stand_pending){
      recover();
			stand_.standpending_init = true;
			fixed_stand_.stand_pending = false;
		}//状态转换时调用一次recover()
		if (fixed_stand_.active) fixed_stand_.active = false;//保证为假
    if(jump_controller_.stage != JumpController_t::FINISH){
			onTheGroundCheck();
		  WBRController();
			if(!jump_controller_.airborne)
				predictor();
		
		}
			standpending();//开启计时
			if(stand_.stand_pending) onTheGroundCheck();//离地检测在一段时间后才开启
		  if(air_mode_ == AIR && jump_controller_.stage == JumpController_t::FINISH)
			  airController();
			else {
			  if(air_.air_pending_ && air_mode_ == GROUND){
			    recover();
				  air_.air_pending_ = false;
			  }//依旧recover
		    WBRController(); // 控制器
        predictor(); // 状态预测器
			}
		
  }
}
//起身状态
void WBRChassis::standController(void) {
  if (!fixed_stand_.active) {
    fixed_stand_.active = true;
    fixed_stand_.tick = HAL_GetTick();

    //yaw和位置参考
    ref_.sd = fdb_.s;
    ref_.sd_D1 = 0.0f;
    ref_.phid = fdb_.phi;
    ref_.phid_D1 = 0.0f;
  }

  // 保持四个腿部关节力矩输出为零
  holdLegJoints();
  const float e_s = fdb_.s - ref_.sd;
  const float e_v = fdb_.s_D1 - ref_.sd_D1;
  const float e_theta = fdb_.theta_b;
  const float e_omega = fdb_.theta_b_D1;

  float u = -(stand_.kKFixed[0] * e_s +
              stand_.kKFixed[1] * e_v +
              stand_.kKFixed[2] * e_theta +
              stand_.kKFixed[3] * e_omega);

  u = math::limit(u, -stand_.kTTotalMax, stand_.kTTotalMax);

  //yaw pd控制
  float e_phi = math::loopLimit(fdb_.phi - ref_.phid, -PI, PI);
  float u_yaw = -(stand_.kYawKp * e_phi + stand_.kYawKd * fdb_.phi_D1);
  u_yaw = math::limit(u_yaw, -stand_.kTYawMax, stand_.kTYawMax);

  float T_left = 0.5f * (u - u_yaw);
  float T_right = 0.5f * (u + u_yaw);

  T_left = math::limit(T_left, -stand_.kTWheelMax, stand_.kTWheelMax);
  T_right = math::limit(T_right, -stand_.kTWheelMax, stand_.kTWheelMax);

  wml_->method_ = Motor::TORQUE;
  wmr_->method_ = Motor::TORQUE;
  wml_->targetTorque() = T_left;
  wmr_->targetTorque() = T_right;
	//用于起身后清除历史误差
	fixed_stand_.stand_pending = true;
}

//关节电机零力矩输出
void WBRChassis::holdLegJoints(void) {
  Motor* joints[4] = {jml1_, jml2_, jmr1_, jmr2_};

  for (int i = 0; i < 4; i++) {
    joints[i]->method_ = Motor::TORQUE;
    joints[i]->targetTorque() = 0.f;
  }
}


void WBRChassis::givepower(float power, float time){
  if(givepower_.init){
		givepower_.tick = HAL_GetTick();
		givepower_.init = false;
	}
	if(HAL_GetTick() - givepower_.tick < time)
		givepower_.F_add = power;
	else
		givepower_.F_add = 0;
}
//离地检测
void WBRChassis::onTheGroundCheck(){
	if(air_mode_ == GROUND){
	    if(fnsolver_.F_N_l < fnsolver_.limit && fnsolver_.F_N_r < fnsolver_.limit && fnsolver_.time_getter1){
		    fnsolver_.tick1 = HAL_GetTick();
			  fnsolver_.time_getter1 = false;
		  }
		  if(HAL_GetTick() - fnsolver_.tick1 < fnsolver_.time_limit && fnsolver_.F_N_l < fnsolver_.limit && fnsolver_.F_N_r < fnsolver_.limit)
			  fnsolver_.num1++;
		  if(fnsolver_.num1 >= fnsolver_.num_max && HAL_GetTick() - fnsolver_.tick1 < fnsolver_.time_limit){
        air_mode_ = AIR;
				air_.air_pending_ = true;
			  fnsolver_.num1 = 0;
				fnsolver_.time_getter1 = true;
		  }
			if(HAL_GetTick() - fnsolver_.tick1 >= fnsolver_.time_limit && !fnsolver_.time_getter1){
			  fnsolver_.num1 = 0;
				fnsolver_.time_getter1 = true;
			}
	 }  //时间窗口内几次满足条件就转换状态
	
	 
 	if(air_mode_ == AIR){
    bool fn_force_check = fnsolver_.F_N_l > 4.f && fnsolver_.F_N_r > 4.f;
		bool leg_length_check = fdb_.ll < 1.2f && fdb_.lr < 1.2f;
		bool az_check = imu_->azWorld() > 1.f;
		if(fn_force_check && leg_length_check && az_check){
		  air_mode_ = GROUND;
			air_.air_pending_ = false; //一次满足条件就转换状态，但事实证明这样的条件似乎仍然有些严格
		}
	} 
}

//姿态控制

void WBRChassis::airController() {

    //消除累计误差
    ref_.sd = fdb_.s;
    ref_.phid = fdb_.phi;

    ref_.sd_D1 = 0;
    ref_.phid_D1 = 0;
    ref_.sd_D1_smooth = 0;
    ref_.phid_D1_smooth = 0;
    ref_.wz = 0;

    //轮电机零力矩
    u_.T_lwl = 0;
    u_.T_lwr = 0;

    wml_->method_ = Motor::TORQUE;
    wmr_->method_ = Motor::TORQUE;

    wml_->targetTorque() = 0;
    wmr_->targetTorque() = 0;

    //PD控制
    u_.T_bll = -air_.kp_ * fdb_.theta_ll
               -air_.kd_ * fdb_.theta_ll_D1;

    u_.T_blr = -air_.kp_ * fdb_.theta_lr
               -air_.kd_ * fdb_.theta_lr_D1;

    u_.F_bll = air_.kp_l_ * (ref_.ld - fdb_.ll)
               -air_.kd_l_ * observer_.ll.p_D1.l_D1;

    u_.F_blr = air_.kp_l_ * (ref_.ld - fdb_.lr)
               -air_.kd_l_ * observer_.lr.p_D1.l_D1;

    //力矩限幅
    u_.T_bll = math::limit(u_.T_bll, -air_.T_max, air_.T_max);
    u_.T_blr = math::limit(u_.T_blr, -air_.T_max, air_.T_max);

    u_.F_bll = math::limit(u_.F_bll, -air_.F_max, air_.F_max);
    u_.F_blr = math::limit(u_.F_blr, -air_.F_max, air_.F_max);

    //转置映射
    jointController();

    jml1_->targetTorque() = u_.T_jl1;
    jml2_->targetTorque() = u_.T_jl2;
    jmr1_->targetTorque() = u_.T_jr1;
    jmr2_->targetTorque() = u_.T_jr2;
}

//清除误差累计的函数，防止输出过大而疯车（似乎没什么用）
void WBRChassis::recover(void){
    ref_.sd = fdb_.s;
    ref_.sd_D1 = fdb_.s_D1;
    ref_.sd_D1_smooth = fdb_.s_D1;

    ref_.phid = fdb_.phi;
    ref_.phid_D1 = 0.0f;
    ref_.phid_D1_smooth = 0.0f;

    // 重新初始化轮速预测
    predictor_.theta_wl_D1_hat =
        sensor_.theta_wl_D1;

    predictor_.theta_wr_D1_hat =
        sensor_.theta_wr_D1;

    // 清除力矩补偿
    locomotion_controller_.model_adapt.T_lwl = 0;
    locomotion_controller_.model_adapt.T_lwr = 0;
		predictor_.theta_wl_D1_hat = sensor_.theta_wl_D1;
    predictor_.theta_wr_D1_hat = sensor_.theta_wr_D1;

    // 清除PID历史状态
    leg_controller_.l_pid.reset();
    leg_controller_.psi_ppid.reset();
    leg_controller_.psi_spid.reset();
}

//一个计时函数
void WBRChassis::standpending(void){
  if(stand_.standpending_init){
	  stand_.stand_pending_tick = HAL_GetTick();
		stand_.standpending_init = false;
		stand_.standpending_get = true;
	}
	if(stand_.standpending_get && HAL_GetTick() - stand_.stand_pending_tick > 5000){
	  stand_.stand_pending = true;
		stand_.standpending_get = false;
	}
	
}
// 跳跃指令
void WBRChassis::setJump(WBRChassis::JumpCmd_e cmd) {
  if (cmd == WBRChassis::JumpCmd_e::START) {
		// 前一次跳跃完成后可执行下一次跳跃指令
    if (mode_ != WBRChassis::DIRECT) {
      return;
    }

    if (air_mode_ != GROUND) {
      return;
    }

    if (jump_controller_.stage !=
        JumpController_t::JumpStage_e::FINISH) {
      return;
    }

    jump_controller_.stage = JumpController_t::JumpStage_e::START;
    //重置参考
    jump_controller_.v_hold = fdb_.s_D1;
    jump_controller_.phi_hold = fdb_.phi;

  } else {
    jump_controller_.stage =
        JumpController_t::JumpStage_e::FINISH;
  }
}

// WBR控制器
void WBRChassis::WBRController(void) {
  // 运动控制器
  locomotionController();
  // 腿部控制器
  legController();
  // 跳跃控制器
  if(jump_controller_.stage != JumpController_t::JumpStage_e::FINISH)
		jumpController();
  // 腿部关节力矩控制(映射+关节限位)
  jointController();

  // 设置执行电机力矩
  wml_->method_  = Motor::TORQUE;
  wmr_->method_  = Motor::TORQUE;
  if(jump_controller_.airborne){
	  wml_->targetTorque() = 0.f;
		wmr_->targetTorque() = 0.f;
	}
	else{
	  wml_->targetTorque() = u_.T_lwl;
    wmr_->targetTorque() = u_.T_lwr;
	}
  jml1_->targetTorque() = u_.T_jl1;
  jml2_->targetTorque() = u_.T_jl2;
  jmr1_->targetTorque() = u_.T_jr1;
  jmr2_->targetTorque() = u_.T_jr2;
}

// 运动控制器
void WBRChassis::locomotionController(void) {
  // 状态反馈矩阵K(ll,lr)
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 10; j++) {
      locomotion_controller_.K[i][j] =
          locomotion_controller_.K_00[i][j] +
          locomotion_controller_.K_01[i][j] * fdb_.ll +
          locomotion_controller_.K_10[i][j] * fdb_.ll * fdb_.ll +
            locomotion_controller_.K_02[i][j] * fdb_.lr +
              locomotion_controller_.K_11[i][j] * fdb_.lr * fdb_.lr +
                locomotion_controller_.K_20[i][j] * fdb_.ll * fdb_.lr;
    }
  }

  // u = K(xd-x)
  for (int i = 0; i < 4; i++) {
    float ui = 0;
    for (int j = 0; j < 10; j++) {
      ui += locomotion_controller_.K[i][j] * (ref_.xd[j] - fdb_.x[j]);
    }
    locomotion_controller_.u[i] = ui;
  }

  // 模型自适应力矩补偿
  if (jump_controller_.stage == JumpController_t::JumpStage_e::FINISH) {
    // 正常行驶
    locomotion_controller_.model_adapt.T_lwl =
        locomotion_controller_.model_adapt.k *
        (predictor_.theta_wl_D1_hat - sensor_.theta_wl_D1);
    locomotion_controller_.model_adapt.T_lwr =
        locomotion_controller_.model_adapt.k *
        (predictor_.theta_wr_D1_hat - sensor_.theta_wr_D1);
  } else {
		locomotion_controller_.model_adapt.T_lwl = 0.0f;
    locomotion_controller_.model_adapt.T_lwr = 0.0f;
    // 跳跃中轮离地降速
  }

  // 腿部力矩：运动控制器 + 自适应
  u_.T_lwl = locomotion_controller_.u[0] +
             locomotion_controller_.model_adapt.T_lwl;
  u_.T_lwr = locomotion_controller_.u[1] +
             locomotion_controller_.model_adapt.T_lwr;
  u_.T_bll = locomotion_controller_.u[2];
  u_.T_blr = locomotion_controller_.u[3];
}

// 腿部控制器
void WBRChassis::legController(void) {
  // TODO 腿部控制器设计
  float target_w = leg_controller_.psi_ppid.calc(ref_.psid, fdb_.psi);
  leg_controller_.F_psi = leg_controller_.psi_spid.calc(target_w, fdb_.psi_D1);//roll双环控制
  leg_controller_.F_l = leg_controller_.l_pid.calc(ref_.ld, (fdb_.ll + fdb_.lr) / 2 );//腿长单环
  leg_controller_.F_g = (0.5 * param_.m_b + leg_controller_.eta_l * param_.m_l) * 9.8f;
  leg_controller_.F_i = (0.5 * param_.m_b + leg_controller_.eta_l * param_.m_l) * ((fdb_.ll + fdb_.lr) / 2) * fdb_.phi_D1 * fdb_.s_D1 / (2 * param_.R_l);
  u_.F_bll =   leg_controller_.F_psi + leg_controller_.F_l + leg_controller_.F_g - leg_controller_.F_i;
  u_.F_blr =   -leg_controller_.F_psi + leg_controller_.F_l + leg_controller_.F_g + leg_controller_.F_i;
}

// 关节控制器
void WBRChassis::jointController(void) {
  // 腿部关节力矩映射
  u_.T_jl1 =
      observer_.Jl.JT[0][0] * u_.F_bll + observer_.Jl.JT[0][1] * u_.T_bll;
  u_.T_jl2 =
      observer_.Jl.JT[1][0] * u_.F_bll + observer_.Jl.JT[1][1] * u_.T_bll;
  u_.T_jr1 =
      observer_.Jr.JT[0][0] * u_.F_blr + observer_.Jr.JT[0][1] * u_.T_blr;
  u_.T_jr2 =
      observer_.Jr.JT[1][0] * u_.F_blr + observer_.Jr.JT[1][1] * u_.T_blr;
}

// 获取传感器数据(单位: rad, rad/s)
void WBRChassis::sensor(void) {
  sensor_.theta_wl = math::deg2rad(wml_->realAngle());
  sensor_.theta_wl_D1 = math::dps2radps(wml_->realSpeed());
  sensor_.theta_wr = math::deg2rad(wmr_->realAngle());
  sensor_.theta_wr_D1 = math::dps2radps(wmr_->realSpeed());
  const float joint_angle_l1 =
      param_.joint_reference_angle_deg +
      (jml1_->motor_data_.ecd_angle - param_.joint_encoder_offset_deg[0]) /
      jml1_->ratio_ + param_.joint_angle_trim[0];
  const float joint_angle_l2 =
      param_.joint_reference_angle_deg +
      (jml2_->motor_data_.ecd_angle - param_.joint_encoder_offset_deg[1]) /
      jml2_->ratio_ + param_.joint_angle_trim[1];
  const float joint_angle_r1 =
      param_.joint_reference_angle_deg +
      (jmr1_->motor_data_.ecd_angle - param_.joint_encoder_offset_deg[2]) /
      jmr1_->ratio_ + param_.joint_angle_trim[2];
  const float joint_angle_r2 =
      param_.joint_reference_angle_deg +
      (jmr2_->motor_data_.ecd_angle - param_.joint_encoder_offset_deg[3]) /
      jmr2_->ratio_ + param_.joint_angle_trim[3];
  sensor_.theta_bjl1 = math::deg2rad(math::loopLimit(joint_angle_l1, 0.f, 360.f));
  sensor_.theta_bjl1_D1 = math::dps2radps(jml1_->realSpeed());
  sensor_.theta_bjl2 = math::deg2rad(math::loopLimit(joint_angle_l2, 0.f, 360.f));
  sensor_.theta_bjl2_D1 = math::dps2radps(jml2_->realSpeed());
  sensor_.theta_bjr1 = math::deg2rad(math::loopLimit(joint_angle_r1, 0.f, 360.f));
  sensor_.theta_bjr1_D1 = math::dps2radps(jmr1_->realSpeed());
  sensor_.theta_bjr2 = math::deg2rad(math::loopLimit(joint_angle_r2, 0.f, 360.f));
  sensor_.theta_bjr2_D1 = math::dps2radps(jmr2_->realSpeed());
  sensor_.theta_b = imu_->euler_rad_.pitch - param_.pitch_bias;
  sensor_.theta_b_D1 = imu_->gyro_sensor_[1];
  sensor_.phi += math::loopLimit(imu_->euler_rad_.yaw - sensor_.phi, -PI, PI);
  sensor_.phi_D1 = imu_->gyro_sensor_[2];
  sensor_.psi = imu_->euler_rad_.roll - param_.roll_bias;
  sensor_.psi_D1 = imu_->gyro_sensor_[0];
  if (mode_ == WBRChassis::STOP) {
    tof_.acquire_lap = 5;
  }
}

// 观测器
void WBRChassis::observer(void) {
  // 腿部状态
  LegState::q_t qll, qlr;
  qll.phi1 = sensor_.theta_bjl1;
  qll.phi2 = sensor_.theta_bjl2;
  qlr.phi1 = sensor_.theta_bjr1;
  qlr.phi2 = sensor_.theta_bjr2;
  observer_.ll =
      leg_model_.legFkine(qll, param_.l_1a, param_.l_1u, param_.l_2a,
                          param_.l_2u, leg_model_.k_xe, leg_model_.k_ye);
  observer_.lr =
      leg_model_.legFkine(qlr, param_.l_1a, param_.l_1u, param_.l_2a,
                          param_.l_2u, leg_model_.k_xe, leg_model_.k_ye);
  observer_.Jl = leg_model_.legJacob(observer_.ll, param_.l_1u, param_.l_2u);
  observer_.Jr = leg_model_.legJacob(observer_.lr, param_.l_1u, param_.l_2u);
  observer_.ll.p_D1.l_D1 = observer_.Jl.J[0][0] * sensor_.theta_bjl1_D1 +
                           observer_.Jl.J[0][1] * sensor_.theta_bjl2_D1;
  observer_.ll.p_D1.theta_D1 = observer_.Jl.J[1][0] * sensor_.theta_bjl1_D1 +
                               observer_.Jl.J[1][1] * sensor_.theta_bjl2_D1;
  observer_.lr.p_D1.l_D1 = observer_.Jr.J[0][0] * sensor_.theta_bjr1_D1 +
                           observer_.Jr.J[0][1] * sensor_.theta_bjr2_D1;
  observer_.lr.p_D1.theta_D1 = observer_.Jr.J[1][0] * sensor_.theta_bjr1_D1 +
                               observer_.Jr.J[1][1] * sensor_.theta_bjr2_D1;

  // 地面支持力估计
  observer_.ll_D2 = observer_.ll_D2_filter.update((observer_.ll.p_D1.l_D1 -
                                                  observer_.last_ll_D1));
  observer_.lr_D2 = observer_.lr_D2_filter.update((observer_.lr.p_D1.l_D1 -
                                                  observer_.last_lr_D1));
  observer_.last_ll_D1 = observer_.ll.p_D1.l_D1;
  observer_.last_lr_D1 = observer_.lr.p_D1.l_D1;
	
	fdb_.theta_ll_D2 = fdb_.theta_ll_D2_filter.update((fdb_.theta_ll_D1 - fdb_.last_theta_ll_D1));
  fdb_.theta_lr_D2 = fdb_.theta_lr_D2_filter.update((fdb_.theta_lr_D1 - fdb_.last_theta_lr_D1));
  fdb_.last_theta_ll_D1 = fdb_.theta_ll_D1;
  fdb_.last_theta_lr_D1 = fdb_.theta_lr_D1;
	
	float uz_l_D2 = imu_->azWorld() - observer_.ll_D2 * cosf(fdb_.theta_ll) + 2 * observer_.ll.p_D1.l_D1 * fdb_.theta_ll_D1 * sinf(fdb_.theta_ll) + fdb_.ll * fdb_.theta_ll_D2 * sinf(fdb_.theta_ll) + fdb_.ll * fdb_.theta_ll_D1 * fdb_.theta_ll_D1 * cosf(fdb_.theta_ll);
	float uz_r_D2 = imu_->azWorld() - observer_.lr_D2 * cosf(fdb_.theta_lr) + 2 * observer_.lr.p_D1.l_D1 * fdb_.theta_lr_D1 * sinf(fdb_.theta_lr) + fdb_.lr * fdb_.theta_lr_D2 * sinf(fdb_.theta_ll) + fdb_.lr * fdb_.theta_lr_D1 * fdb_.theta_lr_D1 * cosf(fdb_.theta_lr);
	
	float l = param_.m_w * 9.8f + param_.m_w * uz_l_D2 + u_.F_bll * cosf(fdb_.theta_ll) + u_.T_bll * sinf(fdb_.theta_ll) / fdb_.ll;
  float r = param_.m_w * 9.8f + param_.m_w * uz_r_D2 + u_.F_blr * cosf(fdb_.theta_lr) + u_.T_blr * sinf(fdb_.theta_lr) / fdb_.lr;
  fnsolver_.F_N_l = l;
	fnsolver_.F_N_r = r;  //这里由于无法确认虚拟腿等效质量，支持力估计仍然依赖于输出力矩，这显然有一定问题，比如空中会导出负的支持力
  // 反馈状态
  fdb_.s = 0.5f * param_.R_w * (sensor_.theta_wl + sensor_.theta_wr);
  fdb_.s_D1 = 0.5f * param_.R_w * (sensor_.theta_wl_D1 + sensor_.theta_wr_D1);
  fdb_.phi = sensor_.phi;
  fdb_.phi_D1 = sensor_.phi_D1;
  fdb_.theta_ll = sensor_.theta_b + observer_.ll.p.theta;
  fdb_.theta_ll_D1 = sensor_.theta_b_D1 + observer_.ll.p_D1.theta_D1;
  fdb_.theta_lr = sensor_.theta_b + observer_.lr.p.theta;
  fdb_.theta_lr_D1 = sensor_.theta_b_D1 + observer_.lr.p_D1.theta_D1;
  fdb_.theta_b = sensor_.theta_b;
  fdb_.theta_b_D1 = sensor_.theta_b_D1;
  fdb_.psi = sensor_.psi;
  fdb_.psi_D1 = sensor_.psi_D1;
  fdb_.ll = observer_.ll.p.l;
  fdb_.lr = observer_.lr.p.l;
  fdb_.l = 0.5f * (fdb_.ll + fdb_.lr);

  // 状态向量
  fdb_.x[0] = fdb_.s;
  fdb_.x[1] = fdb_.s_D1;
  fdb_.x[2] = fdb_.phi;
  fdb_.x[3] = fdb_.phi_D1;
  fdb_.x[4] = fdb_.theta_ll;
  fdb_.x[5] = fdb_.theta_ll_D1;
  fdb_.x[6] = fdb_.theta_lr;
  fdb_.x[7] = fdb_.theta_lr_D1;
  fdb_.x[8] = fdb_.theta_b;
  fdb_.x[9] = fdb_.theta_b_D1;
}

// 预测器
void WBRChassis::predictor(void) {
  // 上一周期预测误差
  for (int i = 0; i < 10; i++) {
    predictor_.error[i] = predictor_.xhat[i] - fdb_.x[i];
  }
  // 状态空间模型
  float ll = fdb_.ll;
  float lr = fdb_.lr;
  float ll2 = fdb_.ll * fdb_.ll;
  float lr2 = fdb_.lr * fdb_.lr;
  float lllr = fdb_.ll * fdb_.lr;
  for (int i = 0; i < 5; i++) {
    for (int j = 0; j < 3; j++) {
      model_.A[i * 2 + 1][j * 2 + 4] =
          model_.KA1[i][j] + model_.KA2[i][j] * ll + model_.KA3[i][j] * ll2 +
          model_.KA4[i][j] * lr + model_.KA5[i][j] * lr2 +
          model_.KA6[i][j] * lllr;
    }
    for (int k = 0; k < 4; k++) {
      model_.B[i * 2 + 1][k] = model_.KB1[i][k] + model_.KB2[i][k] * ll +
                               model_.KB3[i][k] * ll2 + model_.KB4[i][k] * lr +
                               model_.KB5[i][k] * lr2 + model_.KB6[i][k] * lllr;
    }
  }
  // 状态预测
  // for (int i = 0; i < 10; i++) {
  //   float xhat_i = fdb_.x[i];
  //   for (int j = 0; j < 10; j++) {
  //     xhat_i += model_.A[i][j] * fdb_.x[j] * 1e-3f;
  //   }
  //   for (int k = 0; k < 4; k++) {
  //     xhat_i += model_.B[i][k] * locomotion_controller_.u[k] * 1e-3f;
  //   }
  //   predictor_.xhat[i] = xhat_i;
  // }
  for (int i = 1; i <= 3; i += 2) {
    // 仅预测轮速，降低计算消耗
    float xhat_i = fdb_.x[i];
    for (int j = 0; j < 10; j++) {
      xhat_i += model_.A[i][j] * fdb_.x[j] * 1e-3f;
    }
    for (int k = 0; k < 4; k++) {
      xhat_i += model_.B[i][k] * locomotion_controller_.u[k] * 1e-3f;
    }
    predictor_.xhat[i] = xhat_i;
  }
  // 轮速预测
  predictor_.s_D1_hat = predictor_.xhat[1];
  predictor_.phi_D1_hat = predictor_.xhat[3];
  predictor_.theta_wl_D1_hat =
      (predictor_.s_D1_hat - predictor_.phi_D1_hat * param_.R_l) / param_.R_w;
  predictor_.theta_wr_D1_hat =
      (predictor_.s_D1_hat + predictor_.phi_D1_hat * param_.R_l) / param_.R_w;
}

// 处理目标状态
void WBRChassis::handleRef(void) {
  // 目标状态处理
  // TODO reference处理（限幅，限变化幅度）

  ref_.xd[0] = ref_.sd;
	ref_.sd_D1 = math::limit(ref_.sd_D1, -ref_.sd_D1_max, ref_.sd_D1_max);
	ref_.dv = ref_.sd_D1 - ref_.sd_D1_smooth;
	ref_.dv = math::limit(ref_.dv, -ref_.sd_D2_max * ref_.dt, ref_.sd_D2_max * ref_.dt);
	ref_.sd_D1_smooth += ref_.dv;
	
	ref_.xd[1] = ref_.sd_D1_smooth;
	ref_.sd += ref_.xd[1] * 0.001f; //速度斜坡，加上了加速度的限幅
	if (mode_ == GYRO){
	  ref_.xd[2] = ref_.phid;
	  ref_.phid_D1 = math::limit(ref_.wz, -ref_.phid_D1_max, ref_.phid_D1_max);
	  ref_.dw = ref_.phid_D1 - ref_.phid_D1_smooth;
	  ref_.dw = math::limit(ref_.dw, -ref_.phid_D2_max * ref_.dt, ref_.phid_D2_max * ref_.dt);
	  ref_.phid_D1_smooth += ref_.dw;
    ref_.xd[3] = ref_.phid_D1_smooth;  //角速度斜坡
    ref_.phid += ref_.xd[3] * 0.001f;  //小陀螺时不设置角速度为零的参考，避免其制约角速度
	}
  else{
		ref_.xd[2] = ref_.phid;
	  ref_.xd[3] = ref_.phid_D1;
	}
  ref_.xd[4] = 0;
  ref_.xd[5] = 0;
  ref_.xd[6] = 0;
  ref_.xd[7] = 0;
  ref_.xd[8] = 0;
  ref_.xd[9] = 0;
  float target_l =
  math::limit(ref_.l, 0.046f, 0.16f);

  float dl = target_l - ref_.ld;

  dl = math::limit(dl, -0.1f * ref_.dt, 0.1f * ref_.dt);

  ref_.ld += dl;//腿长斜坡
}

void WBRChassis::jumpHandleRef(void) {
  if (jump_controller_.airborne) {
    for (int i = 0; i < 10; i++) {
      ref_.xd[i] = fdb_.x[i];
    }
    return;
  }//空中时让参考值跟随

  ref_.xd[0] = fdb_.s;
  ref_.xd[1] = jump_controller_.v_hold;
  ref_.xd[2] = jump_controller_.phi_hold;
  ref_.xd[3] = 0.0f;
  ref_.xd[4] = 0.0f;
  ref_.xd[5] = 0.0f;
  ref_.xd[6] = 0.0f;
  ref_.xd[7] = 0.0f;
  ref_.xd[8] = 0.0f;
  ref_.xd[9] = 0.0f;
}

void WBRChassis::crawlController(void) {
	holdLegJoints();
	float ref_crawl_speed_l = crawl_controller_.wml_u + crawl_controller_.wml_follow_speed;
	float ref_crawl_speed_r = crawl_controller_.wmr_u + crawl_controller_.wmr_follow_speed;
	wml_->method_ = Motor::TORQUE;
  wmr_->method_ = Motor::TORQUE;
	wml_->targetTorque() = ref_crawl_speed_l;
  wmr_->targetTorque() = ref_crawl_speed_r;
	//没有PD限制，只是简单输出
  
}

// 停止状态控制
void WBRChassis::stopController(void) {
  // 重置传感器状态
  tof_.acquire_lap = 5;

  wml_->method_ = Motor::SPEED;
  wmr_->method_ = Motor::SPEED;
  jml1_->method_ = Motor::TORQUE;
  jml2_->method_ = Motor::TORQUE;
  jmr1_->method_ = Motor::TORQUE;
  jmr2_->method_ = Motor::TORQUE;

  wml_->targetTorque() = 0;
  wmr_->targetTorque() = 0;
  jml1_->targetTorque() = 0;
  jml2_->targetTorque() = 0;
  jmr1_->targetTorque() = 0;
  jmr2_->targetTorque() = 0;

  // 重置目标状态
  ref_.sd = fdb_.s;
  ref_.sd_D1 = 0;
  ref_.phid = fdb_.phi;
  ref_.phid_D1 = 0;
  ref_.l = 0.12f;
	ref_.ld = 0.12f;
	ref_.psid = 0.f;
	ref_.psid_D1 = 0.f;
	
	//重置跳跃状态
	jump_controller_.stage = JumpController_t::JumpStage_e::FINISH;
  jump_controller_.airborne = false;
  air_mode_ = GROUND;
	stand_.stand_pending = false;
}

// 跳跃控制
void WBRChassis::jumpController(void) {
  // 非必做项
  if (jump_controller_.stage == JumpController_t::JumpStage_e::FINISH) {
    return;
  }
  // 开始阶段
  else if (jump_controller_.stage == JumpController_t::JumpStage_e::START) {
		if(jump_controller_.pending1){
		  jump_controller_.v_hold = fdb_.s_D1;
		  jump_controller_.phi_hold = 0;
			jump_controller_.tick1 = HAL_GetTick();
			jump_controller_.pending1 = false;
		}
		
		if(HAL_GetTick() - jump_controller_.tick1 > 30){
		  jump_controller_.stage = JumpController_t::JumpStage_e::SQUAT;
			jump_controller_.tick1 = 0;
			jump_controller_.pending1 = true;
		}
		
  }
  // 下蹲阶段
  else if (jump_controller_.stage == JumpController_t::JumpStage_e::SQUAT) {
    if(jump_controller_.pending2){
		  jump_controller_.v_hold = fdb_.s_D1;
		  jump_controller_.phi_hold = 0;
			ref_.ld = jump_controller_.squat_leg_length;
			jump_controller_.tick2 = HAL_GetTick();
			jump_controller_.pending2 = false;
		}
		
		bool t1 = fabsf(fdb_.ll - jump_controller_.squat_leg_length) < 0.005f;
		bool t2 = fabsf(fdb_.lr - jump_controller_.squat_leg_length) < 0.005f;
		bool t3 = fabsf(fdb_.ll - fdb_.lr) < 0.005f;
		bool t4 = fabsf(observer_.ll.p_D1.l_D1) < 0.2f;
		bool t5 = fabsf(observer_.lr.p_D1.l_D1) < 0.2f;
		
		if(HAL_GetTick() - jump_controller_.tick2 > 30 && t1 && t2 && t3 && t4 && t5){
		  jump_controller_.stage = JumpController_t::JumpStage_e::JUMP;
			jump_controller_.tick2 = 0;
			jump_controller_.pending2 = true;
		}
		
		else if(HAL_GetTick() - jump_controller_.tick2 > 200 ){
		  jump_controller_.stage = JumpController_t::JumpStage_e::FINISH;
			jump_controller_.tick2 = 0;
			jump_controller_.pending2 = true;
		}
		
	}	
  // 起跳阶段
  else if (jump_controller_.stage == JumpController_t::JumpStage_e::JUMP) {
		if(jump_controller_.pending3){
			ref_.ld = jump_controller_.jump_leg_length;
			jump_controller_.tick3 = HAL_GetTick();
			jump_controller_.pending3 = false;
		}
		
		jump_controller_.v_hold = fdb_.s_D1;
		jump_controller_.phi_hold = fdb_.phi;
		
		float Fz_left = jump_controller_.Fz_jump;
    float Fz_right = jump_controller_.Fz_jump;

    // roll补偿
    float Fz_roll = math::limit(-10.f * fdb_.psi - 1.0f * fdb_.psi_D1, -2.f, 2.f);

    Fz_left += Fz_roll;
    Fz_right -= Fz_roll;

    if(HAL_GetTick() - jump_controller_.tick3 < 50){
		  u_.F_bll += Fz_left * cosf(fdb_.theta_ll);
      u_.F_blr += Fz_right * cosf(fdb_.theta_lr);

      u_.T_bll += -fdb_.ll * Fz_left * sinf(fdb_.theta_ll);
      u_.T_blr += -fdb_.lr * Fz_right * sinf(fdb_.theta_lr);
		}
		
		if(air_mode_ == AIR){
		  jump_controller_.airborne = true;
			jump_controller_.stage = JumpController_t::JumpStage_e::RECOVERY;
			jump_controller_.tick3 = 0;
			jump_controller_.pending3 = true;
		}
		
  }
  // 收腿阶段
  else if (jump_controller_.stage == JumpController_t::JumpStage_e::RECOVERY) {
		if(jump_controller_.pending4){
			ref_.ld = jump_controller_.recovery_leg_length;
			jump_controller_.tick4 = HAL_GetTick();
			jump_controller_.pending4 = false;
		}
		
		if(imu_->azWorld() < -1.5f) jump_controller_.recovery_num++;
		
		if(jump_controller_.recovery_num >= 5){
			jump_controller_.recovery_num = 0;
			jump_controller_.stage = JumpController_t::JumpStage_e::STRETCH;
			jump_controller_.tick4 = 0;
			jump_controller_.pending4 = true;		  
		} 
	}
  // 伸腿缓冲
  else if (jump_controller_.stage == JumpController_t::JumpStage_e::STRETCH) {
		if(jump_controller_.pending5){
			ref_.ld = jump_controller_.stretch_leg_length;
			jump_controller_.tick5 = HAL_GetTick();
			jump_controller_.pending5 = false;
		}
		
		if(air_mode_ == GROUND){
		  jump_controller_.airborne = false;
			jump_controller_.stage = JumpController_t::JumpStage_e::FINISH;
			jump_controller_.tick5 = 0;
			jump_controller_.pending5 = true;
      recover();		  
		}
  }
}

WBRChassis::LegState_t WBRChassis::LegModel_t::legFkine(
    LegState::q_t q, const float& l_1a, const float& l_1u, const float& l_2a,
    const float& l_2u, const float k_xe[6], const float k_ye[6]) {
  WBRChassis::LegState_t state;

  // TODO 腿部正运动学解算
  float e1 = q.phi1, e2 = q.phi2;
  float xe = k_xe[0] + k_xe[1] * e1 + k_xe[2] * e2 + k_xe[3] * e1 * e1 + k_xe[4] * e2 * e2 + k_xe[5] * e1 * e2;
  float ye = k_ye[0] + k_ye[1] * e1 + k_ye[2] * e2 + k_ye[3] * e1 * e1 + k_ye[4] * e2 * e2 + k_ye[5] * e1 * e2;
  float le = sqrtf(xe * xe + ye * ye);
  float thetae = atan2f(xe, ye);
  state.xe = xe;
  state.ye = ye;
  state.p.l = le;
  state.p.theta = thetae;
  state.q.phi1 = q.phi1;
  state.q.phi2 = q.phi2;
  state.x1 = l_1a - l_1u * cosf(q.phi1);
  state.y1 = l_1u * sinf(q.phi1);
  state.x2 = l_2a - l_2u * cosf(q.phi2);
  state.y2 = l_2u * sinf(q.phi2);
  return state;
}

// 腿部逆运动学
WBRChassis::LegState::q_t WBRChassis::LegModel_t::legIkine(
    LegState::p_t p, const float& l_1a, const float& l_1u, const float& l_1d,
    const float& l_2a, const float& l_2u, const float& l_2d) {
  WBRChassis::LegState::q_t q;

  float l = p.l;
  float theta = p.theta;

  float l_1 = sqrtf(l_1a * l_1a + l * l + 2.f * l_1a * l * sinf(theta));
  float l_2 = sqrtf(l_2a * l_2a + l * l - 2.f * l_2a * l * sinf(theta));
  q.phi1 = acosf((l_1 * l_1 + l_1a * l_1a - l * l) / (2.f * l_1 * l_1a)) +
           acosf((l_1 * l_1 + l_1u * l_1u - l_1d * l_1d) / (2.f * l_1 * l_1u));
  q.phi2 = acosf((l_2 * l_2 + l_2a * l_2a - l * l) / (2.f * l_2 * l_2a)) +
           acosf((l_2 * l_2 + l_2u * l_2u - l_2d * l_2d) / (2.f * l_2 * l_2u));

  return q;
}

// 腿部雅可比矩阵
WBRChassis::LegJacob_t WBRChassis::LegModel_t::legJacob(LegState_t state,
                                                        const float& l_1u,
                                                        const float& l_2u) {
  WBRChassis::LegJacob_t jacob;

  float phi1 = state.q.phi1;
  float phi2 = state.q.phi2;
  float l = state.p.l;
  float theta = state.p.theta;
  float xe = state.xe;
  float ye = state.ye;
  float x1 = state.x1;
  float y1 = state.y1;
  float x2 = state.x2;
  float y2 = state.y2;

  // TODO 雅可比矩阵计算

  jacob.invJ[0][0] =((xe + x1) * sinf(theta) + (ye - y1) * cosf(theta)) / (l_1u * (-(xe + x1) * sinf(phi1) + (ye - y1) * cosf(phi1)));
  jacob.invJ[0][1] =l * ((xe + x1) * cosf(theta) - (ye - y1) * sinf(theta)) / (l_1u * (-(xe + x1) * sinf(phi1) + (ye - y1) * cosf(phi1)));
  jacob.invJ[1][0] =((xe - x2) * sinf(theta) + (ye - y2) * cosf(theta)) / (l_2u * ((xe - x2) * sinf(phi2) + (ye - y2) * cosf(phi2)));
  jacob.invJ[1][1] =l * ((xe - x2) * cosf(theta) - (ye - y2) * sinf(theta)) / (l_2u * ((xe - x2) * sinf(phi2) + (ye - y2) * cosf(phi2)));

  float det = (l * (x1 * y2 + x2 * y1 - x1 * ye - xe * y1 - x2 * ye + xe * y2))/(l_1u * l_2u * (y1 * cosf(phi1) - ye * cosf(phi1) + x1 * sinf(phi1) + xe * sinf(phi1)) * (y2 * cos(phi2) - ye * cosf(phi2) + x2 * sinf(phi2) - xe * sinf(phi2)));

  jacob.J[0][0] = jacob.invJ[1][1] / det;
  jacob.J[0][1] = -jacob.invJ[0][1] / det;
  jacob.J[1][0] = -jacob.invJ[1][0] / det;
  jacob.J[1][1] = jacob.invJ[0][0] / det;

  jacob.JT[0][0] = jacob.J[0][0];
  jacob.JT[0][1] = jacob.J[1][0];
  jacob.JT[1][0] = jacob.J[0][1];
  jacob.JT[1][1] = jacob.J[1][1];

  return jacob;
}

// TOF处理
void WBRChassis::Tof_t::handle(void) {
  if (HAL_GetTick() % acquire_lap == 0) {
    if (TOF_IIC_Update_Distance(&tof_data)) {
      tof_connect.refresh();
      acquire_lap = 5;
    }
  }
  if (!tof_connect.check()) {
    tof_data.dis = 10;
    tof_data.dis_status = 0;
    acquire_lap = 6000e3; // 相当于不再读取
  }
}
