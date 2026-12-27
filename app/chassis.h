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

#ifndef CHASSIS_H
#define CHASSIS_H

#include "base/common/filter.h"
#include "base/common/math.h"
#include "base/common/pid.h"
#include "base/imu/imu.h"
#include "base/motor/motor.h"
#include "base/tof/TOFSenseF_IIC.h"
// 平衡底盘类(双足轮腿机器人WBR)
// 单位: 长度-m, 角度-rad, 角速度-rad/s
class WBRChassis {
public:
  // 工作状态
  typedef enum WorkState {
    STOP, // 停止
		STANDING, //站立
    DIRECT, // 直接控制底盘
    GYRO, // 陀螺
    CRAWL, // 爬行(仅控制轮电机速度)
  } Mode_e;
	//空中状态
	typedef enum AirState {
	  GROUND,
		AIR,
	} Air_Mode_e;
	
	Air_Mode_e air_mode_ = GROUND;

  // 腿部状态量
  typedef struct LegState {
    struct q_t {
      float phi1, phi2;
    } q;

    struct p_t {
      float l, theta;
    } p;

    struct p_D1_t {
      float l_D1, theta_D1;
    } p_D1;

    float xe, ye;
    float x1, y1, x2, y2;
  } LegState_t;
	

  // 腿部雅可比矩阵
  typedef struct LegJacob {
    float J[2][2]; // 雅可比矩阵
    float JT[2][2]; // 转置
    float invJ[2][2]; // 逆
  } LegJacob_t;

  // 跳跃指令(开始/中止)
  typedef enum JumpCmd {
    START,
    ABORT,
  } JumpCmd_e;

public:
  WBRChassis(Motor* wml, Motor* wmr, Motor* jml1, Motor* jml2, Motor* jmr1,
             Motor* jmr2, IMU* chassis_imu);

  // 底盘初始化
  void init(void);

  // 底盘控制处理
  void handle(void);

  // 跳跃指令
  void setJump(WBRChassis::JumpCmd_e cmd);

  // 目标状态变量引用
  float& targetS_D1(void) { return ref_.sd_D1; }
  float& targetPhi(void) { return ref_.phid; }
  float& targetL(void) { return ref_.l; }

  float& targetVx(void) { return ref_.vx; }
  float& targetVy(void) { return ref_.vy; }
  float& targetWz(void) { return ref_.wz; }

private:
  // WBR控制器
  void WBRController(void);

  // 运动控制器
  void locomotionController(void);

  // 腿部控制器
  void legController(void);

  // 关节控制器
  void jointController(void);

  // 获取传感器数据
  void sensor(void);

  // 观测器
  void observer(void);

  // 预测器
  void predictor(void);

  // 处理目标状态
  void handleRef(void);
	void jumpHandleRef(void);

  // 爬行控制器
  void crawlController(void);

  // 停止状态控制
  void stopController(void);

  // 跳跃控制
  void jumpController(void);
	
	//起身控制
	void standController(void);
	void standingcheck(void);
	void holdLegJoints(void);
  void releaseLegHold(void);
	void standpending(void);
	
	//离地检测
	void onTheGroundCheck(void);
	
	//姿态控制
	void airController(void);
	
	//恢复
	void recover(void);
	


  float hold_q_[4] = {0.0f, 0.0f, 0.0f, 0.0f}; 

  struct FixedStand_t {
    bool active = false;
    uint32_t tick = 0;
		bool stand_pending = false;
  } fixed_stand_;
	struct AirControlTypeDef {
	  float kp_ = 20.f;
		float kd_ = 1.f;
		float kp_l_ = 1200.f;
		float kd_l_ = 30.f;
		float F_max = 6.f;
		float T_max = 0.6f;
		bool air_pending_ = false;
	} air_;

public:
  // 电机指针
  Motor *wml_, *wmr_;
  Motor *jml1_, *jml2_, *jmr1_, *jmr2_;
  // imu指针
  IMU* imu_;

  // 工作状态
  Mode_e mode_;

  // 目标状态
  struct Ref_t {
    float xd[10]; // 状态向量
    float sd, sd_D1; // 位移/速度(xd[0], xd[1])
		float sd_D1_smooth, phid_D1_smooth; //平滑速度
    float phid, phid_D1; // yaw/wz(xd[2], xd[3])
    float psid, psid_D1; // roll
    float l, l_extra; // l-目标腿长 / l_extra-额外腿长（保持平衡）
    float ld; // ld-目标腿长（控制输入）

    float vx, vy, wz; // 全向移动目标速度(FOLLOW,GYRO)
    float delta_phi, extra_phi; // 跟随/附加phi角度(rad)
		
		float dv, dw; 

    float sd_D1_max = 1.f;
		float phid_D1_max = 20.f;
    float wz_max = 3.f * PI;
		float sd_D2_max = 2.f; //最大加速度
		float phid_D2_max = 12.f;
		float dt = 0.001f; //运行周期
  } ref_;

  // 反馈状态
  struct Fdb_t {
    float x[10]; // 状态向量
    float s, s_D1; // 位移/速度(x[0], x[1])
    float phi, phi_D1; // yaw/wz(x[2], x[3])
    // 腿部/机体θ/wy(x[4]~x[9])
    float theta_ll, theta_ll_D1;
    float theta_lr, theta_lr_D1;
    float theta_b, theta_b_D1;
    float psi, psi_D1; // roll
    float ll, lr, l; // 腿长
		uint8_t stop_reason_ = 0;
		
		float theta_ll_D2, theta_lr_D2;
		float last_theta_ll_D1 = 0, last_theta_lr_D1 = 0;
		LowPassFilter theta_ll_D2_filter = LowPassFilter(0.05f);
		LowPassFilter theta_lr_D2_filter = LowPassFilter(0.05f);
  } fdb_;

  // 控制量状态(力/力矩)
  struct U_t {
    float T_lwl, T_lwr; // 驱动轮力矩
    float T_bll, T_blr; // 腿部等效力矩
    float F_bll, F_blr; // 腿部等效支持力
    float T_jl1, T_jl2, T_jr1, T_jr2; // 腿部关节力矩
  } u_;

  // 传感器数据
  struct Sensor_t {
    // 轮电机角度/角速度
    float theta_wl, theta_wl_D1;
    float theta_wr, theta_wr_D1;
    // 关节电机角度/角速度
    float theta_bjl1, theta_bjl1_D1;
    float theta_bjl2, theta_bjl2_D1;
    float theta_bjr1, theta_bjr1_D1;
    float theta_bjr2, theta_bjr2_D1;
    // 机体俯仰(pitch)角度/角速度
    float theta_b, theta_b_D1;
    // yaw角度/角速度
    float phi, phi_D1;
    // roll角度/角速度
    float psi, psi_D1;
  } sensor_;

  // 机器人参数
  struct Param_t {
    float R_w = 35e-3f; // 轮半径-m
    float R_l = 153.3e-3f; // 1/2轮距-m
    // 质量参数-kg
    float m_w = 0.08f;
    float m_l = 0.51f;
    float m_b = 2.319f;
    // 腿部长度参数-m
    float l_1a = 0.075f / 2, l_1u = 0.075, l_1d = 0.135;
    float l_2a = 0.075f / 2, l_2u = 0.075, l_2d = 0.135;
    // 陀螺仪角度偏置
    float pitch_bias = 0;
    float roll_bias = 0;

    float joint_encoder_offset_deg[4] = {
        -39.9567146f, -56.4140282f, 11.3706808f, 27.4105339f
    };
		float joint_angle_trim[4] = {0.f, 0.f, 0.f, 0.f};
    const float joint_reference_angle_deg = 210.f;
  } param_;
	
	struct Stand_t{
		
    float kStandRampTime = 0.1f;     // 起身斜坡时间，秒

    // 固定腿长倒立摆 LQR K
    // 说明：u = -K * [s,s_dot,theta,theta_dot]
    /*float kKFixed[4] = {
      -2.657433f, -3.896289f, -14.664074f, -3.169516f
    };*/
		float kKFixed[4] = {
    -5.314866f,
    -7.560354f,
    -17.918872f,
    -3.456951f
    };

    float kTTotalMax = 10.f;  // 两轮总力矩上限
    float kTWheelMax = 5.f;  // 单轮力矩上限
 
    // yaw 单独用简单 PD
    float kYawKp = 0.5f;
    float kYawKd = 0.08f;
    float kTYawMax = 0.3f;
		
		bool stand_pending = false;
		bool standpending_get = false;
		bool standpending_init = false;
		uint32_t stand_pending_tick = 0;
  } stand_;
	
		//神秘力量
	void givepower(float power, float time);
	struct GivePower_t {
	  uint32_t tick;
		float F_add;
		bool init = true;
	} givepower_;

  // 状态空间模型
  struct Model_t {
    // A矩阵多项式拟合系数(i=2,4,6,8,10;j=5,7,9)
    float KA1[5][3] = {
      -7.61,-7.61,-0.00,
      -2.41,2.41,-0.00,
      176.65,-16.83,-0.00,
      -16.83,176.65,-0.00,
      -1.60,-1.60,5.23,
      };
    float KA2[5][3] = {
      -22.32,4.78,0.00,
      -9.03,1.91,0.00,
      -579.36,53.00,0.00,
      -21.97,5.15,0.00,
      -6.98,1.34,0.00,
      };
    float KA3[5][3] = {
      22.18,-5.36,-0.00,
      9.37,-2.24,-0.00,
      667.14,-59.76,-0.00,
      16.61,-4.53,-0.00,
      7.12,-1.50,-0.00,
      };
    float KA4[5][3] = {
      4.78,-22.32,0.00,
      -1.91,9.03,0.00,
      5.15,-21.97,0.00,
      53.00,-579.36,0.00,
      1.34,-6.98,0.00,
      };
    float KA5[5][3] = {
      -5.36,22.18,0.00,
      2.24,-9.37,0.00,
      -4.53,16.61,0.00,
      -59.76,667.14,0.00,
      -1.50,7.12,-0.00,
      };
    float KA6[5][3] = {
      1.24,1.24,-0.00,
      -0.83,0.83,-0.00,
      -3.01,18.42,-0.00,
      18.42,-3.01,-0.00,
      0.35,0.35,-0.00,
      };
    // B矩阵多项式拟合系数(i=2,4,6,8,10;j=1,2,3,4)
    float KB1[5][4] = {
      29.01,29.01,-8.37,-8.37,
      -122.08,122.08,-3.08,3.08,
      -349.44,-26.93,124.38,-13.06,
      -26.93,-349.44,-13.06,124.38,
      0.34,0.34,-231.79,-231.79,
      };
    float KB2[5][4] = {
      -6.80,7.03,25.83,2.15,
      -2.36,2.82,10.13,0.86,
      1383.87,78.15,-608.28,24.04,
      -15.79,7.53,32.87,2.26,
      1.17,1.98,5.37,0.60,
      };
    float KB3[5][4] = {
      10.75,-7.40,-28.69,-1.64,
      4.07,-3.09,-11.73,-0.68,
      -1731.20,-82.45,816.23,-18.18,
      19.40,-6.30,-30.79,-1.46,
      -0.89,-2.08,-5.65,-0.46,
      };
    float KB4[5][4] = {
      7.03,-6.80,2.15,25.83,
      -2.82,2.36,-0.86,-10.13,
      7.53,-15.79,2.26,32.87,
      78.15,1383.87,24.04,-608.28,
      1.98,1.17,0.60,5.37,
      };
    float KB5[5][4] = {
      -7.40,10.75,-1.64,-28.69,
      3.09,-4.07,0.68,11.73,
      -6.30,19.40,-1.46,-30.79,
      -82.45,-1731.20,-18.18,816.23,
      -2.08,-0.89,-0.46,-5.65,
      };
    float KB6[5][4] = {
      0.13,0.13,-2.12,-2.12,
      -0.49,0.49,0.78,-0.78,
      -5.54,7.15,-3.17,-23.18,
      7.15,-5.54,-23.18,-3.17,
      0.04,0.04,-0.60,-0.60,
      };

    float A[10][10] = {
        0, 1, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 1, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 1, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 1, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 1,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    };
    float B[10][4] = {0};
  } model_;

  // 腿部模型
  struct LegModel_t {
    // 腿部正运动学多项式拟合参数
    float k_xe[6] = {0, -0.1481f, 0.1481f, 0.0194f, -0.0194f, 0};
    float k_ye[6] = {0.5824f, -0.1240f, -0.1240, 3.78e-3f, 3.78e-3f, 2.01e-2f};
    // 腿部正运动学
    LegState_t legFkine(LegState::q_t q, const float& l_1a, const float& l_1u,
                        const float& l_2a, const float& l_2u,
                        const float k_xe[6], const float k_ye[6]);
    // 腿部逆运动学
    LegState::q_t legIkine(LegState::p_t p, const float& l_1a,
                           const float& l_1u, const float& l_1d,
                           const float& l_2a, const float& l_2u,
                           const float& l_2d);
    // 腿部雅可比矩阵
    LegJacob_t legJacob(LegState_t state, const float& l_1u, const float& l_2u);
  } leg_model_;

  // 运动控制器
  struct LocomotionController_t {
    // TODO K矩阵的拟合系数 K00 K01 K10 K02 K11 K20
    float K_00[4][10] ={
       -1.8793,   -2.0104,   -3.1994,   -0.1621,   -6.7986,   -0.3235,   -3.0940,   -0.2615,   -2.3675,   -0.0571,
       -1.8793,   -2.0104,    3.1994,    0.1621,   -3.0940,   -0.2615,   -6.7986,   -0.3235,   -2.3675,   -0.0571,
       1.8329,    1.9949,   -6.7291,   -0.3793,   22.7052,    0.6006,  -13.8666,   -0.1782,  -48.9280,   -0.5018,
       1.8329,    1.9949,    6.7291,    0.3793,  -13.8666,   -0.1782,   22.7052,    0.6006,  -48.9280,   -0.5018,
    };
    float K_01[4][10] = {
      6.8986,    5.8212,   -0.6238,   -0.3572,    0.7981,    0.2708,    4.8847,    0.3233,    7.1730,   0.0338,
      -7.3110,   -9.7289,   -0.7044,   -0.3534,   -5.8120,   -1.2581,   -1.9826,   -1.2667,    2.1255,   -0.1168,
      -66.8325,  -74.0656,    0.5417,    0.2027,  -44.9210,   -6.6707,  -28.5402,   -7.2649,  -31.6015,   -0.8123,
      59.1286,  67.4257,    1.3071,    0.2964,   11.7904,    6.9915,   27.4227,    7.1113,   23.9023,    0.8446,
    };
    float K_10[4][10] = {
      -4.1044,    2.7462,    3.0031,    1.3258,  -11.6737,   -4.2203,   12.5731,    1.8563,   -3.7275,    0.4616,
      30.1207,   40.2093,    2.4112,    1.0029,   -7.7578,   -2.6300,   21.4296,    6.3774,    2.8932,    0.6969,
      152.4407,  167.3975,   -4.8309,   -2.4853,   19.2864,    8.0259,   22.2678,   19.1556,   41.9696,    0.8071,
      -138.0711, -160.0893,    0.7121,    0.9988,   25.9445,   -5.3135,  -24.8797,  -19.4648,  -27.5247,   -1.0890,
    };
    float K_02[4][10] = {
      -7.3110,   -9.7289,    0.7044,    0.3534,   -1.9826,   -1.2667,   -5.8120,   -1.2581,    2.1255,   -0.1168,
      6.8986,    5.8212,    0.6238,    0.3572,    4.8847,    0.3233,   0.7981,    0.2708,    7.1730,    0.0338,
      59.1286,   67.4257,   -1.3071,   -0.2964,   27.4227,    7.1113,   11.7904,    6.9915,   23.9023,    0.8446,
      -66.8325,  -74.0656,   -0.5417,   -0.2027,  -28.5402,   -7.2649,  -44.9210,   -6.6707,  -31.6015,   -0.8123,
    };
    float K_11[4][10] = {
      30.1207,   40.2093,   -2.4112,   -1.0029,   21.4296,    6.3774,   -7.7578,   -2.6300,    2.8932,    0.6969,
      -4.1044,    2.7462,   -3.0031,   -1.3258,   12.5731,    1.8563,  -11.6737,   -4.2203,   -3.7275,    0.4616,
      -138.0711, -160.0893,   -0.7121,   -0.9988,  -24.8797,  -19.4648,   25.9445,   -5.3135,  -27.5247,   -1.0890,
      152.4407,  167.3975,    4.8309,    2.4853,   22.2678,   19.1556,   19.2864,    8.0259,   41.9696,    0.8071,
    };
    float K_20[4][10] = {
      -25.5625,  -34.0628,   -1.0228,   -0.2953,  -16.2633,   -7.0317,  -13.0529,   -3.7854,   -8.4567,   -0.4845,
      -25.5625,  -34.0628,    1.0228,    0.2953,  -13.0529,   -3.7854,  -16.2633,   -7.0317,   -8.4567,   -0.4845,
      -5.7591,   -4.9059,    9.6285,    2.5796,   37.8176,  15.4634,  -44.4908,  -20.0597,    1.0481,   -0.0798,
      -5.7591,   -4.9059,   -9.6285,   -2.5796,  -44.4908,  -20.0597,   37.8176,   15.4634,    1.0481,   -0.0798,
    };
    // 状态反馈矩阵K
    float K[4][10];
    // 控制向量u
    float u[4];

    // 模型自适应力矩补偿
    struct ModelAdapt_t {
      float k = 0.2;
      float T_lwl, T_lwr;
      float k_w_D1; // 离地状态目标速度比例
    } model_adapt;
  } locomotion_controller_;

  // 腿部控制器
  struct LegController_t {

    PID psi_ppid = PID(9, 0, 2, 0, 12, 0.25); // roll position pid
    PID psi_spid = PID(7, 0, 0, 0, 12, 1); // roll speed pid
    PID l_pid = PID(200, 0, 2500, 0, 10, 0.2); // 平均腿长pid
		


    float eta_l = 0.22f; // 腿部质量比例(根据质心位置函数和功能关系得到)
    float F_psi, F_l, F_l_r, F_l_l, F_g, F_i; // 腿部支持力分量
    float k_F_psi; // 维持roll的力分量比例(弱化长短腿问题)
  } leg_controller_;

  // 跳跃控制器
  struct JumpController_t {
    uint32_t tick;

    enum JumpStage_e {
      FINISH,
      START,
      SQUAT,
      JUMP,
      RECOVERY,
      HOLD,
      STRETCH,
    } stage = FINISH;

    bool prepare_stair = false;
    PID l_pid_squat = PID(1e3, 0, 1.5e5, 0, 80);
    PID l_pid_jump = PID(2e4, 0, 5e4, 0, 1000);
    PID l_pid_recovery = PID(1.8e3, 0, 2e5, 0, 160);
    float F_l; // leg support force(N)
		//时间留档
		uint32_t tick1 = 0;
		uint32_t tick2 = 0;
		uint32_t tick3 = 0;
		uint32_t tick4 = 0;
		uint32_t tick5 = 0;
		
		bool airborne = false;
		bool pending1 = true;
		bool pending2 = true;
		bool pending3 = true;
		bool pending4 = true;
		bool pending5 = true;
		//跳跃时保持速度与角速度参考
		float v_hold;
		float phi_hold;
		//不同状态下预期腿长
		float squat_leg_length = 0.06f;
		float jump_leg_length = 0.16f;
		float recovery_leg_length = 0.1f;
		float stretch_leg_length = 0.16f;
		
		int recovery_num = 0;
		//跳跃力量补偿
		float Fz_jump = 8.f;
  } jump_controller_;

  // 观测器(传感器数据->状态量)
  struct Observer {
    // 腿部状态量
    LegState ll, lr;
    // 腿部雅可比矩阵
    LegJacob_t Jl, Jr;

    // 腿长一阶导数记录
    float last_ll_D1, last_lr_D1;
    // 腿长二阶导数
    float ll_D2, lr_D2;
    // 腿长二阶导数滤波
    LowPassFilter ll_D2_filter = LowPassFilter(0.05f);
    LowPassFilter lr_D2_filter = LowPassFilter(0.05f);
  } observer_;
	
	struct F_N_Solver {
		//腿部支持力解算
	  float F_N_l;
		float F_N_r;
		float limit = 10.f;
		//暂时没用到
	  uint32_t tick1;
		uint32_t tick2;
		uint32_t tick3;
		uint32_t tick4;
		uint32_t time_limit = 10;
		int num1;
		int num2;
		int num3;
		int num4;
		int num_max = 6;
		bool time_getter1 = true;
		bool time_getter2 = true;
		bool time_getter3 = true;
		bool time_getter4 = true;
	  LowPassFilter Fn_ll_filter = LowPassFilter(0.5f);
		LowPassFilter Fn_lr_filter = LowPassFilter(0.5f);
	
	} fnsolver_;

  // 预测器
  struct Predictor_t {
    float xhat[10];
    float error[10];
    float s_D1_hat, phi_D1_hat;
    float theta_wl_D1_hat, theta_wr_D1_hat;
  } predictor_;

  // 爬行控制器
  struct CrawlController_t {
    float crawl_joint_damping = 3.6f;
    float jl1_u, jl2_u, jr1_u, jr2_u;
    float wml_u, wmr_u;
    float wml_follow_speed, wmr_follow_speed;
    PID wml_spid = PID(0.5, 0, 0, 0, 10000);
    PID wmr_spid = PID(0.5, 0, 0, 0, 10000);
  } crawl_controller_;

  struct Tof_t {
    tofsense_f_output_t tof_data;
    Connect tof_connect = Connect(500);
    uint32_t acquire_lap = 5;
    void handle(void);
  } tof_;
};

#endif  // CHASSIS_H
