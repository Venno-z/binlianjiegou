#ifndef __ROBOT3RRS_H
#define __ROBOT3RRS_H

#include "includes.h"

typedef     struct  Robot3RRSInverseKinect {
    double  Robot_Alpha1;
    double  Robot_Beta;
    double  Robot_Alpha2;
    double  Robot_Z;
    double  Robot_M1Angle;
    double  Robot_M2Angle;
    double  Robot_M3Angle;

    double  Robot_bR1[3];               // 单位：m
    double  Robot_bR2[3];               //rotz(120)*bR1单位：m
    double  Robot_bR3[3];               //rotz(240)*bR1单位：m

    double  Robot_br1[3];               // 动平台3个铰点在静平台坐标系中的坐标位置
    double  Robot_br2[3];
    double  Robot_br3[3];

    double  Robot_Br1[3];               //单位：m
    double  Robot_Br2[3];               //rotz(120)*Br1单位：m
    double  Robot_Br3[3];               //rotz(240)*Br1单位：m

};

typedef     struct  CycleCtrlStruct {                       // 定义循环控制命令的结构体
    int     CycleCtrlType;                                  // 循环类型
    FILE   *pCmdFile;                                       // 指向命令文件的指针
    int     TotleCyclePoints;                               // 总共多少个命令点
    int     CurrentPoint;                                   // 当前执行的命令点
    int     WaitingTimeTicks;                               // 暂停时间计数
};

#define     ROBOT_CTRL_PERIOD               (double)50
#define     CMD_1_LINE_LEN                  34
#define     M_PI                            (double)3.14159265358979323846   // pi
#define     ROBOT_ARM_LA                    (double)0.1
#define     ROBOT_ARM_LB                    (double)0.3
#define     ROBOT_MOVING_PLATFM_R           (double)0.173
#define     ROBOT_STATIC_PLATFM_R           (double)0.173       
#define     ROBOT_ALPHA1_LIMIT              (double)10 
#define     ROBOT_ALPHA2_LIMIT              (double)1
#define     ROBOT_BETA_LIMIT                (double)10  
#define     ROBOT_Z_LOW_LIMIT               (double)0.2828427  
#define     ROBOT_Z_HIGH_LIMIT              (double)0.4

#define     MOVE_3RRSROBOT_OK               0
#define     MOVE_3RRSROBOT_NEED_RST         1
#define     MOVE_3RRSROBOT_POSITION_ERR     2

#define     RST_ROBOT_STATUS_OK             0
#define     RST_ROBOT_STATUS_WAIT           1
#define     RST_ROBOT_STATUS_ERR            2

#define     CYCLE_CTRL_STOP                 0
#define     CYCLE_CTRL_1_TIME               1
#define     CYCLE_CTRL_10_TIMES             2
#define     CYCLE_CTRL_INF                  3


extern int                          RobotAlreadyReset;
extern int                          ResetRobotCtrlFlag;
extern Robot3RRSInverseKinect       RobotInverse;
extern char                         MannualCtrlFlag;
extern int                          ResetingRobot;
extern FILE                        *pScanCMDFile;
extern CycleCtrlStruct              CycleCtrl;

void    Robot3RRSInit(void);
int     ResetRobotMode1(void);
int     InverseKinectCalculation(double alpha1, double beta, double alpha2, double zposition, double *m1_angle, double *m2_angle, double *m3_angle);
int     Move3RRSRobot(double alpha1, double beta, double alpha2, double zposition, double accratio, double spdratio);
void    DetectMannualCtrl(void);
void    HandleMannualCtrl(void);
void    MoveOneArm( int axis, double displacement, double acctimeRatio, double speed );
int     CheckResetRobot(void);

#endif
