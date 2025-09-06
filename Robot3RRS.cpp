#include "stdafx.h"
#include "Robot3RRS.h"

std::vector<char>           ReadCmdFileStr;

int                         RobotAlreadyReset   = 0;
int                         ResetRobotCtrlFlag  = 0;
Robot3RRSInverseKinect      RobotInverse;
char                        MannualCtrlFlag     = 0;
int                         ResetingRobot       = 0;
FILE                        *pScanCMDFile;
CycleCtrlStruct             CycleCtrl;

char    CmdFilePath[] = "scancmd.txt";

/**********************************************************************
        机器人初始化
**********************************************************************/
void    Robot3RRSInit(void) {
    int     iRes = 0;
    RobotInverse.Robot_bR1[0] =  0;
    RobotInverse.Robot_bR1[1] =  0.173;
    RobotInverse.Robot_bR1[2] =  0;

    RobotInverse.Robot_bR2[0] = -0.1498224;
    RobotInverse.Robot_bR2[1] = -0.0865;
    RobotInverse.Robot_bR2[2] =  0;            //rotz(120)*bR1单位：m
    
    RobotInverse.Robot_bR3[0] =  0.1498224;
    RobotInverse.Robot_bR3[1] = -0.0865;
    RobotInverse.Robot_bR3[2] =  0;            //rotz(240)*bR1单位：m        

    RobotInverse.Robot_Br1[0] =  0;
    RobotInverse.Robot_Br1[1] =  0.173;
    RobotInverse.Robot_Br1[2] =  0;            //单位：m
    
    RobotInverse.Robot_Br2[0] = -0.1498224;
    RobotInverse.Robot_Br2[1] = -0.0865;
    RobotInverse.Robot_Br2[2] =  0;            //rotz(120)*Br1单位：m
    
    RobotInverse.Robot_Br3[0] =  0.1498224;
    RobotInverse.Robot_Br3[1] = -0.0865;
    RobotInverse.Robot_Br3[2] =  0;            //rotz(240)*Br1单位：m
    
    RobotInverse.Robot_Alpha1        = 0;
    RobotInverse.Robot_Beta          = 0;
    RobotInverse.Robot_Alpha2        = 0;
    RobotInverse.Robot_Z             = ROBOT_Z_LOW_LIMIT;
    RobotInverse.Robot_M1Angle       = 0;
    RobotInverse.Robot_M2Angle       = 0;
    RobotInverse.Robot_M3Angle       = 0;
    
    /****************复位机器人的电机控制器******************/
    GA_Stop(1,1);
    GA_Stop(2,1);
    GA_Stop(3,1);
    iRes = GA_ZeroPos(1,1);   
    while (iRes) {iRes = GA_ZeroPos(1,1);}    
    iRes = GA_ZeroPos(2,1);   
    while (iRes) {iRes = GA_ZeroPos(2,1);} 
    iRes = GA_ZeroPos(3,1);   
    while (iRes) {iRes = GA_ZeroPos(3,1);}
}

/**********************************************************************
        检测机器人是否复位
**********************************************************************/
int     CheckResetRobot(void) {
    if ( ((ARM1_ZERO_POINT-RST_ROBOT_VOLTAGE_ERR)<((Channel_0_Mean * 3300) / 4096)) && \
         ((ARM1_ZERO_POINT+RST_ROBOT_VOLTAGE_ERR)>((Channel_0_Mean * 3300) / 4096)) && \
         ((ARM2_ZERO_POINT-RST_ROBOT_VOLTAGE_ERR)<((Channel_1_Mean * 3300) / 4096)) && \
         ((ARM2_ZERO_POINT+RST_ROBOT_VOLTAGE_ERR)>((Channel_1_Mean * 3300) / 4096)) && \
         ((ARM3_ZERO_POINT-RST_ROBOT_VOLTAGE_ERR)<((Channel_2_Mean * 3300) / 4096)) && \
         ((ARM3_ZERO_POINT+RST_ROBOT_VOLTAGE_ERR)>((Channel_2_Mean * 3300) / 4096))     ) {
        return RST_ROBOT_STATUS_OK;
    }
    return RST_ROBOT_STATUS_WAIT;
}
/**********************************************************************
        复位机器人
**********************************************************************/
int    ResetRobotMode1( void ) { 
    int      data[3];
    double   displacement1, speed1;
    double   displacement2, speed2;
    double   displacement3, speed3;   
    int      iRes = 0;
    //复位是否在误差允许范围
    if ( ((ARM1_ZERO_POINT-RST_ROBOT_VOLTAGE_ERR)<((Channel_0_Mean * 3300) / 4096)) && \
         ((ARM1_ZERO_POINT+RST_ROBOT_VOLTAGE_ERR)>((Channel_0_Mean * 3300) / 4096)) && \
         ((ARM2_ZERO_POINT-RST_ROBOT_VOLTAGE_ERR)<((Channel_1_Mean * 3300) / 4096)) && \
         ((ARM2_ZERO_POINT+RST_ROBOT_VOLTAGE_ERR)>((Channel_1_Mean * 3300) / 4096)) && \
         ((ARM3_ZERO_POINT-RST_ROBOT_VOLTAGE_ERR)<((Channel_2_Mean * 3300) / 4096)) && \
         ((ARM3_ZERO_POINT+RST_ROBOT_VOLTAGE_ERR)>((Channel_2_Mean * 3300) / 4096))     ) {
        return RST_ROBOT_STATUS_OK;
    } else {
        //误差
        data[0] = abs( ((Channel_0_Mean * 3300) / 4096)-ARM1_ZERO_POINT );
        data[1] = abs( ((Channel_1_Mean * 3300) / 4096)-ARM2_ZERO_POINT );
        data[2] = abs( ((Channel_2_Mean * 3300) / 4096)-ARM3_ZERO_POINT );
        
        //复位的位移和速度
        displacement1    = (double)data[0] ;
        speed1           = (displacement1* DEG_TO_VOLTAGE_COEFF) * 0.5;
        
        displacement2    = (double)data[1] ;
        speed2           = (displacement2* DEG_TO_VOLTAGE_COEFF) * 0.5;
        
        displacement3    = (double)data[2] ;
        speed3           = (displacement3* DEG_TO_VOLTAGE_COEFF) * 0.5;
        
        //复位位移的符号，正转还是反转
        if(((Channel_0_Mean * 3300) / 4096)>ARM1_ZERO_POINT) { displacement1 = 0-displacement1; }
        if(((Channel_1_Mean * 3300) / 4096)>ARM2_ZERO_POINT) { displacement2 = 0-displacement2; }
        if(((Channel_2_Mean * 3300) / 4096)>ARM3_ZERO_POINT) { displacement3 = 0-displacement3; }       
        
        //电机控制器，1，2，3轴清0绝对位置
        iRes = GA_ZeroPos(1,1);   
        iRes = GA_ZeroPos(2,1);   
        iRes = GA_ZeroPos(3,1);   
        
        //调用单臂运动，轴号，位移量，加速比例，速度
        MoveOneArm(1, displacement1* DEG_TO_VOLTAGE_COEFF, 1, speed1);       
        MoveOneArm(2, displacement2* DEG_TO_VOLTAGE_COEFF, 1, speed2);
        MoveOneArm(3, displacement3* DEG_TO_VOLTAGE_COEFF, 1, speed3);  
        GA_Update(0xFF);
    
        int         iRes;
        long        pSts1, pSts2, pSts3;
        //等着电机运动完成
        while (1) {
            iRes = GA_GetSts(1, &pSts1, 1, NULL);
            iRes = GA_GetSts(2, &pSts2, 1, NULL);
            iRes = GA_GetSts(3, &pSts3, 1, NULL);

            if (((pSts1)&AXIS_STATUS_RUNNING) || ((pSts2)&AXIS_STATUS_RUNNING) || ((pSts3)&AXIS_STATUS_RUNNING)) { ; }
            else { break; }
        }        

        return RST_ROBOT_STATUS_WAIT;
    }   
    
    return RST_ROBOT_STATUS_ERR;
}

/*
    单臂运动
    axis: 轴号
    displacement: 位移量，+/-deg
    acctimeRatio: 加速比例
    speed: 速度
*/

void   MoveOneArm( int axis, double displacement, double acctimeRatio, double speed ) {
    TTrapPrm    TrapPrm;
    int         iRes=0;
    double      disppulse, speedpulse;
    
    if ( displacement == 0 ) {return;}
    if ( acctimeRatio == 0 ) {return;}
    if ( acctimeRatio < 0 ) {return;}
    if ( speed == 0 ) {return;}
    if ( speed < 0 ) {return;}
    
    disppulse       = (double)(displacement*(double)MOTO_COEFF_DEG);
    speedpulse      = (double)(speed*(double)MOTO_COEFF_DEG)/1000;
     
    TrapPrm.acc = speedpulse*acctimeRatio;
    TrapPrm.dec = speedpulse*acctimeRatio;
    TrapPrm.velStart    = 0;//设置点位运动起始速度为 0 脉冲/毫秒
    TrapPrm.smoothTime  = 0;//设置点位运动平滑时间为 0    
    
    iRes = GA_SetTrapPrm(axis,&TrapPrm);    
    iRes = GA_SetVel(axis,speedpulse);
    iRes = GA_SetPos(axis,disppulse);//设置轴 1 目标位置为 
    //iRes = GA_Update(0x0001<<(axis-1));    
}

/*
    反解计算
    alpha1: 角度，+/-deg，-10至+10
    beta: 角度，+/-deg，-10至+10
    alpha2: 角度，+/-deg，-1至+1，通常不设置
    m1_angle: 电机的绝对转角，相对于复位位置而言，deg
    m2_angle: 电机的绝对转角，相对于复位位置而言，deg
    m3_angle: 电机的绝对转角，相对于复位位置而言，deg
*/
int   InverseKinectCalculation( double alpha1, double beta, double alpha2, double zposition, double *m1_angle, double *m2_angle, double *m3_angle ) {
    double   DCM[3][3];
    double   P[3];
    double   L1[3],L2[3],L3[3];
    double   normL1,  normL2,  normL3;
    double   normBr1, normBr2, normBr3;
    
    int     i;
    //超限判断
    if ( (alpha1>ROBOT_ALPHA1_LIMIT)    ||  (alpha1<-ROBOT_ALPHA1_LIMIT) ) { return 0; }
    if ( (alpha2>ROBOT_ALPHA2_LIMIT)    ||  (alpha2<-ROBOT_ALPHA2_LIMIT) ) { return 0; }
    if ( (beta>ROBOT_BETA_LIMIT)        ||  (beta<-ROBOT_BETA_LIMIT) )     { return 0; }
    if ( (zposition>ROBOT_Z_HIGH_LIMIT) ||  (zposition<ROBOT_Z_LOW_LIMIT) ){ return 0; }
    
    DCM[0][0] =                        cos( beta*M_PI/180 );
    DCM[1][0] = sin( alpha2*M_PI/180 )*sin( beta*M_PI/180 );
    DCM[2][0] =-cos( alpha2*M_PI/180 )*sin( beta*M_PI/180 );
    
    DCM[0][1] =                        sin( beta*M_PI/180 )*sin( alpha1*M_PI/180 );
    DCM[1][1] = cos( alpha2*M_PI/180 )*                     cos( alpha1*M_PI/180 ) - sin( alpha2*M_PI/180 )*cos( beta*M_PI/180 )*sin( alpha1*M_PI/180 );
    DCM[2][1] = sin( alpha2*M_PI/180 )*                     cos( alpha1*M_PI/180 ) + cos( alpha2*M_PI/180 )*cos( beta*M_PI/180 )*sin( alpha1*M_PI/180 );
    
    DCM[0][2] =                        sin( beta*M_PI/180 )*cos( alpha1*M_PI/180 );
    DCM[1][2] =-cos( alpha2*M_PI/180 )*                     sin( alpha1*M_PI/180 ) - sin( alpha2*M_PI/180 )*cos( beta*M_PI/180 )*cos( alpha1*M_PI/180 );
    DCM[2][2] =-sin( alpha2*M_PI/180 )*                     sin( alpha1*M_PI/180 ) + cos( alpha2*M_PI/180 )*cos( beta*M_PI/180 )*cos( alpha1*M_PI/180 );
    
    P[0]      = 0.5*0.173*( DCM[0][0] - DCM[1][1] );
    P[1]      =-0.173*DCM[1][0];
    P[2]      = zposition;
    
    //---------------------动平台铰点在静平台坐标系中的位置
    for( i=0; i<3; i++ ) {
        RobotInverse.Robot_br1[i] = DCM[i][0]* RobotInverse.Robot_bR1[0] + DCM[i][1]* RobotInverse.Robot_bR1[1] + DCM[i][2]* RobotInverse.Robot_bR1[2] + P[i];
    }    
    for( i=0; i<3; i++ ) {
        RobotInverse.Robot_br2[i] = DCM[i][0]* RobotInverse.Robot_bR2[0] + DCM[i][1]* RobotInverse.Robot_bR2[1] + DCM[i][2]* RobotInverse.Robot_bR2[2] + P[i];
    }    
    for( i=0; i<3; i++ ) {
        RobotInverse.Robot_br3[i] = DCM[i][0]* RobotInverse.Robot_bR3[0] + DCM[i][1]* RobotInverse.Robot_bR3[1] + DCM[i][2]* RobotInverse.Robot_bR3[2] + P[i];
    }
    //---------------------计算虚拟杆长矢量，即动平台铰点到静平台铰点
    for( i=0; i<3; i++ ) {
        L1[i] = RobotInverse.Robot_br1[i] - RobotInverse.Robot_Br1[i];
    }
    for( i=0; i<3; i++ ) {
        L2[i] = RobotInverse.Robot_br2[i] - RobotInverse.Robot_Br2[i];
    }
    for( i=0; i<3; i++ ) {
        L3[i] = RobotInverse.Robot_br3[i] - RobotInverse.Robot_Br3[i];
    }
    
    normBr1 = sqrt(RobotInverse.Robot_Br1[0] * RobotInverse.Robot_Br1[0] + RobotInverse.Robot_Br1[1] * RobotInverse.Robot_Br1[1] + RobotInverse.Robot_Br1[2] * RobotInverse.Robot_Br1[2]);
    normBr2 = sqrt(RobotInverse.Robot_Br2[0] * RobotInverse.Robot_Br2[0] + RobotInverse.Robot_Br2[1] * RobotInverse.Robot_Br2[1] + RobotInverse.Robot_Br2[2] * RobotInverse.Robot_Br2[2]);
    normBr3 = sqrt(RobotInverse.Robot_Br3[0] * RobotInverse.Robot_Br3[0] + RobotInverse.Robot_Br3[1] * RobotInverse.Robot_Br3[1] + RobotInverse.Robot_Br3[2] * RobotInverse.Robot_Br3[2]);
    
    normL1  = sqrt(L1[0]*L1[0] + L1[1]*L1[1] + L1[2]*L1[2]);
    normL2  = sqrt(L2[0]*L2[0] + L2[1]*L2[1] + L2[2]*L2[2]);
    normL3  = sqrt(L3[0]*L3[0] + L3[1]*L3[1] + L3[2]*L3[2]);
    
    *m1_angle = acos( (L1[0]* RobotInverse.Robot_Br1[0] + L1[1]* RobotInverse.Robot_Br1[1] + L1[2]* RobotInverse.Robot_Br1[2]) / normBr1 / normL1 ) + \
                acos( (ROBOT_ARM_LA*ROBOT_ARM_LA + normL1*normL1 - ROBOT_ARM_LB*ROBOT_ARM_LB) / 2 / ROBOT_ARM_LA / normL1 ) - M_PI/2 ;
    *m2_angle = acos( (L2[0]* RobotInverse.Robot_Br2[0] + L2[1]* RobotInverse.Robot_Br2[1] + L2[2]* RobotInverse.Robot_Br2[2]) / normBr2 / normL2 ) + \
                acos( (ROBOT_ARM_LA*ROBOT_ARM_LA + normL2*normL2 - ROBOT_ARM_LB*ROBOT_ARM_LB) / 2 / ROBOT_ARM_LA / normL2 ) - M_PI/2 ;
    *m3_angle = acos( (L3[0]* RobotInverse.Robot_Br3[0] + L3[1]* RobotInverse.Robot_Br3[1] + L3[2]* RobotInverse.Robot_Br3[2]) / normBr3 / normL3 ) + \
                acos( (ROBOT_ARM_LA*ROBOT_ARM_LA + normL3*normL3 - ROBOT_ARM_LB*ROBOT_ARM_LB) / 2 / ROBOT_ARM_LA / normL3 ) - M_PI/2 ;
    
    *m1_angle = *m1_angle * 180 / M_PI;
    *m2_angle = *m2_angle * 180 / M_PI;
    *m3_angle = *m3_angle * 180 / M_PI;
    
    
    if ( (*m1_angle>90) || (*m1_angle<0) || (_finite(*m1_angle)==0) ) { return 0; }
    if ( (*m2_angle>90) || (*m2_angle<0) || (_finite(*m2_angle)==0) ) { return 0; }
    if ( (*m3_angle>90) || (*m3_angle<0) || (_finite(*m3_angle)==0) ) { return 0; }
    
    *m1_angle = 90- *m1_angle;
    *m2_angle = 90- *m2_angle;
    *m3_angle = 90- *m3_angle;
    
    return 1; 
}

int   Move3RRSRobot( double alpha1, double beta, double alpha2, double zposition, double accratio, double spdratio ) {
    int     isInverseSuccess;
    double  delta, runtime;
    double  m1_angle, m2_angle, m3_angle;
    double  spd1, spd2, spd3;
    double  acc1, acc2, acc3;
        
    if (RobotAlreadyReset==0) { return MOVE_3RRSROBOT_NEED_RST; }
    
    isInverseSuccess = InverseKinectCalculation( alpha1, beta, alpha2, zposition, &m1_angle, &m2_angle, &m3_angle );    
    if (isInverseSuccess==0) { return MOVE_3RRSROBOT_POSITION_ERR; }
    
    //找出最大的运动差量
    delta       = abs((RobotInverse.Robot_M1Angle - m1_angle));

    if (delta < abs((RobotInverse.Robot_M2Angle - m2_angle))) { 
        delta       = abs((RobotInverse.Robot_M2Angle - m2_angle)); 
    }
    if (delta < abs((RobotInverse.Robot_M3Angle - m3_angle))) { 
        delta   = abs((RobotInverse.Robot_M3Angle - m3_angle)); 
    }
    //用最大运动差量，求出最大运行时间，这里除以20是一个倍数设置，相当于比例调整运行时间
    //可以适当改变这个  20 ，以便调整
    runtime     = (delta / spdratio)/20;

    spd1        = abs((RobotInverse.Robot_M1Angle - m1_angle)) / runtime;
    spd2        = abs((RobotInverse.Robot_M2Angle - m2_angle)) / runtime;
    spd3        = abs((RobotInverse.Robot_M3Angle - m3_angle)) / runtime;
    acc1        = (spd1 / spdratio) * accratio;
    acc2        = (spd2 / spdratio) * accratio;
    acc3        = (spd3 / spdratio) * accratio;

    /*
    MoveOneArm(1, m1_angle, accratio, m1_angle*spdratio);
    MoveOneArm(2, m2_angle, accratio, m2_angle*spdratio);
    MoveOneArm(3, m3_angle, accratio, m3_angle*spdratio);   
    */
    MoveOneArm(1, m1_angle, acc1, spd1);
    MoveOneArm(2, m2_angle, acc2, spd2);
    MoveOneArm(3, m3_angle, acc3, spd3);
    GA_Update(0xFF);
    
    //Move3Arm( (m1_angle-RobotInverse.Robot_M1Angle)*((1000/ROBOT_CTRL_PERIOD)*1.2), m1_angle-RobotInverse.Robot_M1Angle, \
              (m2_angle-RobotInverse.Robot_M2Angle)*((1000/ROBOT_CTRL_PERIOD)*1.2), m2_angle-RobotInverse.Robot_M2Angle, \
              (m3_angle-RobotInverse.Robot_M3Angle)*((1000/ROBOT_CTRL_PERIOD)*1.2), m3_angle-RobotInverse.Robot_M3Angle );
    
    RobotInverse.Robot_M1Angle = m1_angle;
    RobotInverse.Robot_M2Angle = m2_angle;
    RobotInverse.Robot_M3Angle = m3_angle; 
    
    return MOVE_3RRSROBOT_OK;    
}

void  DetectMannualCtrl(void) {
    short   key;
    int     longBytes=0;
    errno_t err = 0;
    int     i;
    char    c;
   
    gotoxy(0, WIN32_DISPLAY_LINE_CMD);
    /********************************** 1# 正转 ***************************************/
    key = GetAsyncKeyState('A');
    if (key) {        
        printf("     1# P                                            ");
        MannualCtrlFlag = 'A';
        return;
    }
    /********************************** 1# 反转 ***************************************/
    key = GetAsyncKeyState('Z');
    if (key) { 
        printf("     1# N                                            ");
        MannualCtrlFlag = 'Z';
        return;
    }
    /********************************** 2# 正转 ***************************************/
    key = GetAsyncKeyState('S');
    if (key) { 
        printf("     2# P                                            ");
        MannualCtrlFlag = 'S';
        return;
    }
    /********************************** 2# 反转 ***************************************/
    key = GetAsyncKeyState('X');
    if (key) { 
        printf("     2# N                                            ");
        MannualCtrlFlag = 'X';
        return;
    }
    /********************************** 3# 正转 ***************************************/
    key = GetAsyncKeyState('D');
    if (key) { 
        printf("     3# P                                            ");
        MannualCtrlFlag = 'D';
        return;
    }
    /********************************** 3# 反转 ***************************************/
    key = GetAsyncKeyState('C');
    if (key) {   
        printf("     3# N                                            ");
        MannualCtrlFlag = 'C';
        return;
    }
    
    /***************执行根目录下的扫描命令文件，文件必须命名为 scancmd.txt ***************/
    key = GetAsyncKeyState('Q');
    if (key) {
        if ( CycleCtrl.CycleCtrlType ) {
            printf("Exit scan Cmd: 1                                      ");
            CycleCtrl.CycleCtrlType         = CYCLE_CTRL_STOP; 
            CycleCtrl.WaitingTimeTicks      = 0;
        } else {
            err = fopen_s( &pScanCMDFile, CmdFilePath, "r" );
            longBytes = 0;
            if (err != 0) {
                printf("Fail to open file!                                  ");
                return;
            }
            
            fseek(pScanCMDFile,0,SEEK_SET);
            fseek(pScanCMDFile,0,SEEK_END);
            longBytes=ftell(pScanCMDFile);// longBytes就是文件的长度
            
            if (longBytes%CMD_1_LINE_LEN) {     // 如果longBytes不能被CMD_1_LINE_LEN除尽，说明这个命令文件不正确
                printf("Invalid Cmd file!                                  ");
                return;
            }           
            
            CycleCtrl.CycleCtrlType         = CYCLE_CTRL_1_TIME;
            CycleCtrl.CurrentPoint          = 0;
            CycleCtrl.TotleCyclePoints      = longBytes / CMD_1_LINE_LEN;
            CycleCtrl.pCmdFile              = pScanCMDFile;
            CycleCtrl.WaitingTimeTicks      = 0;

            ReadCmdFileStr.resize(longBytes);
            
            fseek(pScanCMDFile,0,SEEK_SET);
            
            for (i = 0; i < (CycleCtrl.TotleCyclePoints); i++) {
                fgets( &ReadCmdFileStr[(i)*CMD_1_LINE_LEN], CMD_1_LINE_LEN, pScanCMDFile );//逐行读取命令
            }           

            fclose(pScanCMDFile);
            printf("Enter scan Cmd: 1                                    ");
        }        
        return;
    }
        
    /********************************** 复位运动 R ***************************************/
    key = GetAsyncKeyState('R');
    if (key) {
        printf(" Reseting robot!                                     ");
        ResetRobotCtrlFlag = 1;
        return;
    }
    
    /**************************** 机器人上下、俯仰、横滚运动 *****************************/
    key = GetAsyncKeyState(VK_OEM_PLUS);
    if (key) {
        printf(" Robot move: UP!                                     ");
        MannualCtrlFlag = VK_OEM_PLUS;
        return;
    }
    
    key = GetAsyncKeyState(VK_OEM_MINUS);
    if (key) {
        printf(" Robot move: DOWN!                                     ");
        MannualCtrlFlag = VK_OEM_MINUS;
        return;
    }
    
    key = GetAsyncKeyState(VK_UP);
    if (key) {
        printf(" Robot move: -ROLL!                                     ");
        MannualCtrlFlag = VK_UP;
        return;
    }
    
    key = GetAsyncKeyState(VK_DOWN);
    if (key) {
        printf(" Robot move: +ROLL!                                     ");
        MannualCtrlFlag = VK_DOWN;
        return;
    }
    
    key = GetAsyncKeyState(VK_LEFT);
    if (key) {
        printf(" Robot move: +PITCH!                                     ");
        MannualCtrlFlag = VK_LEFT;
        return;
    }
    
    key = GetAsyncKeyState(VK_RIGHT);
    if (key) {
        printf(" Robot move: -PITCH!                                     ");
        MannualCtrlFlag = VK_RIGHT;
        return;
    }
}



void  HandleMannualCtrl(void) {
    int         iRes, isInverseSuccess, tick;    
    double      alpha1, beta, alpha2, zp, ratio, trapspd, waittime;
    char        cmdstr[4];
    long        pSts1, pSts2, pSts3;
    
    trapspd     = 10;//设置轴 点位运动速度为 10deg/毫秒       
    iRes        = 0;    
    ratio       = 2;
    
    isInverseSuccess    = 100;
    
    iRes = GA_GetSts(1, &pSts1, 1, NULL);
    iRes = GA_GetSts(2, &pSts2, 1, NULL);
    iRes = GA_GetSts(3, &pSts3, 1, NULL);
    

    gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS2);
    printf("Moto1Status = %010x        Moto2Status = %010x     Moto3Status = %010x                        ", \
            pSts1, pSts2, pSts3); 
                  
    if( ((pSts1)&AXIS_STATUS_RUNNING) || ((pSts2)&AXIS_STATUS_RUNNING) || ((pSts3)&AXIS_STATUS_RUNNING) ) {
        return;        
    }
    
    switch ( CycleCtrl.CycleCtrlType ) {
        case    CYCLE_CTRL_STOP     :
            
            break;
        case    CYCLE_CTRL_1_TIME   :                        
            
            //iRes        = Str2Num( &ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 0],  4 );
            if (CycleCtrl.WaitingTimeTicks!=0) { // 如果CycleCtrl.WaitingTimeTicks!=0，说明需要暂停等待时间
                CycleCtrl.WaitingTimeTicks--;
            } else {
                // "+0100+0100+0000+0050001003000015"0x0d 0x0a
                // alpha1，deg，除以100，符号设置
                memcpy(cmdstr, &ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 1], 4);
                sscanf_s(cmdstr, "%d", &iRes);
                alpha1 = (double)(iRes) / 100;
                if (ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 0] == '-') {
                    alpha1 = 0 - alpha1;
                }
                
                // beta，deg，除以100，符号设置
                memcpy(cmdstr, &ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 6], 4);
                sscanf_s(cmdstr, "%d", &iRes);
                beta = (double)(iRes) / 100;
                if (ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 5] == '-') {
                    beta = 0 - beta;
                }
                
                // alpha2，deg，除以100，符号设置
                memcpy(cmdstr, &ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 11], 4);
                sscanf_s(cmdstr, "%d", &iRes);
                alpha2 = (double)(iRes) / 100;
                if (ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 10] == '-') {
                    alpha2 = 0 - alpha2;
                }
                
                // zp，m，除以1000，符号设置
                memcpy(cmdstr, &ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 16], 4);
                sscanf_s(cmdstr, "%d", &iRes);
                zp = (double)(iRes) / 1000;

                memcpy(cmdstr, &ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 20], 4);
                sscanf_s(cmdstr, "%d", &iRes);
                ratio = (double)(iRes) / 100;

                memcpy(cmdstr, &ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 24], 4);
                sscanf_s(cmdstr, "%d", &iRes);
                trapspd = (double)(iRes) / 100;

                memcpy(cmdstr, &ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 28], 4);
                sscanf_s(cmdstr, "%d", &iRes);
                waittime = (double)(iRes) / 10;
                waittime = waittime / (ROBOT_CTRL_PERIOD / 1000);
                CycleCtrl.WaitingTimeTicks = (int)waittime;
                
                if (CycleCtrl.WaitingTimeTicks==0) {
                    isInverseSuccess = Move3RRSRobot(alpha1, beta, alpha2, ROBOT_Z_LOW_LIMIT+zp, ratio, trapspd);  

                    if (isInverseSuccess==MOVE_3RRSROBOT_OK) {
                        RobotInverse.Robot_Alpha1   = alpha1;
                        RobotInverse.Robot_Beta     = beta;
                        RobotInverse.Robot_Alpha2   = alpha2;
                        RobotInverse.Robot_Z        = ROBOT_Z_LOW_LIMIT+zp;
                    }
                }
                //printf("alpha1 = %02.2f     beta = %02.2f     alpha2 = %02.2f     zp = %02.2f     ratio = %02.2f    trapspd = %02.2f             ", \
                        alpha1, beta, alpha2, zp, ratio, trapspd);
                //printf(" iRes = %d    %d %d %d %d", \
                        iRes, ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 16], ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 17], ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 18], ReadCmdFileStr[(CycleCtrl.CurrentPoint)*CMD_1_LINE_LEN + 19]);  

                CycleCtrl.CurrentPoint++;

                if (CycleCtrl.CurrentPoint >= CycleCtrl.TotleCyclePoints) {
                    CycleCtrl.CycleCtrlType = CYCLE_CTRL_STOP;
                }

            }
            gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS1);
            printf("Robot_Alpha1 = %02.6f     Robot_Beta = %02.6f     Robot_Alpha2 = %02.6f     Robot_Z = %02.6f          ", \
                    RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z);

            gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS3);
            printf("CycleCtrl.WaitingTimeTicks = %04d              CycleCtrl.CycleCtrlType = %02d            ", CycleCtrl.WaitingTimeTicks, CycleCtrl.CycleCtrlType);

            return;
            break;
        
        default:            
            break;
    }
    
    switch ( (MannualCtrlFlag&0xFF) ) {
        case    'A' :
            GA_ZeroPos(1,1);
            MoveOneArm( 1, 1, ratio, trapspd );
            GA_Update(0x0001<<(1-1));
            MannualCtrlFlag = 0;
            RobotAlreadyReset = 0;
            break;
        case    'S' :
            GA_ZeroPos(2,1);
            MoveOneArm( 2, 1, ratio, trapspd );
            GA_Update(0x0001 << (2 - 1));
            MannualCtrlFlag = 0;
            RobotAlreadyReset = 0;
            break;
        case    'D' :       
            GA_ZeroPos(3,1);
            MoveOneArm( 3, 1, ratio, trapspd );
            GA_Update(0x0001 << (3 - 1));
            MannualCtrlFlag = 0;
            RobotAlreadyReset = 0;
            break;
        case    'Z' :
            GA_ZeroPos(1,1);
            MoveOneArm( 1, -1, ratio, trapspd );   
            GA_Update(0x0001 << (1 - 1));
            MannualCtrlFlag = 0;
            RobotAlreadyReset = 0;
            break;
        case    'X' :
            GA_ZeroPos(2,1);
            MoveOneArm( 2, -1, ratio, trapspd );       
            GA_Update(0x0001 << (2 - 1));
            MannualCtrlFlag = 0;
            RobotAlreadyReset = 0;
            break;
        case    'C' :
            GA_ZeroPos(3,1);
            MoveOneArm( 3, -1, ratio, trapspd );
            GA_Update(0x0001 << (3 - 1));
            MannualCtrlFlag = 0;
            RobotAlreadyReset = 0;
            break;
        case    VK_OEM_PLUS :          
            
            isInverseSuccess = Move3RRSRobot(RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z+0.001, 1, 3);   
            if (isInverseSuccess==MOVE_3RRSROBOT_OK) {RobotInverse.Robot_Z = RobotInverse.Robot_Z+0.001;}
            //isInverseSuccess = Move3RRSRobot(RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, ROBOT_Z_LOW_LIMIT+0.06, 1, 3);   
            //if (isInverseSuccess==MOVE_3RRSROBOT_OK) {RobotInverse.Robot_Z = ROBOT_Z_LOW_LIMIT+0.06;}
            
            gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS1);
            printf("Robot_Alpha1 = %02.6f     Robot_Beta = %02.6f     Robot_Alpha2 = %02.6f     Robot_Z = %02.6f             ", \
                    RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z); 
                    
            MannualCtrlFlag = 0;            
            break;
        case    VK_OEM_MINUS :
            isInverseSuccess = Move3RRSRobot(RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z-0.001, 1, 3);   
            if (isInverseSuccess==MOVE_3RRSROBOT_OK) {RobotInverse.Robot_Z = RobotInverse.Robot_Z-0.001;}
            //isInverseSuccess = Move3RRSRobot(RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, ROBOT_Z_LOW_LIMIT+0.01, 2, 10);   
            //if (isInverseSuccess==MOVE_3RRSROBOT_OK) {RobotInverse.Robot_Z = ROBOT_Z_LOW_LIMIT+0.01;}
            gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS1);
            printf("Robot_Alpha1 = %02.6f     Robot_Beta = %02.6f     Robot_Alpha2 = %02.6f     Robot_Z = %02.6f        ", \
                    RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z);
                    
            MannualCtrlFlag = 0;
            break;
        case    VK_UP :
            isInverseSuccess = Move3RRSRobot(RobotInverse.Robot_Alpha1+0.1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z, 1, 3);   
            if (isInverseSuccess==MOVE_3RRSROBOT_OK) {RobotInverse.Robot_Alpha1 = RobotInverse.Robot_Alpha1+0.1;}
            
            gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS1);
            printf("Robot_Alpha1 = %02.6f     Robot_Beta = %02.6f     Robot_Alpha2 = %02.6f     Robot_Z = %02.6f        ", \
                    RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z);
                    
            MannualCtrlFlag = 0;
            break;
        case    VK_DOWN :
            isInverseSuccess = Move3RRSRobot(RobotInverse.Robot_Alpha1-0.1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z, 1, 3);   
            if (isInverseSuccess==MOVE_3RRSROBOT_OK) {RobotInverse.Robot_Alpha1 = RobotInverse.Robot_Alpha1-0.1;}
            
            gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS1);
            printf("Robot_Alpha1 = %02.6f     Robot_Beta = %02.6f     Robot_Alpha2 = %02.6f     Robot_Z = %02.6f        ", \
                    RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z);
           
            MannualCtrlFlag = 0;
            break;
        case    VK_LEFT :
            isInverseSuccess = Move3RRSRobot(RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta+0.1, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z, 1, 3);   
            if (isInverseSuccess==MOVE_3RRSROBOT_OK) {RobotInverse.Robot_Beta = RobotInverse.Robot_Beta+0.1;}
            
            gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS1);
            printf("Robot_Alpha1 = %02.6f     Robot_Beta = %02.6f     Robot_Alpha2 = %02.6f     Robot_Z = %02.6f        ", \
                    RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z);
           
            MannualCtrlFlag = 0;
            break;
        case    VK_RIGHT :
            isInverseSuccess = Move3RRSRobot(RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta-0.1, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z, 1, 3);   
            if (isInverseSuccess==MOVE_3RRSROBOT_OK) {RobotInverse.Robot_Beta = RobotInverse.Robot_Beta- 0.1;}
            
            gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS1);
            printf("Robot_Alpha1 = %02.6f     Robot_Beta = %02.6f     Robot_Alpha2 = %02.6f     Robot_Z = %02.6f        ", \
                    RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z);
           
            MannualCtrlFlag = 0;
            break;        
        default:
            MannualCtrlFlag = 0;
        break;
    }    
}


