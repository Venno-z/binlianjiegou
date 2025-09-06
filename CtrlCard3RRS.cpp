// CtrlCard3RRS.cpp : 定义控制台应用程序的入口点。
//
#include "stdafx.h"
#include "includes.h"

#pragma comment(lib, "Pcomm.lib")
#pragma comment(lib, "winmm.lib")                           //导入winmm.lib库,有了它才可以支持对windows 多媒体的编程
#pragma comment(lib, "gas.lib")

using namespace std;


UINT    TimerID_1;                                      // 定义定时器1句柄
int     TimerFlag1 = 0;                                 // 定时器1事件标志
UINT    TimerID_2;                                      // 定义定时器1句柄
int     TimerFlag2 = 0;                                 // 定时器2事件标志

void CALLBACK TimeProc1(UINT uID, UINT uMsg, DWORD dwUser, DWORD dw1, DWORD dw2)//定时器中断事件的回调函数
{
    //以下添加定时器中断事件的代码        
    TimerFlag1 = 1;                                         //定时器1事件标志变成 1
}

void CALLBACK TimeProc2(UINT uID, UINT uMsg, DWORD dwUser, DWORD dw1, DWORD dw2)//定时器中断事件的回调函数
{
    //以下添加定时器中断事件的代码        
    TimerFlag2 = 1;                                         //定时器2事件标志变成 1
}



int main()
{
    int     err;
    short   key;
    int tick = 0;
    
    err     = SerialPortInit();
    system("CLS");
    if (err==0) {return 0;}  
       
    Robot3RRSInit();
    PlotCurveInit();
    
    TimerID_1 = timeSetEvent(ROBOT_CTRL_PERIOD,     0, TimeProc1, 0, (UINT)TIME_PERIODIC);  //每100ms产生一次定时，执行回调函数TimeProc1中的代码
    TimerID_2 = timeSetEvent(SCAN_KEYBOARD_PERIOD,  0, TimeProc2, 0, (UINT)TIME_PERIODIC);  //每100ms产生一次定时，执行回调函数TimeProc2中的代码
        
    
    /**********************************************进入while(1)循环********************************************/
    while (1) {
        SerialPacketParse( DisplayChannelData, DISPLAY_CH, DISPLAY_CNTS );
        
        if (TimerFlag2) {
            if (ResetRobotCtrlFlag==0) {
                DetectMannualCtrl();
            }
            
            PlotCurveOnWIN32();
            DisplayResultOnWIN32();  
            
            if (ResetRobotCtrlFlag) {     
                if (tick == 0) {
                    err = ResetRobotMode1();
                }
                
                if(tick>20) {
                    Robot3RRSInit();
                    tick = 0;
                    ResetRobotCtrlFlag  = 0;
                    RobotAlreadyReset   = 1;
                    gotoxy(0, WIN32_DISPLAY_LINE_CMD);
                    printf(" Robot Reseted!         ");
                } else {tick++;}
   
                gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS1);
                printf("Robot_Alpha1 = %02.6f     Robot_Beta = %02.6f     Robot_Alpha2 = %02.6f     Robot_Z = %02.6f           ", \
                        RobotInverse.Robot_Alpha1, RobotInverse.Robot_Beta, RobotInverse.Robot_Alpha2, RobotInverse.Robot_Z);       
            } 
            
            TimerFlag2      = 0;
        }
        
        if (TimerFlag1) {
            if (ResetRobotCtrlFlag==0) {
                HandleMannualCtrl();
            } else {
                CycleCtrl.CycleCtrlType = CYCLE_CTRL_STOP;
            }           
            
            TimerFlag1 = 0;
        }
        
        key = GetAsyncKeyState(VK_ESCAPE);                              //GetAsyncKeyState用于得到当前键盘、鼠标等按键的状态；这里是得到ESC键的状态
        if (key) {                                                      //如果按下了ESC键，则关闭串口，并退出整个程序
            printf("\nSerial Port Application Exit!\n");
            break;                                                      //退出while(1)循环
        }
    }
    
    return 0;
}

