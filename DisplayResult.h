#ifndef __DISPLAYRESULT_H
#define __DISPLAYRESULT_H

#include "includes.h"

#define     DISPLAY_CH          3
#define     DISPLAY_CNTS        400
#define     DISPLAY_AVG_LEN     20

#define     PLOT_WIN_HEIGHT     480
#define     PLOT_WIN_WIDTH      640
#define     CHART_HEIGHT        440
#define     CHART_WIDTH         600


#define     WIN32_DISPLAY_LINE_CMD              1
#define     WIN32_DISPLAY_LINE_CHANNEL          2
#define     WIN32_DISPLAY_LINE_MOTO             3

#define     WIN32_DISPLAY_LINE_RST              7
#define     WIN32_DISPLAY_LINE_INVERS_RESULT    8
#define     WIN32_DISPLAY_LINE_ROBOT_STATUS1    9
#define     WIN32_DISPLAY_LINE_ROBOT_STATUS2    10
#define     WIN32_DISPLAY_LINE_ROBOT_STATUS3    11
#define     WIN32_DISPLAY_LINE_DEBUG		    20

extern int     DisplayChannelData[DISPLAY_CH][DISPLAY_CNTS];   // 需要显示的通道数据 数组
extern int     Channel_0_Mean;                                 // 通道0的平均值
extern int     Channel_1_Mean;
extern int     Channel_2_Mean;
extern int     Channel_0_Current;
extern int     Channel_1_Current;
extern int     Channel_2_Current;
extern double  Moto1MeanDeg;
extern double  Moto2MeanDeg;
extern double  Moto3MeanDeg;

extern HWND    hWndPlot;            // 获取窗口名称句柄

void    PlotCurveInit( void );
void    gotoxy(int x, int y);
void    PlotDataCurve(HWND hWnd, int *pY, int ylen, COLORREF color);
int     MeanFilter(int *pData, int len);
void    PlotCurveOnWIN32( void );
void    DisplayResultOnWIN32(void);


#endif
