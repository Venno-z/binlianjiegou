#include "stdafx.h"
#include "DisplayResult.h"

int     DisplayChannelData[DISPLAY_CH][DISPLAY_CNTS];   // 需要显示的通道数据 数组
int     Channel_0_Mean;                                 // 通道0的平均值
int     Channel_1_Mean;
int     Channel_2_Mean;
int     Channel_0_Current;                                 // 通道0的瞬时值
int     Channel_1_Current;
int     Channel_2_Current;
double  Moto1MeanDeg;
double  Moto2MeanDeg;
double  Moto3MeanDeg;

HWND    hWndPlot;            // 获取窗口名称句柄

void   PlotCurveInit( void ) {
    int     ch;

    hWndPlot = initgraph(PLOT_WIN_WIDTH, PLOT_WIN_HEIGHT, EW_SHOWCONSOLE | EW_NOCLOSE); // 创建绘图窗口，大小为 640x480 像素
    
    for( ch=0; ch<DISPLAY_CH; ch++ ) {
        memset(DisplayChannelData[ch], 0, DISPLAY_CNTS);
    }    
}

//-----------------------WIN32控制台的光标移动操作-------------------------------
// 参数：
//      int x：x坐标
//      int y：y坐标
//
//-------------------------------------------------------------------------------
void gotoxy(int x, int y)
{
    CONSOLE_SCREEN_BUFFER_INFO    csbiInfo;
    HANDLE    hConsoleOut;
    hConsoleOut = GetStdHandle(STD_OUTPUT_HANDLE);
    GetConsoleScreenBufferInfo(hConsoleOut, &csbiInfo);
    csbiInfo.dwCursorPosition.X = x;
    csbiInfo.dwCursorPosition.Y = y;
    SetConsoleCursorPosition(hConsoleOut, csbiInfo.dwCursorPosition);
}

//-----------------------在WIN32控制台画曲线-------------------------------
// 参数：
//      HWND  hWnd：窗口名称句柄
//      int  *pY：  y坐标
//      int   ylen：y轴的数据长度
//      COLORREF color：曲线的颜色
//-------------------------------------------------------------------------------
void  PlotDataCurve(HWND hWnd, int *pY, int ylen, COLORREF color) {
    int     xtick = 0;    
    int     offsetW, offsetH;
    
    offsetW = (PLOT_WIN_WIDTH - CHART_WIDTH)/2;
    offsetH = (PLOT_WIN_HEIGHT - CHART_HEIGHT)/2;
    
    setlinecolor(color);
    for( xtick=0; xtick<(ylen-1); xtick++ ) {
        line( offsetW+(xtick*CHART_WIDTH)/ylen,     \
              CHART_HEIGHT + offsetH - ((pY[xtick]*CHART_HEIGHT)/4096 ),  \
              offsetW+((xtick+1)*CHART_WIDTH)/ylen, \
              CHART_HEIGHT + offsetH - ((pY[xtick+1]*CHART_HEIGHT)/4096 ) );
    }
}

int   MeanFilter(int *pData, int len) {
    int  i, temp, lentemp;
    temp = 0;
    if (len > 10000) {
        lentemp = 10000;
    } else {
        lentemp = len;
    }
    for (i = 0; i < lentemp; i++ ) {
        temp = temp + pData[i];
    }
    temp = temp / lentemp;

    return temp;
}

void    PlotCurveOnWIN32( void ) {      
    cleardevice();
    BeginBatchDraw();
                        
    PlotDataCurve( hWndPlot, DisplayChannelData[0], DISPLAY_CNTS, LIGHTGRAY );
    PlotDataCurve( hWndPlot, DisplayChannelData[1], DISPLAY_CNTS, GREEN);
    PlotDataCurve( hWndPlot, DisplayChannelData[2], DISPLAY_CNTS, YELLOW);

    EndBatchDraw();
}

void    DisplayResultOnWIN32(void) {
   
    gotoxy(0, WIN32_DISPLAY_LINE_CHANNEL);
    Channel_0_Mean = MeanFilter( DisplayChannelData[0], DISPLAY_AVG_LEN );
    Channel_1_Mean = MeanFilter( DisplayChannelData[1], DISPLAY_AVG_LEN );
    Channel_2_Mean = MeanFilter( DisplayChannelData[2], DISPLAY_AVG_LEN );
    
    Channel_0_Current   = MeanFilter( DisplayChannelData[0], 5 );
    Channel_1_Current   = MeanFilter( DisplayChannelData[1], 5 );
    Channel_2_Current   = MeanFilter( DisplayChannelData[2], 5 );
    
    printf("Mean voltage datas: CH0 =  %04d mV  CH1 =  %04d mV  CH2 =  %04d mV    ", \
            (Channel_0_Mean * 3300) / 4096, \
            (Channel_1_Mean * 3300) / 4096, \
            (Channel_2_Mean * 3300) / 4096);
                        
    Moto1MeanDeg = ( (((double)Channel_0_Mean * 3300) / 4096) - ARM1_ZERO_POINT ) * DEG_TO_VOLTAGE_COEFF;
    Moto2MeanDeg = ( (((double)Channel_1_Mean * 3300) / 4096) - ARM2_ZERO_POINT ) * DEG_TO_VOLTAGE_COEFF;
    Moto3MeanDeg = ( (((double)Channel_2_Mean * 3300) / 4096) - ARM3_ZERO_POINT ) * DEG_TO_VOLTAGE_COEFF;
    
    gotoxy(0, WIN32_DISPLAY_LINE_MOTO);
    printf("Moto angle: M1 = %lf deg       M2 = %02.4f deg       M3 = %02.4f deg           ",  \
            Moto1MeanDeg, Moto2MeanDeg, Moto3MeanDeg);       
}

