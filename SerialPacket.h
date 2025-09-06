#ifndef __SERIALPACKET_H
#define __SERIALPACKET_H

#include "includes.h"

#define     RECV_MAX_LEN        10240							//定义接收缓存的大小

#define     RAW_DATA_LEN        128

// --------------------------------------数据帧的接收状态机-------------------------------
#define     STATE_READY         0
#define     STATE_HEAD          1
#define     STATE_CMD_M         2
#define     STATE_CMD_C         3
#define     STATE_CMD_A         4
#define     STATE_DATA          5

typedef     struct  FrameStruct {                           // 定义数据帧接收的结构体
    int     Recv;                                           // 记录当前已经收了多少个数据
    char    RawData[RAW_DATA_LEN];                          // 记录原始数据
};


extern int             CommNum;                            //定义串口号
extern int             FrameState;                  // 接收状态机
extern FrameStruct     Frame;

int     SerialPortInit(void);
void    FIFOProcess(int *pData, int len);
int     Str2Num(char *pstr, int len);
void    SerialPacketParse( void *pchannelbuff, int totalch, int sizeofch );

#endif
