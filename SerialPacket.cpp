#include "stdafx.h"
#include "SerialPacket.h"


int             CommNum         = 8;                            //定义串口号
int             FrameState      = STATE_READY;                  // 接收状态机
FrameStruct     Frame;

int    SerialPortInit(void) {
    char    inputst[100] = { 0 };
    int     Ret;
    /***************************在控制台界面（DOS）输入串口号，并读入串口号 *************************************/
    system("CLS");    
    
    printf("Input the COM number of STM32CARD and press Enter:\n");  //提示输入串口号
    fgets(inputst, sizeof(inputst), stdin);             //读取输入的字符串，敲Enter 结束，这时inputst的最后一个字符为 \n
    inputst[strlen(inputst) - 1] = 0;                   //把 \n 去除，只保留下来 串口号
    CommNum = atoi(inputst);                            //把字符串转换成int型
    //printf("%d\n", CommNum);                                //显示 CommNum，调试时使用的

    /****************************************尝试打开串口，看看是否打开成功 *************************************/
    Ret = sio_open(CommNum);

    if (Ret != SIO_OK) {
        printf("Open com port error!\n");               //如果不成功，提示打不开串口。 
        printf("Press any key EXIT!\n");                //按下任意键退出程序
        _getch();                                        //用_getch()函数，以等待方式读取控制台的一个按键，否则上面的printf显示很快就会消失
        return 0;                                       //退出main()程序
    }
    
    /*********************************************设置串口参数 **************************************************/
    Ret = sio_ioctl(CommNum, B230400, BIT_8 | STOP_1 | P_NONE);//设置串口号为CommNum的串口，波特率，数据位元，停止位，效验等 

    if (Ret != SIO_OK) {
        printf("Set com port error!\n");                //如果不成功，提示设置串口错误。 
        printf("Press any key EXIT!\n");                //按下任意键退出程序
        _getch();                                        //用_getch()函数，以等待方式读取控制台的一个按键，否则上面的printf显示很快就会消失
        return 0;                                       //退出main()程序
    }
    
    
    printf("Input the COM number of MotoCtrlCARD and press Enter:\n");  //提示输入串口号
    inputst[0] = 'C';
    inputst[1] = 'O';
    inputst[2] = 'M';
    fgets( &inputst[3], (sizeof(inputst)-3), stdin);             //读取输入的字符串，敲Enter 结束，这时inputst的最后一个字符为 \n
    inputst[ strlen(inputst) - 1 ] = 0;                   //把 \n 去除，只保留下来 串口号
    //用串口方式打开
    Ret = GA_Open(1,inputst);
    //如果串口方式打开失败
    gotoxy(0, WIN32_DISPLAY_LINE_ROBOT_STATUS1);    
    if (Ret) {
        printf("Return Code: %d       Open moto control card FAIL!!            ", Ret);
        printf("Press any key EXIT!\n");                //按下任意键退出程序
        _getch();                                        //用_getch()函数，以等待方式读取控制台的一个按键，否则上面的printf显示很快就会消失
        return 0; 
    } else {
        printf("Return Code: %d       Open moto control card Successful!!      ", Ret);
    }
    GA_Reset();   
    GA_AxisOn(1);
    GA_AxisOn(2);
    GA_AxisOn(3);
    
    GA_PrfTrap(1);//设置板卡轴 1 为点位模式
    GA_PrfTrap(2);//设置板卡轴 1 为点位模式
    GA_PrfTrap(3);//设置板卡轴 1 为点位模式
    
    return 1; 
}


void  FIFOProcess(int *pData, int len) {
    int  i;

    i = len;
    while (i>1)
    {
        i--;
        pData[i] = pData[i - 1];
    }
}

int  Str2Num(char *pstr, int len) {
    int temp,i,j10;
    temp = 0;
    i = len;
    j10 = 1;
    while(i) {
        i--;
        temp += (pstr[i]-0x30)*j10;
        j10 = j10*10;
    }    
    return temp;
}

void    SerialPacketParse( void *pchannelbuff, int totalch, int sizeofch ) {
    int     Ret, ch;
    int     recvLen;                                    //实际接收了多少个字符
    int     pData;                                      //处理的第几个数据
    char    recvBuf[RECV_MAX_LEN];                      //接收缓存
    
    /***************************************读取串口数据**************************************************/
    memset(recvBuf, 0, sizeof(recvBuf));                            //清空接收缓存recvBuf
    recvLen = sio_read(CommNum, recvBuf, RECV_MAX_LEN);             //试图从串口读入RECV_MAX_LEN个字节，放入recvBuf中，实际读进来的字节数存在recvLen
        
    for( pData=0; pData<recvLen; pData++ ) {
        switch(FrameState) {
            case    STATE_READY :
                if( recvBuf[pData]=='#' ) {
                    FrameState = STATE_HEAD;
                }
            break;
            case    STATE_HEAD  :
                switch(recvBuf[pData]) {
                    case    'M' :
                        FrameState = STATE_CMD_M;
                        break;
                    case    'A' :
                        FrameState = STATE_CMD_A;
                        Frame.Recv  = 0;
                        memset(Frame.RawData, 0, RAW_DATA_LEN); 
                        break;
                    default:
                        FrameState = STATE_READY;
                        break;
                    }
                break;
            case    STATE_CMD_A :
                if( Frame.Recv <= 40 ) {//一共有8个AI通道，每个通道5个数据+/-9999
                    Frame.RawData[Frame.Recv] = recvBuf[pData];
                    Frame.Recv = Frame.Recv + 1;
                } else {
                    for( ch=0; ch<totalch; ch++ ) {
                        FIFOProcess( ((int *)pchannelbuff+ch*sizeofch), sizeofch);
                        *((int *)pchannelbuff + ch*sizeofch + 0) = Str2Num( (Frame.RawData+1+ch*5), 4 );
                    }
                                                
                    FrameState = STATE_READY;
                }
                break;
            default:
                FrameState = STATE_READY;
                break;
            }            
        }
    
}
