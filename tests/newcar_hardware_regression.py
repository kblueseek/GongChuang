"""Compile real driver code and selected control functions with a desktop C compiler.
Usage: python tests/newcar_hardware_regression.py --cc /path/to/tcc
No hardware or ROS2 is used. Binaries and HAL stubs live in a temporary directory.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

def function(path, name, prefix="static void "):
    text = (ROOT / path).read_text(encoding="utf-8-sig")
    start = text.index(prefix + name + "(")
    brace = text.index("{", start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]

STUB = r"""
#ifndef TEST_HEADER_H
#define TEST_HEADER_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
double cos(double);
double sin(double);
double sqrt(double);
static float cosf(float x){return (float)cos(x);}
static float sinf(float x){return (float)sin(x);}
static float sqrtf(float x){return (float)sqrt(x);}
static float fabsf(float x){return x<0?-x:x;}
#include <assert.h>
#include <stdio.h>
#include "RobotConfig.h"
#include "DMMotor.h"
#include "Ops.h"
#define PI 3.14159265358979323846f
#define HAL_OK 0
#define RESET 0
#define CAN_ID_STD 0
#define CAN_RTR_DATA 0
#define DMA1_Stream2 ((void*)1)
#define DMA1_Stream2_IRQn 0
#define DMA_CHANNEL_4 0
#define DMA_PERIPH_TO_MEMORY 0
#define DMA_PINC_DISABLE 0
#define DMA_MINC_ENABLE 0
#define DMA_PDATAALIGN_BYTE 0
#define DMA_MDATAALIGN_BYTE 0
#define DMA_CIRCULAR 0
#define DMA_PRIORITY_HIGH 0
#define DMA_FIFOMODE_DISABLE 0
#define DMA_IT_HT 1
#define DMA_IT_TC 2
#define UART_IT_IDLE 1
#define UART_FLAG_IDLE 1
#define UART_OVERSAMPLING_8 8
#define HAL_UART_ERROR_NONE 0
#define __HAL_RCC_DMA1_CLK_ENABLE() ((void)0)
#define __HAL_LINKDMA(a,b,c) ((void)0)
#define __HAL_UART_CLEAR_IDLEFLAG(a) ((void)0)
#define __HAL_UART_CLEAR_OREFLAG(a) ((void)0)
#define __HAL_UART_ENABLE_IT(a,b) ((void)0)
#define __HAL_DMA_DISABLE_IT(a,b) ((void)0)
#define __HAL_UART_GET_IT_SOURCE(a,b) 0
#define __HAL_UART_GET_FLAG(a,b) 0
#define __HAL_DMA_GET_COUNTER(a) 256
#define HAL_NVIC_SetPriority(a,b,c) ((void)0)
#define HAL_NVIC_EnableIRQ(a) ((void)0)
typedef int HAL_StatusTypeDef;
typedef struct {int StdId,ExtId,IDE,RTR,DLC;} CAN_TxHeaderTypeDef;
typedef struct {void *Instance; struct {int Channel,Direction,PeriphInc,MemInc,PeriphDataAlignment,MemDataAlignment,Mode,Priority,FIFOMode;} Init;} DMA_HandleTypeDef;
typedef struct {struct {int BaudRate,OverSampling;} Init; int ErrorCode;} UART_HandleTypeDef;
static UART_HandleTypeDef huart4;
static int hcan1, txResult;
static uint32_t tick=100;
static uint32_t HAL_GetTick(void){return tick;}
static int HAL_UART_Transmit(void*a,void*b,int c,int d){return txResult;}
static int HAL_UART_Init(void*a){return HAL_OK;}
static int HAL_UART_Receive_DMA(void*a,void*b,int c){return HAL_OK;}
static int HAL_DMA_Init(void*a){return HAL_OK;}
static void HAL_DMA_IRQHandler(void*a){}
static int HAL_CAN_AddTxMessage(void*a,void*b,void*c,void*d){return HAL_OK;}
static void osThreadYield(void){}
static struct {float Yaw;uint32_t LastOnlineTick;} Imu;
static struct {float MaxSpeedX,MaxSpeedY;} PiTune;
#endif
"""

TEST = r"""
#include "header.h"
#include "DMMotor.c"
#undef OPS_MOUNT_X_MM
#undef OPS_MOUNT_Y_MM
#define OPS_MOUNT_X_MM 100.0f
#define OPS_MOUNT_Y_MM 0.0f
#include "Ops.c"

static void make_frame(uint8_t *f,uint8_t type,uint8_t len){
    uint16_t crc;
    f[0]=0xAA;f[1]=0x55;f[2]=2;f[3]=type;f[4]=len;
    crc=Ops_Crc16(f+2,3+len);f[5+len]=crc;f[6+len]=crc>>8;f[7+len]=0xA5;
}
static void test_drivers(void){
    uint8_t f[38]={0},bad[38],ack[8]={0};
    Ops_Init();
    Ops_PutU32(f+7,123400); Ops_PutU32(f+11,(uint32_t)-56700);
    make_frame(f,OPS_TYPE_ODOMETRY,30);
    Ops_Receive(f,9);assert(Ops.FrameCount==0);
    Ops_Receive(f+9,29);assert(Ops.FrameCount==1);
    assert(fabsf(Ops.RawX_mm-1234)<0.001f && fabsf(Ops.RawY_mm+567)<0.001f);
    memcpy(bad,f,38);bad[10]^=1;Ops_Receive(bad,38);Ops_Receive(f,38);
    assert(Ops.FrameCount==2 && Ops.CrcErrorCount>0);
    make_frame(ack,OPS_TYPE_ACK,0);Ops_Receive(ack,8);assert(Ops.AckCount==0);
    txResult=1;assert(!Ops_SendConfig(OPS_CMD_SEND_TIME,10));
    txResult=0;assert(Ops_SendConfig(OPS_CMD_SEND_TIME,10));
    tick=4000;Ops.LastFrameTick=tick;Ops.CfgDone=1;Imu.LastOnlineTick=tick-300;
    Ops_Poll(tick);assert(!Ops.PosValid);
    Imu.LastOnlineTick=tick;Imu.Yaw=90;Ops.RawYaw_deg=0;Ops_Poll(tick);
    float x,y;assert(Ops_GetPosition(&x,&y));
    /* Imu.Yaw=90° + OPS_MOUNT_X_MM=100: 车体中心 = OPS位置 - R(90°)·(0.1,0) */
    assert(fabsf(x-0.567f)<0.001f && fabsf(y-1.134f)<0.001f);
    tick+=OPS_TIMEOUT_MS;Ops_Poll(tick);assert(!Ops_GetPosition(&x,&y));
    DMMotor_t dm;
    DMMotor_Init(&dm,1,0,0,0.8f,-12.5f,12.5f,-30,30,-10,10);
    uint8_t d[8]={0x11,0xFF,0xF0,0x80,0,0,20,25};
    DMMotor_RxCallback(0,d,6);DMMotor_RxCallback(0,d,7);assert(!dm.PositionValid);
    d[0]=0x12;DMMotor_RxCallback(0,d,8);assert(!dm.PositionValid);
    d[0]=0x11;DMMotor_RxCallback(0,d,8);assert(dm.PositionValid && dm.Position.Radian>12);
    float last=dm.Position.Radian;d[1]=0;d[2]=0x10;
    DMMotor_RxCallback(0,d,8);assert(dm.Position.Radian>last && dm.Position.Radian-last<0.1f);
    assert(dm.Position.Degree==dm.Position.DegreeUnwrapped && dm.Temperature==25);
}
/* Compile the production odometry function with deterministic sensor inputs. */
#define Ops_Poll mock_ops_poll
#define Ops_GetPosition mock_ops_position
static int opsAvailable=1;
static void mock_ops_poll(uint32_t now){}
static uint8_t mock_ops_position(float*x,float*y){if(!opsAvailable)return 0;*x=10;*y=20;return 1;}
typedef struct {struct {int32_t RawCount;} Position;} Wheel;
static struct {struct {float X,Y;} Pos;struct {float Vx,Vy,Wz;} Vel; Wheel Wheel[4];int32_t WheelLastCount[4];float WheelRpm[4];uint8_t OdomReady;} Chassis;
static int ZdtMotor_IsOnline(Wheel*w){return 1;}
static const float s_WheelDir[4]={WHEEL_FL_DIR,WHEEL_FR_DIR,WHEEL_RL_DIR,WHEEL_RR_DIR};
#define WHEEL_M_PER_COUNT (2*PI*WHEEL_RADIUS_M/65536)
/* ODOMETRY_FUNCTION */
/* VECTOR_LIMIT_FUNCTION */
/* Compile the production yaw speed/limit function with deterministic axis feedback. */
static float s_MinDeg[3]={-100,-100,-100},s_MaxDeg[3]={100,100,100};
static const float s_LimitDecel[3]={6000,6000,6000};
static float s_Offset[3],s_CmdSign[3]={1,1,1};
static uint8_t s_OffsetValid[3]={1,1,1};
static float s_YawCmdDps,axisPosition;
static int Axis_IsOnline(uint8_t i){return 1;}
static float Axis_PositionDeg(uint8_t i){return axisPosition;}
static struct {float Rpm[3];} GimbalTx;
#define GIMBAL_TASK_UPDATE_TICK 5
/* GIMBAL_FUNCTION */
int main(void){
 test_drivers();
 tick=5000;Imu.Yaw=0;Chassis_OdometryUpdate();
 tick+=10;Chassis.Wheel[0].Position.RawCount=655;Chassis.Wheel[1].Position.RawCount=-655;
 Chassis.Wheel[2].Position.RawCount=655;Chassis.Wheel[3].Position.RawCount=-655;
 Chassis_OdometryUpdate();assert(Chassis.Vel.Vx>0.2f && Chassis.WheelRpm[0]>0);
 assert(Chassis.Pos.X==10 && Chassis.Pos.Y==20);
 tick+=50;Chassis_OdometryUpdate();assert(Chassis.Vel.Vx==0 && Chassis.WheelRpm[0]==0);
 opsAvailable=0;tick+=10;Chassis.Wheel[0].Position.RawCount+=655;Chassis.Wheel[1].Position.RawCount-=655;
 Chassis.Wheel[2].Position.RawCount+=655;Chassis.Wheel[3].Position.RawCount-=655;
 Chassis_OdometryUpdate();assert(Chassis.Pos.X>10 && Chassis.Pos.X<10.01f);
 opsAvailable=1;tick+=10;Chassis_OdometryUpdate();assert(Chassis.Pos.X==10);
 PiTune.MaxSpeedX=1.0f;PiTune.MaxSpeedY=0.5f;
 float vx=2.0f,vy=1.0f;Chassis_LimitVectorXY(&vx,&vy);
 assert(fabsf(vx-1.0f)<1e-5f && fabsf(vy-0.5f)<1e-5f);
 vx=0.1f;vy=2.0f;Chassis_LimitVectorXY(&vx,&vy);
 assert(fabsf(vx-0.025f)<1e-6f && fabsf(vy-0.5f)<1e-6f);
 PiTune.MaxSpeedX=0.0f;vx=1.0f;vy=0.2f;Chassis_LimitVectorXY(&vx,&vy);
 assert(vx==0.0f && fabsf(vy-0.2f)<1e-6f);
 axisPosition=96;s_YawCmdDps=120;Gimbal_SetAxisSpeed(0,120);assert(GimbalTx.Rpm[0]==0 && s_YawCmdDps==0);
 Gimbal_SetAxisSpeed(0,-120);assert(GimbalTx.Rpm[0]<0);
 s_YawCmdDps=-120;axisPosition=-96;Gimbal_SetAxisSpeed(0,-120);assert(GimbalTx.Rpm[0]==0);
 Gimbal_SetAxisSpeed(0,120);assert(GimbalTx.Rpm[0]>0);
 puts("PASS: OPS frames/CRC/ACK/timeout/IMU freshness/mount offset; DM length/ID/first frame/unwrap; odometry speed/fallback; vector limit; yaw limits/return");
 return 0;
}
"""

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--cc",default="tcc",help="Tiny C Compiler executable")
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="newcar_regression_") as work:
        work=Path(work)
        (work/"header.h").write_text(STUB,encoding="utf-8")
        text=TEST.replace("/* ODOMETRY_FUNCTION */",function("UniversalCar/Task/ChassisTask.c","Chassis_OdometryUpdate"))
        text=text.replace("/* VECTOR_LIMIT_FUNCTION */",function("UniversalCar/Task/ChassisTask.c","Chassis_LimitVectorXY"))
        text=text.replace("/* GIMBAL_FUNCTION */",
            function("UniversalCar/Task/GimbalTask.c","Gimbal_LimitSpeedByRange","static float ")+"\n"+
            function("UniversalCar/Task/GimbalTask.c","Gimbal_SetAxisSpeed"))
        source=work/"test.c";source.write_text(text,encoding="utf-8")
        binary=work/"test.exe"
        subprocess.run([args.cc,"-I"+str(work),"-I"+str(ROOT/"UniversalCar/ExHardware"),"-I"+str(ROOT/"UniversalCar/Core/Inc"),str(source),"-o",str(binary),"-lm"],check=True)
        subprocess.run([str(binary)],check=True)

if __name__=="__main__":main()
